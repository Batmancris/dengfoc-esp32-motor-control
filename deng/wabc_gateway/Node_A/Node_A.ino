#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "link_protocol.h"

// A -> single-axis DengFOC driver board.
// Control logic and defaults follow the upstream esp32_s3_m3508_single project.
constexpr int MOTOR_RX = 18, MOTOR_TX = 17, MOTOR_AXIS = 0;
constexpr uint32_t UART_BAUD = 115200, UART_TIMEOUT_MS = 180;
constexpr float MOTOR_CURRENT_LIMIT_A = 10.0f, MAX_COMMAND_SPEED = 10.0f;
constexpr uint32_t LEASE_TIMEOUT_MS = 1500;
// A->driver frequency unchanged (500ms poll / 400ms telemetry); payload reduced to 4 queries.
constexpr uint32_t STATUS_INTERVAL_MS = 500;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 400;

HardwareSerial motor(1);
struct Incoming { LinkPacket p; };
static QueueHandle_t rxQueue = nullptr;
static uint32_t sessionId = 0, lastSeq = 0, lastLease = 0;
static uint32_t lastPoll = 0, lastTelemetry = 0;
static uint8_t armedMode = 0;
static float velocityLimit = NAN, positionTarget = NAN;
static uint32_t positionEpoch = 0;
static bool lastDriverValid = false;
static bool arming = false, busy = false, cancelled = false, pending = false;
static bool radioReady = false, currentLimitPending = true;
static unsigned currentLimitRetries = 0;
static uint32_t lastLimitAttempt = 0;
static uint8_t readFailure = 0;
static LinkPacket pendingPacket{}, snapshot{};

static void writeLine(const String &s) { motor.println(s); }

static void idle(bool cancelCurrent = true) {
  // Same ordered stop as upstream stopMotor(): zero velocity, then request IDLE.
  writeLine("v 0 0 0");
  delay(10);
  writeLine("w axis0.requested_state 1");
  armedMode = 0;
  arming = false;
  if (cancelCurrent) cancelled = true;
}

static void sendReply(uint8_t type, uint32_t seq, uint8_t result = LINK_OK) {
  if (!radioReady || !sessionId) return;
  LinkPacket p = snapshot;
  p.type = type;
  p.result = result;
  p.session = sessionId;
  p.seq = seq;
  p.axis = 0;
  p.arg = 0;
  p.flags &= (F_VALID | F_CALIBRATED | F_ENCODER_READY);
  if (armedMode) p.flags |= F_ARMED | (armedMode == MODE_VELOCITY ? F_VEL : F_POS);
  if (linkSeal(p)) esp_now_send(W_AP_MAC, reinterpret_cast<uint8_t *>(&p), sizeof(p));
}

static void pump() {
  if (!rxQueue) return;
  Incoming in;
  while (xQueueReceive(rxQueue, &in, 0) == pdTRUE) {
    LinkPacket &p = in.p;
    if (!linkValid(p)) continue;
    if (p.type == HELLO && p.session && p.session != sessionId) {
      idle();
      pending = false;
      sessionId = p.session;
      lastSeq = 0;
    }
    if (!sessionId || p.session != sessionId || static_cast<int32_t>(p.seq - lastSeq) <= 0) continue;
    lastSeq = p.seq;
    if (p.type == HELLO) {
      sendReply(TELEMETRY, p.seq);
      continue;
    }
    if (p.type == PROBE) {
      sendReply(PROBE_REPLY, p.seq);
      continue;
    }
    if (p.type == LEASE) {
      if (armedMode || arming) lastLease = millis();
      continue;
    }
    if (p.type == STOP) {
      idle();
      pending = false;
      sendReply(ACK, p.seq);
      continue;
    }
    if (p.axis != MOTOR_AXIS ||
        !(p.type == SET_MODE || p.type == SET_VELOCITY || p.type == SET_POSITION ||
          p.type == CLEAR_FAULT || p.type == SAVE_BOARD || p.type == REBOOT_DRIVER ||
          p.type == MOVE_RELATIVE)) {
      sendReply(ACK, p.seq, BAD_COMMAND);
      continue;
    }
    if (busy || pending) {
      sendReply(ACK, p.seq, LINK_BUSY);
      continue;
    }
    pendingPacket = p;
    pending = true;
  }
  if ((armedMode || arming) && millis() - lastLease > LEASE_TIMEOUT_MS) {
    idle();
    Serial.println("A control lease expired; requested IDLE");
  }
}

static void serviceDelay(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    pump();
    if (busy && cancelled) return;
    delay(1);
  }
}

static bool queryRaw(const String &command, String &response, uint32_t timeoutMs = UART_TIMEOUT_MS) {
  readFailure = 1;
  while (motor.available()) motor.read();
  writeLine(command);
  response = "";
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    pump();
    if (busy && cancelled) {
      readFailure = 3;
      return false;
    }
    while (motor.available()) {
      char c = static_cast<char>(motor.read());
      if (c == '\n' || c == '!') {
        response.trim();
        if (response.length()) return true;
      } else if (c != '\r' && response.length() < 96) {
        response += c;
      }
    }
    delay(1);
  }
  response.trim();
  if (response.length()) readFailure = 4;
  return false;
}

static bool query(const String &property, String &response, uint32_t timeoutMs = UART_TIMEOUT_MS) {
  return queryRaw("r " + property, response, timeoutMs);
}

static bool number(const String &property, float &out) {
  String s;
  if (!query(property, s)) return false;
  char *end = nullptr;
  float v = strtof(s.c_str(), &end);
  if (end == s.c_str() || *end || !isfinite(v)) {
    readFailure = 2;
    return false;
  }
  out = v;
  return true;
}

static bool integer(const String &property, long &out) {
  String s;
  if (!query(property, s)) return false;
  if (s == "true") { out = 1; return true; }
  if (s == "false") { out = 0; return true; }
  if (s.endsWith("d") || s.endsWith("D")) s.remove(s.length() - 1);
  char *end = nullptr;
  long v = strtol(s.c_str(), &end, 0);
  if (end == s.c_str() || *end) {
    readFailure = 2;
    return false;
  }
  out = v;
  return true;
}

static bool live() {
  pump();
  return !cancelled && (arming || armedMode);
}

static bool writeChecked(const char *property, const String &value) {
  if (!live()) return false;
  writeLine(String("w ") + property + " " + value);
  delay(12);
  pump();
  return live();
}

// Upstream esp32_s3_m3508_single::ensureCurrentLimit(): requires IDLE, writes only RAM.
static bool ensureCurrentLimit() {
  long state = -1;
  float limit = NAN;
  if (!number("axis0.motor.config.current_lim", limit) || !integer("axis0.current_state", state)) return false;
  if (state != 1) return false;
  if (fabsf(limit - MOTOR_CURRENT_LIMIT_A) < 0.001f) return true;
  writeLine(String("w axis0.motor.config.current_lim ") + String(MOTOR_CURRENT_LIMIT_A, 1));
  serviceDelay(12);
  if (busy && cancelled) return false;
  float readback = NAN;
  if (!number("axis0.motor.config.current_lim", readback) ||
      fabsf(readback - MOTOR_CURRENT_LIMIT_A) >= 0.001f) return false;
  Serial.printf("A current limit set in RAM: %.1f A\n", readback);
  return true;
}

// Upstream enterMode(): ready check, optional IDLE transition, RAM current limit,
// mode/input readback, original target setup, closed-loop confirmation.
static uint8_t arm(uint8_t mode) {
  if (armedMode || arming) return BAD_STATE;
  cancelled = false;
  arming = true;
  lastLease = millis();
  long state = -1, ae = -1, me = -1, ee = -1, ce = -1, calibrated = 0, encoderReady = 0;
  if (!integer("axis0.current_state", state) || !integer("axis0.error", ae) ||
      !integer("axis0.motor.error", me) || !integer("axis0.encoder.error", ee) ||
      !integer("axis0.controller.error", ce) || !integer("axis0.motor.is_calibrated", calibrated) ||
      !integer("axis0.encoder.is_ready", encoderReady)) {
    return cancelled ? EXPIRED : UART_FAIL;
  }
  if (ae || me || ee || ce || !calibrated || !encoderReady) return NOT_READY;
  if (state != 1 && state != 8) return BAD_STATE;
  if (state == 8) {
    writeLine("w axis0.requested_state 1");
    bool atIdle = false;
    for (int i = 0; i < 20; ++i) {
      serviceDelay(50);
      if (cancelled) return EXPIRED;
      if (integer("axis0.current_state", state) && state == 1) { atIdle = true; break; }
    }
    if (!atIdle) return BAD_STATE;
  }
  currentLimitPending = false;
  if (!ensureCurrentLimit()) return cancelled ? EXPIRED : UART_FAIL;
  if (!writeChecked("axis0.controller.config.control_mode", mode == MODE_VELOCITY ? "2" : "3") ||
      !writeChecked("axis0.controller.config.input_mode", mode == MODE_VELOCITY ? "1" : "5")) {
    return cancelled ? EXPIRED : UART_FAIL;
  }
  long actualControl = -1, actualInput = -1;
  if (!integer("axis0.controller.config.control_mode", actualControl) ||
      !integer("axis0.controller.config.input_mode", actualInput) ||
      actualControl != (mode == MODE_VELOCITY ? 2 : 3) ||
      actualInput != (mode == MODE_VELOCITY ? 1 : 5)) return UART_FAIL;
  float lim = NAN;
  if (!number("axis0.controller.config.vel_limit", lim)) return cancelled ? EXPIRED : UART_FAIL;
  velocityLimit = lim;
  if (mode == MODE_VELOCITY) {
    if (!live()) return EXPIRED;
    writeLine("v 0 0 0");
    positionTarget = NAN;
  } else {
    float pos = NAN;
    if (!number("axis0.encoder.pos_estimate", pos)) return cancelled ? EXPIRED : UART_FAIL;
    if (!live()) return EXPIRED;
    writeLine("t 0 " + String(pos, 6));
    positionTarget = pos;
  }
  if (!writeChecked("axis0.requested_state", "8")) return cancelled ? EXPIRED : UART_FAIL;
  uint32_t start = millis();
  while (millis() - start < 1200) {
    if (integer("axis0.current_state", state) && state == 8) {
      if (cancelled) return EXPIRED;
      armedMode = mode;
      arming = false;
      return LINK_OK;
    }
    serviceDelay(20);
  }
  return cancelled ? EXPIRED : BAD_STATE;
}

static uint8_t setVelocity(float target) {
  if (!isfinite(target)) return OUT_OF_RANGE;
  if (armedMode != MODE_VELOCITY) return BAD_STATE;
  if (fabsf(target) > MAX_COMMAND_SPEED) return OUT_OF_RANGE;
  if (!isfinite(velocityLimit)) return NOT_READY;
  if (fabsf(target) > velocityLimit) return DRIVE_LIMIT;
  if (!(snapshot.flags & F_VALID) || snapshot.state != 8) return BAD_STATE;
  if (!live()) return EXPIRED;
  writeLine("v 0 " + String(target, 6) + " 0");
  return LINK_OK;
}

static uint8_t setPosition(float target) {
  if (!isfinite(target)) return OUT_OF_RANGE;
  if (armedMode != MODE_POSITION) return BAD_STATE;
  if (!(snapshot.flags & F_VALID) || snapshot.state != 8) return BAD_STATE;
  if (!live()) return EXPIRED;
  writeLine("t 0 " + String(target, 6));
  positionTarget = target;
  return LINK_OK;
}

static uint8_t moveRelative(float delta) {
  if (!isfinite(delta)) return OUT_OF_RANGE;
  if (armedMode != MODE_POSITION) return BAD_STATE;
  if (!isfinite(positionTarget)) return NOT_READY;
  float target = positionTarget + delta;
  if (!isfinite(target)) return OUT_OF_RANGE;
  if (!(snapshot.flags & F_VALID) || snapshot.state != 8) return BAD_STATE;
  if (!live()) return EXPIRED;
  writeLine("t 0 " + String(target, 6));
  positionTarget = target;
  return LINK_OK;
}

static uint8_t rebootDriver() {
  idle(false);
  serviceDelay(20);
  velocityLimit = NAN;
  positionTarget = NAN;
  snapshot = LinkPacket{};
  lastDriverValid = false;
  ++positionEpoch;
  // Do not report success merely because the command was queued on UART.
  // Confirm an actual reset: the driver must stop answering and then respond again.
  for (int attempt = 0; attempt < 2; ++attempt) {
    while (motor.available()) motor.read();
    writeLine("sr");
    uint32_t start = millis();
    bool sawDown = false;
    while (millis() - start < 5000) {
      long state = -1;
      bool ok = integer("axis0.current_state", state);
      if (!ok) sawDown = true;
      else if (sawDown) {
        Serial.println("A driver reboot confirmed (UART down -> up)");
        return LINK_OK;
      }
      serviceDelay(30);
    }
    if (sawDown) break;  // reset seen, but recovery did not finish within the confirmation window
  }
  Serial.println("A driver reboot NOT confirmed");
  return UART_FAIL;
}

// Upstream clearErrors(): may request IDLE first, then sc, exact reply, verify all errors zero.
static uint8_t clearFault() {
  long state = -1;
  if (!integer("axis0.current_state", state)) return cancelled ? EXPIRED : UART_FAIL;
  armedMode = 0;
  arming = false;
  if (state != 1) {
    idle(false);
    bool atIdle = false;
    for (int i = 0; i < 20; ++i) {
      serviceDelay(50);
      if (cancelled) return EXPIRED;
      if (integer("axis0.current_state", state) && state == 1) { atIdle = true; break; }
    }
    if (!atIdle) return BAD_STATE;
  }
  String response;
  if (!queryRaw("sc 0", response, 1500)) return cancelled ? EXPIRED : UART_FAIL;
  if (response != "errors cleared") return UART_FAIL;
  long values[4] = {-1, -1, -1, -1};
  const char *names[4] = {"axis0.error", "axis0.motor.error", "axis0.encoder.error", "axis0.controller.error"};
  for (int i = 0; i < 4; ++i) {
    if (!integer(names[i], values[i])) return cancelled ? EXPIRED : UART_FAIL;
  }
  for (int i = 0; i < 4; ++i) if (values[i] != 0) return NOT_READY;
  return LINK_OK;
}

static uint8_t saveBoard() {
  long state = -1;
  if (!integer("axis0.current_state", state)) return cancelled ? EXPIRED : UART_FAIL;
  if (state != 1) return BAD_STATE;
  writeLine("ss");
  serviceDelay(2500);
  if (cancelled) return EXPIRED;
  long after = -1;
  if (!integer("axis0.current_state", after)) return UART_FAIL;
  return after == 1 ? LINK_OK : BAD_STATE;
}

static bool feedback0(float &pos, float &vel) {
  String s;
  if (!queryRaw("f 0", s)) return false;
  char *end = nullptr;
  pos = strtof(s.c_str(), &end);
  if (end == s.c_str()) { readFailure = 2; return false; }
  vel = strtof(end, &end);
  while (*end == ' ' || *end == '\t') ++end;
  if (*end || !isfinite(pos) || !isfinite(vel)) { readFailure = 2; return false; }
  return true;
}

// Compact poll: 4 UART requests/axis instead of 16. Speed+position share one "f" reply.
static void pollStatus() {
  LinkPacket next{};
  long st = -1, ae = -1;
  float pos = NAN, vel = NAN, iq = NAN;
  uint8_t issue = 0;
  bool ok = true;
  if (!integer("axis0.current_state", st)) { ok = false; issue = 10 + readFailure; }
  if (ok && !integer("axis0.error", ae)) { ok = false; issue = 20 + readFailure; }
  if (ok && !feedback0(pos, vel)) { ok = false; issue = 90 + readFailure; }
  if (ok && !number("axis0.motor.current_control.Iq_measured", iq)) { ok = false; issue = 110 + readFailure; }
  if (ok) {
    if (!lastDriverValid) { ++positionEpoch; if (!positionEpoch) positionEpoch = 1; }
    lastDriverValid = true;
    next.flags = F_VALID;
    next.state = static_cast<int32_t>(st);
    next.axisError = static_cast<int32_t>(ae);
    next.position = pos;
    next.velocity = vel;
    next.iq = iq;
    next.positionEpoch = positionEpoch;
    if ((armedMode && st != 8) || (!armedMode && st == 8)) idle(false);
  } else {
    lastDriverValid = false;
    next.value = static_cast<float>(issue);
    if (armedMode || arming) idle(false);
    Serial.printf("A UART status issue=%u property=%u reason=%u\n", issue, issue / 10, issue % 10);
  }
  snapshot = next;
}
static void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!info || !info->src_addr || !data || len != sizeof(LinkPacket) ||
      memcmp(info->src_addr, W_AP_MAC, 6)) return;
  Incoming item;
  memcpy(&item.p, data, sizeof(item.p));
  xQueueSend(rxQueue, &item, 0);
}

void setup() {
  Serial.begin(115200);
  positionEpoch = esp_random();
  if (!positionEpoch) positionEpoch = 1;
  rxQueue = xQueueCreate(16, sizeof(Incoming));
  if (!rxQueue) { Serial.println("A RX queue failed"); while (true) delay(1000); }
  motor.begin(UART_BAUD, SERIAL_8N1, MOTOR_RX, MOTOR_TX);
  idle(false);  // Explicit wireless-node safety: start with an IDLE request.
  delay(250);
  String probeResponse;
  const bool probeOk = queryRaw("r axis0.current_state", probeResponse);
  Serial.printf("A UART_PROBE result=%s axis=0 RX=GPIO%d TX=GPIO%d baud=%lu response=%s\n",
                probeOk ? "REPLY" : "NO_REPLY", MOTOR_RX, MOTOR_TX,
                static_cast<unsigned long>(UART_BAUD), probeResponse.c_str());
  if (probeOk) currentLimitPending = !ensureCurrentLimit();

  WiFi.mode(WIFI_STA);
  uint32_t start = millis();
  while (!WiFi.STA.started() && millis() - start < 3000) delay(10);
  WiFi.setSleep(false);
  esp_wifi_set_channel(RADIO_CHANNEL, WIFI_SECOND_CHAN_NONE);
  uint8_t mac[6]{};
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("A STA MAC %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  if (esp_now_init() == ESP_OK && esp_now_register_recv_cb(onReceive) == ESP_OK) {
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, W_AP_MAC, 6);
    peer.channel = RADIO_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    radioReady = esp_now_add_peer(&peer) == ESP_OK;
  }
  Serial.printf("A radio %s; upstream M3508 single-axis port, input modes 1/5, position t-command\n",
                radioReady ? "ready" : "FAILED");
}

void loop() {
  pump();
  if (pending) {
    LinkPacket p = pendingPacket;
    pending = false;
    busy = true;
    cancelled = false;
    uint8_t result = BAD_COMMAND;
    if (p.type == SET_MODE) {
      if (p.arg == MODE_VELOCITY || p.arg == MODE_POSITION) result = arm(p.arg);
    } else if (p.type == SET_VELOCITY) {
      result = setVelocity(p.value);
    } else if (p.type == SET_POSITION) {
      result = setPosition(p.value);
    } else if (p.type == MOVE_RELATIVE) {
      result = moveRelative(p.value);
    } else if (p.type == REBOOT_DRIVER) {
      result = rebootDriver();
    } else if (p.type == CLEAR_FAULT) {
      result = clearFault();
    } else if (p.type == SAVE_BOARD) {
      result = saveBoard();
    }
    if (result != LINK_OK) idle(false);
    busy = false;
    sendReply(ACK, p.seq, result);
    Serial.printf("A command type=%u arg=%u result=%u\n", p.type, p.arg, result);
  }
  uint32_t now = millis();
  if (now - lastPoll >= STATUS_INTERVAL_MS) {
    lastPoll = now;
    pollStatus();
  }
  now = millis();
  if (currentLimitPending && !busy && currentLimitRetries < 10 && now - lastLimitAttempt >= 1000) {
    lastLimitAttempt = now;
    ++currentLimitRetries;
    currentLimitPending = !ensureCurrentLimit();
  }
  now = millis();
  if (sessionId && now - lastTelemetry >= TELEMETRY_INTERVAL_MS) {
    lastTelemetry = now;
    sendReply(TELEMETRY, lastSeq);
  }
  delay(2);
}
