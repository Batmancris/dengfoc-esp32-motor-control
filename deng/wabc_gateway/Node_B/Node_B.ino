#include <Arduino.h>
#include <atomic>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "link_protocol.h"

// B -> two dual-axis DengFOC boards, each used as a single-axis controller.
// Only local axis1 is active on each board (logical B0=board1/axis1, B1=board2/axis1).
// Local axis0 is NEVER addressed by this ESP32: no reads, writes, masks or queries.
// Control logic/property names/bounds follow upstream esp32_s3_n16r8 for the active axes.
static constexpr int UART_A_ID = 1, UART_B_ID = 2;
HardwareSerial uartA(UART_A_ID), uartB(UART_B_ID);
static constexpr int RX_A = 16, TX_A = 15, RX_B = 17, TX_B = 18;
static constexpr uint32_t UART_TIMEOUT = 150;
static constexpr float MAX_COMMAND_SPEED = 10.0f;
static constexpr uint32_t LEASE_MS = 1500;
// B reduction: old 2 active boards rotated at 100ms (200ms/axis, 18 queries).
// New: rotate every 250ms => 500ms/axis (-60% frequency) and 4 queries (far less data).
static constexpr uint32_t STATUS_ROTATE_MS = 250;

struct AxisState {
  uint8_t mode = 0;
  bool arming = false, timed = false;
  uint32_t lease = 0;
  float velocityLimit = NAN, positionTarget = NAN;
  uint32_t positionEpoch = 0;
  bool lastDriverValid = false;
  LinkPacket status{};
};
static constexpr uint8_t ACTIVE_AXES = 2;
static constexpr uint8_t ACTIVE_LOCAL_AXIS[ACTIVE_AXES] = {1, 1};
static AxisState axes[ACTIVE_AXES];
struct Incoming { LinkPacket p; };
static QueueHandle_t rxQueue = nullptr;
static uint32_t sessionId = 0, lastSeq = 0, lastPoll = 0;
static int pollAxis = 0, activeAxis = -1;
static bool radioReady = false, busy = false, cancelled = false, pending = false;
static LinkPacket command{};

static HardwareSerial &port(int a) { return a == 0 ? uartA : uartB; }
static int local(int a) { return ACTIVE_LOCAL_AXIS[a]; }
static String path(int a, const char *suffix) { return "axis" + String(local(a)) + "." + suffix; }
static void line(int a, const String &s) { port(a).println(s); }

static void idle(int a, bool cancelCurrent = true) {
  // Same ordered stop as upstream stopMotor(): zero velocity, then request IDLE.
  line(a, "v " + String(local(a)) + " 0 0");
  delay(10);
  line(a, "w " + path(a, "requested_state") + " 1");
  axes[a].mode = 0;
  axes[a].arming = false;
  axes[a].timed = false;
  if (cancelCurrent && (!busy || activeAxis == a)) cancelled = true;
}

static void idleAll(bool cancelCurrent = true) {
  for (int a = 0; a < ACTIVE_AXES; ++a) idle(a, cancelCurrent);
}

static void reply(uint8_t type, uint32_t seq, int a, uint8_t result = LINK_OK) {
  if (!radioReady || !sessionId || a < 0 || a >= ACTIVE_AXES) return;
  LinkPacket p = axes[a].status;
  p.type = type;
  p.seq = seq;
  p.session = sessionId;
  p.result = result;
  p.axis = static_cast<uint8_t>(a);
  p.arg = 0;
  p.reserved = 0;
  p.flags &= (F_VALID | F_CALIBRATED | F_ENCODER_READY);
  if (axes[a].mode) p.flags |= F_ARMED | (axes[a].mode == MODE_VELOCITY ? F_VEL : F_POS);
  if (linkSeal(p)) esp_now_send(W_AP_MAC, reinterpret_cast<const uint8_t *>(&p), sizeof(p));
}

static void pump() {
  if (!rxQueue) return;
  Incoming i;
  while (xQueueReceive(rxQueue, &i, 0) == pdTRUE) {
    LinkPacket &p = i.p;
    if (!linkValid(p)) continue;
    if (p.type == HELLO && p.session && p.session != sessionId) {
      idleAll();
      pending = false;
      sessionId = p.session;
      lastSeq = 0;
    }
    if (!sessionId || p.session != sessionId || static_cast<int32_t>(p.seq - lastSeq) <= 0) continue;
    lastSeq = p.seq;
    if (p.type == HELLO) {
      for (int a = 0; a < ACTIVE_AXES; ++a) reply(TELEMETRY, p.seq, a);
      continue;
    }
    if (p.type == PROBE) {
      reply(PROBE_REPLY, p.seq, p.axis < ACTIVE_AXES ? p.axis : 0);
      continue;
    }
    if (p.axis >= ACTIVE_AXES) continue;
    const int a = p.axis;
    if (p.type == LEASE) {
      if (axes[a].mode || axes[a].arming) axes[a].lease = millis();
      continue;
    }
    if (p.type == STOP) {
      // A STOP supersedes any not-yet-started node command, matching the gateway view.
      idle(a);
      pending = false;
      if (busy) cancelled = true;
      reply(ACK, p.seq, a);
      continue;
    }
    if (p.type < SET_MODE || (p.type > SET_PID && p.type != REBOOT_DRIVER && p.type != MOVE_RELATIVE)) {
      reply(ACK, p.seq, a, BAD_COMMAND);
      continue;
    }
    if (busy || pending) {
      reply(ACK, p.seq, a, LINK_BUSY);
      continue;
    }
    command = p;
    pending = true;
  }
  uint32_t now = millis();
  for (int a = 0; a < ACTIVE_AXES; ++a) {
    if ((axes[a].mode || axes[a].arming) && now - axes[a].lease > LEASE_MS) {
      idle(a);
      Serial.printf("B%d control lease expired; requested IDLE\n", a);
    }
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

// 0 success, 1 no RX timeout, 2 invalid response, 3 cancelled,
// 4 partial RX timeout, 5 UART driver error during query.
static uint8_t readFailure = 0;
static std::atomic<uint32_t> uartErrors[2]{};
static uint32_t txBytes[2]{}, rxBytes[2]{}, staleBytes[2]{}, lastReport[2]{};
static uint32_t lastQuery[2]{}, failedQuery[2]{};
static bool pollingStatus = false;

static bool queryRaw(int a, const String &command, String &response, uint32_t timeoutMs = UART_TIMEOUT) {
  readFailure = 1;
  HardwareSerial &s = port(a);
  // Logical axes are now 0=uartA and 1=uartB. The old four-axis grouping
  // (0/1 -> port0, 2/3 -> port1) would wrongly share backoff and counters,
  // making one powered-off board mark the other board offline as well.
  int n = a;
  // Keep the original ASCII property protocol; throttle only the query scheduling.
  if (failedQuery[n] && millis() - failedQuery[n] < 750) return false;
  const uint32_t gap = pollingStatus ? 8 : 50;
  while (lastQuery[n] && millis() - lastQuery[n] < gap) {
    pump();
    if (busy && cancelled) { readFailure = 3; return false; }
    delay(1);
  }
  uint32_t errorsBefore = uartErrors[n].load();
  while (s.available()) { s.read(); ++staleBytes[n]; }
  txBytes[n] += s.println(command);
  lastQuery[n] = millis();
  response = "";
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    pump();
    if (busy && cancelled) { readFailure = 3; return false; }
    while (s.available()) {
      char c = static_cast<char>(s.read());
      ++rxBytes[n];
      if (c == '\n' || c == '!') {
        response.trim();
        if (response.length()) { readFailure = 0; failedQuery[n] = 0; return true; }
      } else if (c != '\r' && response.length() < 96) {
        response += c;
      }
    }
    delay(1);
  }
  if (uartErrors[n].load() != errorsBefore) readFailure = 5;
  else if (response.length()) readFailure = 4;
  failedQuery[n] = millis();
  return false;
}

static bool query(int a, const char *prop, String &response, uint32_t timeoutMs = UART_TIMEOUT) {
  return queryRaw(a, String("r ") + path(a, prop), response, timeoutMs);
}

static bool integer(int a, const char *prop, long &out) {
  String s;
  if (!query(a, prop, s)) return false;
  if (s == "true") { out = 1; return true; }
  if (s == "false") { out = 0; return true; }
  if (s.endsWith("d") || s.endsWith("D")) s.remove(s.length() - 1);
  char *end = nullptr;
  long v = strtol(s.c_str(), &end, 0);
  if (end == s.c_str() || *end) { readFailure = 2; return false; }
  out = v;
  return true;
}

static bool number(int a, const char *prop, float &out) {
  String s;
  if (!query(a, prop, s)) return false;
  char *end = nullptr;
  float v = strtof(s.c_str(), &end);
  if (end == s.c_str() || *end || !isfinite(v)) { readFailure = 2; return false; }
  out = v;
  return true;
}

static bool writeProp(int a, const String &prop, const String &value) {
  pump();
  if (cancelled) return false;
  line(a, "w " + path(a, prop.c_str()) + " " + value);
  delay(12);
  pump();
  return !cancelled;
}

// Upstream enterMode(): readiness, IDLE transition if needed, mode/input readback,
// original zero/target setup, then CLOSED_LOOP confirmation.
static uint8_t armAxis(int a, uint8_t mode) {
  if (axes[a].mode || axes[a].arming) return BAD_STATE;
  axes[a].arming = true;
  axes[a].lease = millis();
  long state = -1, ae = -1, me = -1, ee = -1, ce = -1, calibrated = 0, encoderReady = 0;
  if (!integer(a, "current_state", state) || !integer(a, "error", ae) ||
      !integer(a, "motor.error", me) || !integer(a, "encoder.error", ee) ||
      !integer(a, "controller.error", ce) || !integer(a, "motor.is_calibrated", calibrated) ||
      !integer(a, "encoder.is_ready", encoderReady)) {
    return cancelled ? EXPIRED : UART_FAIL;
  }
  if (state != 1 && state != 8) return BAD_STATE;
  if (ae || me || ee || ce || !calibrated || !encoderReady) return NOT_READY;
  if (state == 8) {
    if (!writeProp(a, "requested_state", "1")) return cancelled ? EXPIRED : UART_FAIL;
    bool atIdle = false;
    for (int i = 0; i < 20; ++i) {
      serviceDelay(50);
      if (cancelled) return EXPIRED;
      if (integer(a, "current_state", state) && state == 1) { atIdle = true; break; }
    }
    if (!atIdle) return BAD_STATE;
  }
  if (!writeProp(a, "controller.config.control_mode", mode == MODE_VELOCITY ? "2" : "3") ||
      !writeProp(a, "controller.config.input_mode", mode == MODE_VELOCITY ? "1" : "5")) {
    return cancelled ? EXPIRED : UART_FAIL;
  }
  long actualMode = -1, actualInput = -1;
  if (!integer(a, "controller.config.control_mode", actualMode) ||
      !integer(a, "controller.config.input_mode", actualInput) ||
      actualMode != (mode == MODE_VELOCITY ? 2 : 3) ||
      actualInput != (mode == MODE_VELOCITY ? 1 : 5)) return UART_FAIL;
  float lim = NAN;
  if (!number(a, "controller.config.vel_limit", lim)) return cancelled ? EXPIRED : UART_FAIL;
  axes[a].velocityLimit = lim;
  if (mode == MODE_VELOCITY) {
    if (cancelled) return EXPIRED;
    line(a, "v " + String(local(a)) + " 0 0");
    axes[a].positionTarget = NAN;
  } else {
    float pos = NAN;
    if (!number(a, "encoder.pos_estimate", pos)) return cancelled ? EXPIRED : UART_FAIL;
    if (cancelled) return EXPIRED;
    // Upstream original: trapezoidal trajectory input with t, holding current position.
    line(a, "t " + String(local(a)) + " " + String(pos, 6));
    axes[a].positionTarget = pos;
  }
  if (!writeProp(a, "requested_state", "8")) return cancelled ? EXPIRED : UART_FAIL;
  uint32_t start = millis();
  while (millis() - start < 1200) {
    if (integer(a, "current_state", state) && state == 8) {
      if (cancelled) return EXPIRED;
      axes[a].mode = mode;
      axes[a].arming = false;
      return LINK_OK;
    }
    serviceDelay(20);
    if (cancelled) return EXPIRED;
  }
  return cancelled ? EXPIRED : BAD_STATE;
}

static uint8_t setVelocity(int a, float target) {
  if (!isfinite(target)) return OUT_OF_RANGE;
  if (axes[a].mode != MODE_VELOCITY) return BAD_STATE;
  if (fabsf(target) > MAX_COMMAND_SPEED) return OUT_OF_RANGE;
  if (!isfinite(axes[a].velocityLimit)) return NOT_READY;
  if (fabsf(target) > axes[a].velocityLimit) return DRIVE_LIMIT;
  if (!(axes[a].status.flags & F_VALID) || axes[a].status.state != 8) return BAD_STATE;
  if (cancelled) return EXPIRED;
  line(a, "v " + String(local(a)) + " " + String(target, 6) + " 0");
  return LINK_OK;
}

static uint8_t setPosition(int a, float target) {
  if (!isfinite(target)) return OUT_OF_RANGE;
  if (axes[a].mode != MODE_POSITION) return BAD_STATE;
  if (!(axes[a].status.flags & F_VALID) || axes[a].status.state != 8) return BAD_STATE;
  if (cancelled) return EXPIRED;
  line(a, "t " + String(local(a)) + " " + String(target, 6));
  axes[a].positionTarget = target;
  return LINK_OK;
}

static uint8_t moveRelative(int a, float delta) {
  if (!isfinite(delta)) return OUT_OF_RANGE;
  if (axes[a].mode != MODE_POSITION) return BAD_STATE;
  if (!isfinite(axes[a].positionTarget)) return NOT_READY;
  float target = axes[a].positionTarget + delta;
  if (!isfinite(target)) return OUT_OF_RANGE;
  if (!(axes[a].status.flags & F_VALID) || axes[a].status.state != 8) return BAD_STATE;
  if (cancelled) return EXPIRED;
  line(a, "t " + String(local(a)) + " " + String(target, 6));
  axes[a].positionTarget = target;
  return LINK_OK;
}

static uint8_t rebootDriver(int a) {
  idle(a, false);
  serviceDelay(20);
  axes[a].velocityLimit = NAN;
  axes[a].positionTarget = NAN;
  axes[a].status = LinkPacket{};
  axes[a].lastDriverValid = false;
  ++axes[a].positionEpoch;
  HardwareSerial &s = port(a);
  for (int attempt = 0; attempt < 2; ++attempt) {
    while (s.available()) s.read();
    line(a, "sr");
    uint32_t start = millis();
    bool sawDown = false;
    while (millis() - start < 5000) {
      long state = -1;
      bool ok = integer(a, "current_state", state);
      if (!ok) sawDown = true;
      else if (sawDown) {
        Serial.printf("B%d driver reboot confirmed (UART down -> up)\n", a);
        return LINK_OK;
      }
      serviceDelay(30);
    }
    if (sawDown) break;
  }
  Serial.printf("B%d driver reboot NOT confirmed\n", a);
  return UART_FAIL;
}

// Upstream setPidGain(): exact key bounds, IDLE/closed-loop rules, write then readback tolerance.
static uint8_t setPid(int a, uint8_t key, float value) {
  const char *suffix = nullptr;
  float maximum = 0;
  if (key == PID_POS) { suffix = "pos_gain"; maximum = 100.0f; }
  else if (key == PID_VELOCITY) { suffix = "vel_gain"; maximum = 50.0f; }
  else if (key == PID_VELOCITY_I) { suffix = "vel_integrator_gain"; maximum = 100.0f; }
  else return BAD_COMMAND;
  if (!isfinite(value) || value < 0.0f || value > maximum) return OUT_OF_RANGE;
  long state = -1;
  if (!integer(a, "current_state", state)) return cancelled ? EXPIRED : UART_FAIL;
  if (state != 1 && !(state == 8 && key != PID_POS)) return BAD_STATE;
  String relative = String("controller.config.") + suffix;
  String prop = path(a, relative.c_str());
  String command = "w " + prop + " " + String(value, 6);
  pump();
  if (cancelled) return EXPIRED;
  line(a, command);
  delay(12);
  pump();
  if (cancelled) return EXPIRED;
  float verified = NAN;
  String rawRead;
  // query() adds axisN. itself, so pass the relative property name.
  bool gotRead = query(a, relative.c_str(), rawRead);
  bool readOk = false;
  if (gotRead) {
    char *end = nullptr;
    verified = strtof(rawRead.c_str(), &end);
    readOk = end != rawRead.c_str() && *end == '\0' && isfinite(verified);
    if (!readOk) readFailure = 2;
  }
  if (!readOk || fabsf(verified - value) > fmaxf(0.0005f, fabsf(value) * 0.002f)) {
    Serial.printf("B%d PID readback failed prop=%s readOk=%d verified=%.8f expected=%.8f readFailure=%u raw=[%s]\n",
                  a, prop.c_str(), readOk ? 1 : 0, verified, value, readFailure, rawRead.c_str());
    return cancelled ? EXPIRED : UART_FAIL;
  }
  Serial.printf("B%d %s verified %.5f\n", a, suffix, verified);
  return LINK_OK;
}

// Upstream clearErrors(): request IDLE when needed, sc, exact reply, verify all four errors.
static uint8_t clearFault(int a) {
  long state = -1;
  if (!integer(a, "current_state", state)) return cancelled ? EXPIRED : UART_FAIL;
  axes[a].mode = 0;
  axes[a].arming = false;
  if (state != 1) {
    idle(a, false);
    bool atIdle = false;
    for (int i = 0; i < 20; ++i) {
      serviceDelay(50);
      if (cancelled) return EXPIRED;
      if (integer(a, "current_state", state) && state == 1) { atIdle = true; break; }
    }
    if (!atIdle) return BAD_STATE;
  }
  HardwareSerial &s = port(a);
  while (s.available()) s.read();
  line(a, "sc " + String(local(a)));
  uint32_t start = millis();
  String response;
  bool gotLine = false;
  while (millis() - start < 1500) {
    pump();
    if (cancelled) return EXPIRED;
    while (s.available()) {
      char c = static_cast<char>(s.read());
      if (c == '\n' || c == '!') {
        response.trim();
        if (response.length()) { gotLine = true; break; }
      } else if (c != '\r' && response.length() < 96) response += c;
    }
    if (gotLine) break;
    delay(1);
  }
  if (!gotLine || response != "errors cleared") return UART_FAIL;
  long values[4] = {-1, -1, -1, -1};
  const char *names[4] = {"error", "motor.error", "encoder.error", "controller.error"};
  for (int i = 0; i < 4; ++i) {
    if (!integer(a, names[i], values[i])) return cancelled ? EXPIRED : UART_FAIL;
  }
  for (int i = 0; i < 4; ++i) if (values[i] != 0) return NOT_READY;
  return LINK_OK;
}

// Single-channel adaptation: each logical axis is one board's active local axis1.
// Only that active axis is read before/after ss; the unused local axis0 is never addressed.
static uint8_t saveBoard(int a) {
  long state = -1;
  if (!integer(a, "current_state", state)) return cancelled ? EXPIRED : UART_FAIL;
  if (state != 1) return BAD_STATE;
  line(a, "ss");
  serviceDelay(2500);
  if (cancelled) return EXPIRED;
  if (!integer(a, "current_state", state)) return cancelled ? EXPIRED : UART_FAIL;
  return state == 1 ? LINK_OK : BAD_STATE;
}

static bool statusFailed[ACTIVE_AXES]{};
static uint8_t lastIssue[ACTIVE_AXES]{};
static bool feedbackB(int a, float &pos, float &vel) {
  String s;
  if (!queryRaw(a, String("f ") + String(local(a)), s)) return false;
  char *end = nullptr;
  pos = strtof(s.c_str(), &end);
  if (end == s.c_str()) { readFailure = 2; return false; }
  vel = strtof(end, &end);
  while (*end == ' ' || *end == '\t') ++end;
  if (*end || !isfinite(pos) || !isfinite(vel)) { readFailure = 2; return false; }
  return true;
}

// Compact poll: 4 requests per active local axis1 instead of 18.
static void pollStatus(int a) {
  LinkPacket p{};
  long st = -1, ae = -1;
  float pos = NAN, vel = NAN, iq = NAN;
  uint8_t issue = 0;
  bool ok = true;
  if (!integer(a, "current_state", st)) { ok = false; issue = 10 + readFailure; }
  if (ok && !integer(a, "error", ae)) { ok = false; issue = 20 + readFailure; }
  if (ok && !feedbackB(a, pos, vel)) { ok = false; issue = 90 + readFailure; }
  if (ok && !number(a, "motor.current_control.Iq_measured", iq)) { ok = false; issue = 110 + readFailure; }
  if (ok) {
    if (!axes[a].lastDriverValid) { ++axes[a].positionEpoch; if (!axes[a].positionEpoch) axes[a].positionEpoch = 1; }
    axes[a].lastDriverValid = true;
    p.flags = F_VALID;
    p.state = static_cast<int32_t>(st);
    p.axisError = static_cast<int32_t>(ae);
    p.position = pos;
    p.velocity = vel;
    p.iq = iq;
    p.positionEpoch = axes[a].positionEpoch;
    if ((axes[a].mode && st != 8) || (!axes[a].mode && st == 8)) idle(a, false);
    if (statusFailed[a]) Serial.printf("B%d UART recovered\n", a);
    statusFailed[a] = false;
    lastIssue[a] = 0;
  } else {
    axes[a].lastDriverValid = false;
    p.value = static_cast<float>(issue);
    if (axes[a].mode || axes[a].arming) idle(a, false);
    if (!statusFailed[a] || lastIssue[a] != issue) {
      Serial.printf("B%d UART status issue=%u property=%u reason=%u\n", a, issue, issue / 10, issue % 10);
      statusFailed[a] = true;
      lastIssue[a] = issue;
    }
    int n = a;
    if (millis() - lastReport[n] >= 5000) {
      lastReport[n] = millis();
      Serial.printf("boardPort%d hwUART%d txQueued=%lu rx=%lu stale=%lu rxErrors=%lu lastIssue=%u\n",
                    n + 1, n == 0 ? UART_A_ID : UART_B_ID, static_cast<unsigned long>(txBytes[n]),
                    static_cast<unsigned long>(rxBytes[n]), static_cast<unsigned long>(staleBytes[n]),
                    static_cast<unsigned long>(uartErrors[n].load()), issue);
    }
  }
  axes[a].status = p;
}
static void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!info || !info->src_addr || !data || len != sizeof(LinkPacket) ||
      memcmp(info->src_addr, W_AP_MAC, 6)) return;
  Incoming i;
  memcpy(&i.p, data, sizeof(i.p));
  xQueueSend(rxQueue, &i, 0);
}

void setup() {
  Serial.begin(115200);
  for (int a = 0; a < ACTIVE_AXES; ++a) {
    axes[a].positionEpoch = esp_random();
    if (!axes[a].positionEpoch) axes[a].positionEpoch = 1;
  }
  rxQueue = xQueueCreate(24, sizeof(Incoming));
  if (!rxQueue) { Serial.println("B RX queue failed"); while (true) delay(1000); }
  uartA.begin(115200, SERIAL_8N1, RX_A, TX_A);
  uartB.begin(115200, SERIAL_8N1, RX_B, TX_B);
  uartA.onReceiveError([](hardwareSerial_error_t) { uartErrors[0].fetch_add(1); });
  uartB.onReceiveError([](hardwareSerial_error_t) { uartErrors[1].fetch_add(1); });
  idleAll(false);  // Only the two active local axis1 channels; local axis0 is never addressed.
  WiFi.mode(WIFI_STA);
  uint32_t t = millis();
  while (!WiFi.STA.started() && millis() - t < 3000) delay(10);
  WiFi.setSleep(false);
  esp_wifi_set_channel(RADIO_CHANNEL, WIFI_SECOND_CHAN_NONE);
  uint8_t mac[6]{};
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("B STA MAC %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  if (esp_now_init() == ESP_OK && esp_now_register_recv_cb(onReceive) == ESP_OK) {
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, W_AP_MAC, 6);
    peer.channel = RADIO_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    radioReady = esp_now_add_peer(&peer) == ESP_OK;
  }
  Serial.printf("B radio %s; two dual boards each SINGLE active local axis1 (logical B0=board1/axis1, B1=board2/axis1); local axis0 receives ZERO UART frames\n",
                radioReady ? "ready" : "FAILED");
}

void loop() {
  pump();
  if (pending) {
    LinkPacket p = command;
    pending = false;
    busy = true;
    cancelled = false;
    activeAxis = p.axis;
    const int a = activeAxis;
    uint8_t result = BAD_COMMAND;
    if (p.type == SET_MODE) {
      if (p.arg == MODE_VELOCITY || p.arg == MODE_POSITION) result = armAxis(a, p.arg);
    } else if (p.type == SET_VELOCITY) {
      result = setVelocity(a, p.value);
    } else if (p.type == SET_POSITION) {
      result = setPosition(a, p.value);
    } else if (p.type == MOVE_RELATIVE) {
      result = moveRelative(a, p.value);
    } else if (p.type == REBOOT_DRIVER) {
      result = rebootDriver(a);
    } else if (p.type == CLEAR_FAULT) {
      result = clearFault(a);
    } else if (p.type == SAVE_BOARD) {
      result = saveBoard(a);
    } else if (p.type == SET_PID) {
      result = setPid(a, p.arg, p.value);
    }
    if (result != LINK_OK && (p.type == SET_MODE || p.type == SET_VELOCITY || p.type == SET_POSITION || p.type == MOVE_RELATIVE)) {
      idle(a, false);
    }
    busy = false;
    activeAxis = -1;
    reply(ACK, p.seq, a, result);
    Serial.printf("B%d command type=%u arg=%u value=%.4f result=%u\n", a, p.type, p.arg, p.value, result);
  }
  uint32_t now = millis();
  if (now - lastPoll >= STATUS_ROTATE_MS) {
    lastPoll = now;
    int a = pollAxis;
    pollAxis = (pollAxis + 1) % ACTIVE_AXES;
    pollingStatus = true;
    pollStatus(a);
    pollingStatus = false;
    if (sessionId) reply(TELEMETRY, lastSeq, a);
  }
  delay(2);
}
