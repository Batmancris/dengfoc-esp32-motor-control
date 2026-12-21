#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <Preferences.h>
#include "link_protocol.h"

// Unified W gateway: transport, cache, web UI and safety leases for A (1 axis) + B (4 axes).
// Motor logic, bounds and driver property names live in Node_A / Node_B.
static const char AP_NAME[] = "M3508-Gateway";
#include "gateway_config.h"  // local, git-ignored AP password (copy gateway_config.example.h)
static constexpr int NODE_COUNT = 3;
static const uint8_t *const nodeMacs[NODE_COUNT] = {A_STA_MAC, B_STA_MAC, C_STA_MAC};
static const uint8_t nodeAxes[NODE_COUNT] = {1, 2, 1};
static const char *const nodeNames[NODE_COUNT] = {"A", "B", "C"};
static const char *const nodeLabels[NODE_COUNT] = {
    "A · 单轴 M3508", "B · 两个单路 M2006", "C · 双路板 axis1 M3508"};
static const uint32_t onlineMs[NODE_COUNT] = {2500, 3500, 2500};

static constexpr uint32_t CLIENT_LEASE_MS = 800;
static constexpr uint32_t LEASE_TX_MS = 200;
static constexpr uint32_t HELLO_INTERVAL_MS = 1000;
static constexpr uint32_t COMMAND_TIMEOUT_MS = 12000;
static constexpr uint32_t PROBE_INTERVAL_MS = 1000;
static constexpr uint32_t PROBE_TIMEOUT_MS = 1500;
static constexpr unsigned PROBE_WINDOW = 120;
static constexpr unsigned PROBE_SLOTS = 12;

struct Received {
  LinkPacket packet;
  uint8_t mac[6];
};
struct AxisState {
  LinkPacket status{};
  uint32_t seen = 0;
  uint32_t leaseAt = 0;
};
struct NodeState {
  AxisState axes[4]{};
  uint32_t lastHello = 0;
  uint32_t lastLeaseTx = 0;
  uint32_t pending = 0;
  uint32_t pendingAt = 0;
  uint32_t ackSeq = 0;
  uint8_t pendingAxis = 0;
  uint8_t pendingType = 0, pendingArg = 0;
  float pendingValue = 0;
  uint8_t ackResult = 0;
  uint8_t leaseMask = 0;
};
struct ProbeSlot {
  uint32_t seq = 0;
  uint32_t started = 0;
  bool live = false;
};
struct ProbeSample {
  uint16_t rttMs = 0;
  uint8_t outcome = 0;  // 0 success, 1 timeout, 2 local enqueue failure
};

static NodeState nodes[NODE_COUNT];
static NodeState &node(int n) { return nodes[n]; }
static QueueHandle_t rxQueue = nullptr;
static WebServer web(80);
static uint32_t sessionId = 0, nextSeq = 0;
static bool radioReady = false, peerReady[NODE_COUNT]{};
static String webToken;
static uint32_t droppedRx = 0;

static ProbeSlot probes[NODE_COUNT][PROBE_SLOTS]{};
static ProbeSample samples[NODE_COUNT][PROBE_WINDOW]{};
static unsigned sampleCount[NODE_COUNT]{};
static unsigned sampleHead[NODE_COUNT]{};
static uint32_t lastProbe[NODE_COUNT]{};

// W-side persistent record. Total position is continuous across driver/node restarts:
// same epoch => add raw-position delta; new epoch => keep total and start a new raw baseline.
struct __attribute__((packed)) StoredAxisRecord {
  uint32_t magic;
  float totalPosition;
  float lastRaw;
  uint32_t epoch;
  float setSpeed;
  uint8_t mode;       // 0 none, 1 velocity, 2 position
  uint8_t reserved[3];
};
struct AxisRecord {
  float totalPosition = 0;
  float lastRaw = NAN;
  uint32_t epoch = 0;
  float setSpeed = 0;
  uint8_t mode = 0;
  bool have = false, dirty = false;
  uint32_t lastSaved = 0;
};
static constexpr uint32_t RECORD_MAGIC = 0x57414231;
static constexpr uint32_t RECORD_SAVE_MS = 2000;
static AxisRecord records[NODE_COUNT][4];
static Preferences prefs;
static bool recordStoreReady = false;

static void recordKey(int n, int a, char *key) {
  key[0] = (char)tolower(nodeNames[n][0]);
  key[1] = (char)('0' + a);
  key[2] = 0;
}

static void persistRecord(int n, int a) {
  AxisRecord &r = records[n][a];
  if (!recordStoreReady || !r.have) return;
  StoredAxisRecord s{};
  s.magic = RECORD_MAGIC;
  s.totalPosition = r.totalPosition;
  s.lastRaw = r.lastRaw;
  s.epoch = r.epoch;
  s.setSpeed = r.setSpeed;
  s.mode = r.mode;
  char key[4];
  recordKey(n, a, key);
  prefs.putBytes(key, &s, sizeof(s));
  r.dirty = false;
  r.lastSaved = millis();
}

static void loadRecords() {
  recordStoreReady = prefs.begin("w-records", false);
  if (!recordStoreReady) return;
  for (int n = 0; n < NODE_COUNT; ++n) {
    for (int a = 0; a < nodeAxes[n]; ++a) {
      StoredAxisRecord s{};
      char key[4];
      recordKey(n, a, key);
      if (prefs.getBytes(key, &s, sizeof(s)) == sizeof(s) && s.magic == RECORD_MAGIC &&
          isfinite(s.totalPosition) && isfinite(s.lastRaw) && isfinite(s.setSpeed) && s.mode <= MODE_POSITION) {
        AxisRecord &r = records[n][a];
        r.totalPosition = s.totalPosition;
        r.lastRaw = s.lastRaw;
        r.epoch = s.epoch;
        r.setSpeed = s.setSpeed;
        r.mode = s.mode;
        r.have = true;
        r.dirty = false;
        r.lastSaved = millis();
        Serial.printf("W record restored %s%d total=%.4f mode=%u setSpeed=%.4f epoch=%08lX\n",
                      nodeNames[n], a, r.totalPosition, r.mode, r.setSpeed, static_cast<unsigned long>(r.epoch));
      }
    }
  }
}

static void updateRecordFromTelemetry(int n, int a, const LinkPacket &p) {
  if (!(p.flags & F_VALID) || !isfinite(p.position)) return;
  AxisRecord &r = records[n][a];
  if (!r.have) {
    r.totalPosition = p.position;
    r.lastRaw = p.position;
    r.epoch = p.positionEpoch;
    r.have = true;
    r.dirty = true;
  } else if (p.positionEpoch != r.epoch) {
    // Node or driver reboot: never subtract the encoder jump from the accumulated total.
    r.epoch = p.positionEpoch;
    r.lastRaw = p.position;
    r.dirty = true;
  } else {
    float delta = p.position - r.lastRaw;
    if (isfinite(delta)) {
      if (fabsf(delta) > 1e-6f) { r.totalPosition += delta; r.dirty = true; }
      r.lastRaw = p.position;
    }
  }
}

static bool online(int n, int a) {
  return nodes[n].axes[a].seen && millis() - nodes[n].axes[a].seen < onlineMs[n];
}
static bool nodeOnline(int n) {
  for (int a = 0; a < nodeAxes[n]; ++a) if (online(n, a)) return true;
  return false;
}

static void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!info || !info->src_addr || !data || len != sizeof(LinkPacket)) return;
  Received item;
  memcpy(item.mac, info->src_addr, 6);
  memcpy(&item.packet, data, sizeof(item.packet));
  if (xQueueSend(rxQueue, &item, 0) != pdTRUE) ++droppedRx;
}

static bool sendLink(int n, uint8_t type, uint8_t axis = 0, uint8_t arg = 0, float value = 0) {
  if (!radioReady || n < 0 || n >= NODE_COUNT || !peerReady[n]) return false;
  LinkPacket p{};
  p.type = type;
  p.axis = axis;
  p.arg = arg;
  p.value = value;
  p.session = sessionId;
  p.seq = ++nextSeq;
  return linkSeal(p) && esp_now_send(nodeMacs[n], reinterpret_cast<const uint8_t *>(&p), sizeof(p)) == ESP_OK;
}

static void recordProbe(int n, uint8_t outcome, uint16_t rtt = 0) {
  samples[n][sampleHead[n]] = {rtt, outcome};
  sampleHead[n] = (sampleHead[n] + 1) % PROBE_WINDOW;
  if (sampleCount[n] < PROBE_WINDOW) ++sampleCount[n];
}

static void receiveProbe(int n, uint32_t seq, uint32_t now) {
  for (auto &slot : probes[n]) {
    if (!slot.live || slot.seq != seq) continue;
    uint32_t elapsed = now - slot.started;
    slot.live = false;
    if (elapsed >= PROBE_TIMEOUT_MS) recordProbe(n, 1);
    else recordProbe(n, 0, static_cast<uint16_t>(elapsed));
    return;
  }
}

static void serviceProbe(int n, uint32_t now) {
  for (auto &slot : probes[n]) {
    if (slot.live && now - slot.started >= PROBE_TIMEOUT_MS) {
      slot.live = false;
      recordProbe(n, 1);
    }
  }
  if (now - lastProbe[n] < PROBE_INTERVAL_MS) return;
  lastProbe[n] = now;
  for (auto &slot : probes[n]) {
    if (slot.live) continue;
    if (!sendLink(n, PROBE, 0)) {
      recordProbe(n, 2);
      return;
    }
    slot.seq = nextSeq;
    slot.started = now;
    slot.live = true;
    return;
  }
}

static String probeJson(int n) {
  unsigned timeouts = 0, enqueue = 0, successes = 0;
  uint32_t rttSum = 0;
  for (unsigned i = 0; i < sampleCount[n]; ++i) {
    const ProbeSample &s = samples[n][i];
    if (s.outcome == 1) ++timeouts;
    else if (s.outcome == 2) ++enqueue;
    else { ++successes; rttSum += s.rttMs; }
  }
  String loss = sampleCount[n] ? String(100.0f * (timeouts + enqueue) / sampleCount[n], 2) : String("null");
  String mean = successes ? String(static_cast<float>(rttSum) / successes, 1) : String("null");
  return String("{\"samples\":") + sampleCount[n] + ",\"timeouts\":" + timeouts +
         ",\"enqueueFailures\":" + enqueue + ",\"lossPct\":" + loss + ",\"meanRttMs\":" + mean + "}";
}

static bool authorized() {
  return web.hasArg("token") && web.arg("token") == webToken;
}

static void reply(bool ok, const char *message, int code = 200, uint32_t id = 0) {
  web.send(code, "application/json", String("{\"ok\":") + (ok ? "true" : "false") +
           ",\"message\":\"" + message + "\",\"seq\":" + id + "}");
}

// A STOP clears the addressed axis lease and supersedes the node-wide pending view.
// Node_B follows the same rule: any STOP cancels a not-yet-started command and an executing command.
static bool stopAxis(int n, int a) {
  NodeState &s = nodes[n];
  s.leaseMask &= ~(1u << a);
  s.pending = 0;
  return sendLink(n, STOP, static_cast<uint8_t>(a));
}

static bool stopNode(int n) {
  NodeState &s = nodes[n];
  s.leaseMask = 0;
  s.pending = 0;
  bool ok = false;
  for (int a = 0; a < nodeAxes[n]; ++a) {
    if (sendLink(n, STOP, static_cast<uint8_t>(a))) ok = true;
  }
  return ok;
}

static void serviceRx() {
  Received r;
  uint32_t now = millis();
  while (xQueueReceive(rxQueue, &r, 0) == pdTRUE) {
    int n = -1;
    for (int i = 0; i < NODE_COUNT; ++i) {
      if (!memcmp(r.mac, nodeMacs[i], 6)) { n = i; break; }
    }
    LinkPacket &p = r.packet;
    if (n < 0 || !linkValid(p) || p.session != sessionId) continue;
    if (p.type == PROBE_REPLY) {
      receiveProbe(n, p.seq, now);
      continue;
    }
    if ((p.type != ACK && p.type != TELEMETRY) || p.axis >= nodeAxes[n]) continue;
    if (!linkFiniteTelemetry(p)) continue;
    NodeState &s = nodes[n];
    AxisState &ax = s.axes[p.axis];
    ax.status = p;
    ax.seen = now;
    if (p.type == TELEMETRY) updateRecordFromTelemetry(n, p.axis, p);
    if (p.type == ACK && s.pending && p.seq == s.pending && s.pendingAxis == p.axis) {
      s.pending = 0;
      s.ackSeq = p.seq;
      s.ackResult = p.result;
      if (p.result == LINK_OK) {
        AxisRecord &r = records[n][p.axis];
        if (s.pendingType == SET_MODE) {
          r.mode = s.pendingArg;
          r.dirty = true;
          persistRecord(n, p.axis);
        } else if (s.pendingType == SET_VELOCITY) {
          r.setSpeed = s.pendingValue;
          r.dirty = true;
          persistRecord(n, p.axis);
        }
      } else {
        stopAxis(n, p.axis);
      }
    }
  }
}

static String uartIssue(const LinkPacket &p) {
  if ((p.flags & F_VALID) || !isfinite(p.value) || p.value < 11 || p.value > 195) return "null";
  int code = static_cast<int>(p.value), id = code / 10, reason = code % 10;
  static const char *const props[] = {
      "", "current_state", "error", "motor.error", "encoder.error", "controller.error",
      "control_mode", "input_mode", "cpr", "pos_estimate", "vel_estimate", "Iq_measured",
      "Iq_setpoint", "vel_limit", "motor.is_calibrated", "encoder.is_ready", "current_lim",
      "pos_gain", "vel_gain", "vel_integrator_gain"};
  if (id < 1 || id > 19 || reason < 1 || reason > 5) return "null";
  const char *why = reason == 1 ? "timeout_no_rx" : reason == 2 ? "invalid_response" :
                    reason == 3 ? "cancelled" : reason == 4 ? "timeout_partial" : "uart_rx_error";
  return String("\"") + props[id] + ": " + why + "\"";
}

static const char *stateName(int32_t state) {
  return state == 1 ? "IDLE" : state == 8 ? "CLOSED_LOOP_CONTROL" : "OTHER";
}

static String axisJson(int n, int a) {
  NodeState &x = nodes[n];
  const LinkPacket &p = x.axes[a].status;
  const bool on = online(n, a);
  const bool valid = on && (p.flags & F_VALID);
  const bool armed = on && (p.flags & F_ARMED);
  const AxisRecord &r = records[n][a];
  const char *recMode = r.mode == MODE_VELOCITY ? "vel" : r.mode == MODE_POSITION ? "pos" : "idle";
  String s;
  s.reserve(620);
  s += "{\"axis\":" + String(a);
  s += ",\"online\":" + String(on ? "true" : "false");
  s += ",\"valid\":" + String(valid ? "true" : "false");
  s += ",\"leased\":" + String((x.leaseMask & (1u << a)) ? "true" : "false");
  s += ",\"armed\":" + String(armed ? "true" : "false");
  s += ",\"mode\":\"" + String(armed && (p.flags & F_VEL) ? "vel" : armed && (p.flags & F_POS) ? "pos" : "idle") + "\"";
  s += ",\"state\":" + String(p.state) + ",\"stateName\":\"" + stateName(p.state) + "\"";
  s += ",\"axisError\":" + String(p.axisError) + ",\"motorError\":" + String(p.motorError);
  s += ",\"encoderError\":" + String(p.encoderError) + ",\"controllerError\":" + String(p.controllerError);
  s += ",\"controlMode\":" + String(p.controlMode) + ",\"inputMode\":" + String(p.inputMode);
  s += ",\"calibrated\":" + String((p.flags & F_CALIBRATED) ? "true" : "false");
  s += ",\"encoderReady\":" + String((p.flags & F_ENCODER_READY) ? "true" : "false");
  s += ",\"position\":" + String(p.position, 5) + ",\"velocity\":" + String(p.velocity, 5);
  s += ",\"currentLimit\":" + String(p.currentLimit, 3);
  s += ",\"iq\":" + String(p.iq, 4) + ",\"iqSetpoint\":" + String(p.iqSetpoint, 4);
  s += ",\"velocityLimit\":" + String(p.velocityLimit, 4);
  s += ",\"posGain\":" + String(p.posGain, 5) + ",\"velGain\":" + String(p.velGain, 5);
  s += ",\"velIntegratorGain\":" + String(p.velIntegratorGain, 5);
  s += ",\"totalPosition\":" + String(r.have ? r.totalPosition : 0.0f, 5);
  s += ",\"setSpeed\":" + String(r.setSpeed, 5);
  s += ",\"recordedMode\":\"" + String(recMode) + "\"";
  s += ",\"positionEpoch\":" + String(r.epoch);
  s += ",\"seenMs\":" + String(x.axes[a].seen) + ",\"ageMs\":" +
       (x.axes[a].seen ? String(millis() - x.axes[a].seen) : String("null"));
  s += ",\"uartIssue\":" + uartIssue(p) + "}";
  return s;
}

static String nodeJson(int n) {
  NodeState &x = nodes[n];
  String s;
  s.reserve(n == 1 ? 2600 : 1000);
  s += "{\"node\":\"" + String(nodeNames[n]) + "\",\"label\":\"" + String(nodeLabels[n]) + "\"";
  s += ",\"configured\":true,\"online\":" + String(nodeOnline(n) ? "true" : "false");
  s += ",\"ackSeq\":" + String(x.ackSeq) + ",\"result\":" + String(x.ackResult);
  s += ",\"pending\":" + String(x.pending ? "true" : "false");
  s += ",\"pendingAxis\":" + String(x.pending ? static_cast<int>(x.pendingAxis) : -1);
  s += ",\"probes\":" + probeJson(n) + ",\"axes\":[";
  for (int a = 0; a < nodeAxes[n]; ++a) {
    if (a) s += ",";
    s += axisJson(n, a);
  }
  return s + "]}";
}

static void sendStatus() {
  String s;
  s.reserve(11000);
  s = "{\"gateway\":{\"name\":\"DengFOC 三节点网关\",\"ssid\":\"" + String(AP_NAME) +
      "\",\"ip\":\"" + WiFi.softAPIP().toString() + "\",\"channel\":" + String(RADIO_CHANNEL) +
      ",\"uptimeMs\":" + String(millis()) + ",\"freeHeap\":" + String(ESP.getFreeHeap()) +
      ",\"session\":\"" + String(sessionId, HEX) + "\"},\"nodes\":[";
  for (int n = 0; n < NODE_COUNT; ++n) {
    if (n) s += ",";
    s += nodeJson(n);
  }
  s += "]}";
  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json; charset=utf-8", s);
}

static int nodeArg() {
  String s = web.arg("node");
  if (s == "A" || s == "a") return 0;
  if (s == "B" || s == "b") return 1;
  if (s == "C" || s == "c") return 2;
  return -1;
}

static int axisArg(int n) {
  if (!web.hasArg("axis")) return (n == 0 || n == 2) ? 0 : -1;
  String s = web.arg("axis");
  if (s.length() != 1 || s[0] < '0' || s[0] > '3') return -1;
  int a = s[0] - '0';
  return a < nodeAxes[n] ? a : -1;
}

static bool numericArg(const char *name, float &out) {
  if (!web.hasArg(name)) return false;
  String raw = web.arg(name);
  char *end = nullptr;
  out = strtof(raw.c_str(), &end);
  return end && end != raw.c_str() && *end == '\0' && isfinite(out);
}

#include "web_ui.h"

void setup() {
  Serial.begin(115200);
  loadRecords();
  rxQueue = xQueueCreate(48, sizeof(Received));
  if (!rxQueue) { Serial.println("W RX queue failed"); while (true) delay(1000); }
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(AP_NAME, AP_PASS, RADIO_CHANNEL);
  uint32_t start = millis();
  while (!WiFi.AP.started() && millis() - start < 3000) delay(10);
  uint8_t mac[6]{};
  esp_wifi_get_mac(WIFI_IF_AP, mac);
  Serial.printf("W AP MAC %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  sessionId = esp_random();
  if (!sessionId) sessionId = 1;
  webToken = String(esp_random(), HEX) + String(esp_random(), HEX) + String(esp_random(), HEX);
  radioReady = esp_now_init() == ESP_OK && esp_now_register_recv_cb(onReceive) == ESP_OK;
  if (radioReady) {
    for (int n = 0; n < NODE_COUNT; ++n) {
      esp_now_peer_info_t peer{};
      memcpy(peer.peer_addr, nodeMacs[n], 6);
      peer.channel = RADIO_CHANNEL;
      peer.ifidx = WIFI_IF_AP;
      peer.encrypt = false;
      peerReady[n] = esp_now_add_peer(&peer) == ESP_OK;
      Serial.printf("W peer %s %s\n", nodeNames[n], peerReady[n] ? "ready" : "FAILED");
    }
  }
  Serial.printf("W radio %s, A(1)+B(2 single-channel)+C(1), persistent records, IP %s\n",
                radioReady ? "ready" : "FAILED", WiFi.softAPIP().toString().c_str());

  web.on("/", HTTP_GET, []() {
    String page = FPSTR(PAGE);
    page.replace("__TOKEN__", webToken);
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "text/html; charset=utf-8", page);
  });
  web.on("/api/session", HTTP_GET, []() {
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "application/json", String("{\"token\":\"") + webToken + "\"}");
  });
  web.on("/api/status", HTTP_GET, sendStatus);
  web.on("/api/a/status", HTTP_GET, []() {
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "application/json; charset=utf-8", nodeJson(0));
  });
  web.on("/api/b/status", HTTP_GET, []() {
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "application/json; charset=utf-8", nodeJson(1));
  });
  web.on("/api/c/status", HTTP_GET, []() {
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "application/json; charset=utf-8", nodeJson(2));
  });
  web.on("/api/lease", HTTP_POST, []() {
    if (!authorized()) return reply(false, "Forbidden", 403);
    int n = nodeArg(); if (n < 0) return reply(false, "Invalid node", 400);
    int a = axisArg(n); if (a < 0) return reply(false, "Invalid axis", 400);
    NodeState &s = nodes[n];
    if (!(s.leaseMask & (1u << a))) return reply(false, "No lease", 409);
    s.axes[a].leaseAt = millis();
    reply(true, "Renewed");
  });
  web.on("/api/stop", HTTP_POST, []() {
    if (!authorized()) return reply(false, "Forbidden", 403);
    int n = nodeArg(); if (n < 0) return reply(false, "Invalid node", 400);
    bool sent = stopNode(n);
    if (!sent) return reply(false, "Stop send failed", 503);
    reply(true, "Stop requested");
  });
  web.on("/api/action", HTTP_POST, []() {
    if (!authorized()) return reply(false, "Forbidden", 403);
    int n = nodeArg(); if (n < 0) return reply(false, "Invalid node", 400);
    int a = axisArg(n); if (a < 0) return reply(false, "Invalid axis", 400);
    String cmd = web.arg("cmd");
    if (cmd == "zero_total") {
      // W-local record operation: resets only the software cumulative total.
      // It neither writes encoder position nor moves the motor.
      NodeState &x = nodes[n];
      AxisRecord &r = records[n][a];
      bool validNow = online(n, a) && (x.axes[a].status.flags & F_VALID);
      if (validNow) {
        r.epoch = x.axes[a].status.positionEpoch;
        r.lastRaw = x.axes[a].status.position;
      } else {
        r.epoch = 0;
        r.lastRaw = 0;
      }
      r.totalPosition = 0;
      r.have = true;
      r.dirty = true;
      persistRecord(n, a);
      return reply(true, "Total position zeroed");
    }
    if (cmd == "stop") {
      bool sent = stopAxis(n, a);
      if (!sent) return reply(false, "Stop send failed", 503);
      return reply(true, "Stop requested");
    }
    uint8_t type = 0, arg = 0;
    float value = 0;
    if (cmd == "mode" || cmd == "arm_vel" || cmd == "arm_pos") {
      type = SET_MODE;
      String mode = cmd == "arm_vel" ? String("vel") : cmd == "arm_pos" ? String("pos") : web.arg("value");
      if (mode == "vel") arg = MODE_VELOCITY;
      else if (mode == "pos") arg = MODE_POSITION;
      else return reply(false, "Mode must be vel or pos", 400);
    } else if (cmd == "vel") {
      type = SET_VELOCITY;
      if (!numericArg("value", value)) return reply(false, "Invalid velocity value", 400);
    } else if (cmd == "pos") {
      type = SET_POSITION;
      if (!numericArg("value", value)) return reply(false, "Invalid position value", 400);
    } else if (cmd == "step" || cmd == "move_rel") {
      type = MOVE_RELATIVE;
      if (!numericArg("value", value)) return reply(false, "Invalid position delta", 400);
    } else if (cmd == "reboot") {
      type = REBOOT_DRIVER;
    } else if (cmd == "clear") {
      type = CLEAR_FAULT;
    } else if (cmd == "save") {
      type = SAVE_BOARD;
      // B is now two logical axes: B0=board1 local axis1, B1=board2 local axis1.
    } else if (cmd == "pid") {
      if (n != 1) return reply(false, "PID tuning is available on B only", 400);
      type = SET_PID;
      String key = web.arg("key");
      if (key == "pos") arg = PID_POS;
      else if (key == "vel") arg = PID_VELOCITY;
      else if (key == "vel_i") arg = PID_VELOCITY_I;
      else return reply(false, "PID key must be pos, vel, or vel_i", 400);
      if (!numericArg("value", value)) return reply(false, "Invalid PID gain", 400);
    } else {
      return reply(false, "Unknown command", 400);
    }

    NodeState &s = nodes[n];
    if (!radioReady) return reply(false, "Radio not ready", 503);
    if (!online(n, a)) return reply(false, "Node offline", 503);
    if (s.pending) return reply(false, "Previous command pending", 409);
    if (type == SET_MODE && (s.leaseMask & (1u << a))) return reply(false, "Already enabled", 409);
    if ((type == SET_VELOCITY || type == SET_POSITION || type == MOVE_RELATIVE) && !(s.leaseMask & (1u << a))) {
      return reply(false, "Enable mode first", 409);
    }
    if (type == CLEAR_FAULT || type == REBOOT_DRIVER) s.leaseMask &= ~(1u << a);
    if (!sendLink(n, type, static_cast<uint8_t>(a), arg, value)) return reply(false, "Radio send failed", 503);
    if (type == SET_MODE) {
      s.leaseMask |= (1u << a);
      s.axes[a].leaseAt = millis();
    }
    s.pending = nextSeq;
    s.pendingAxis = static_cast<uint8_t>(a);
    s.pendingAt = millis();
    s.pendingType = type;
    s.pendingArg = arg;
    s.pendingValue = value;
    Serial.printf("W cmd node=%s axis=%d type=%u arg=%u value=%.5f seq=%lu\n",
                  nodeNames[n], a, type, arg, value, static_cast<unsigned long>(nextSeq));
    reply(true, "Queued", 200, nextSeq);
  });
  web.begin();
}

void loop() {
  serviceRx();
  web.handleClient();
  uint32_t now = millis();
  for (int n = 0; n < NODE_COUNT; ++n) {
    serviceProbe(n, now);
    NodeState &s = nodes[n];
    if (s.pending && now - s.pendingAt > COMMAND_TIMEOUT_MS) {
      s.ackSeq = s.pending;
      s.ackResult = EXPIRED;
      stopNode(n);
      Serial.printf("W node=%s command timeout seq=%lu\n", nodeNames[n], static_cast<unsigned long>(s.ackSeq));
    }
    for (int a = 0; a < nodeAxes[n]; ++a) {
      if ((s.leaseMask & (1u << a)) && (now - s.axes[a].leaseAt > CLIENT_LEASE_MS || !online(n, a))) {
        stopAxis(n, a);
      }
      AxisRecord &r = records[n][a];
      bool validNow = online(n, a) && (s.axes[a].status.flags & F_VALID);
      if (r.dirty && (!validNow || now - r.lastSaved >= RECORD_SAVE_MS)) persistRecord(n, a);
    }
    if (s.leaseMask && now - s.lastLeaseTx >= LEASE_TX_MS) {
      s.lastLeaseTx = now;
      for (int a = 0; a < nodeAxes[n]; ++a) {
        if (s.leaseMask & (1u << a)) sendLink(n, LEASE, static_cast<uint8_t>(a));
      }
    }
    if (now - s.lastHello >= HELLO_INTERVAL_MS) {
      s.lastHello = now;
      sendLink(n, HELLO, 0);
    }
  }
  static uint32_t lastPrint = 0;
  if (now - lastPrint >= 5000) {
    lastPrint = now;
    int valid[NODE_COUNT]{};
    for (int n = 0; n < NODE_COUNT; ++n) {
      for (int a = 0; a < nodeAxes[n]; ++a) {
        if (online(n, a) && (nodes[n].axes[a].status.flags & F_VALID)) ++valid[n];
      }
    }
    Serial.printf("W uptime=%lu A_online=%d A_valid=%d B_online=%d B_valid=%d C_online=%d C_valid=%d pendingA=%lu pendingB=%lu pendingC=%lu heap=%lu\n",
                  static_cast<unsigned long>(now), nodeOnline(0), valid[0], nodeOnline(1), valid[1],
                  nodeOnline(2), valid[2], static_cast<unsigned long>(nodes[0].pending),
                  static_cast<unsigned long>(nodes[1].pending), static_cast<unsigned long>(nodes[2].pending),
                  static_cast<unsigned long>(ESP.getFreeHeap()));
  }
  delay(2);
}
