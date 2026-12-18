#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// This ESP32-S3 talks directly to axis0 on the DengFOC single-axis board.
static constexpr uint32_t UART_BAUD = 115200;
static constexpr int MOTOR_RX = 18;
static constexpr int MOTOR_TX = 17;
static constexpr int MOTOR_AXIS = 0;
static constexpr float MOTOR_CURRENT_LIMIT_A = 10.0f;
static constexpr char AP_SSID[] = "DengFOC-M3508-Single";
#include "wifi_config.h"
static_assert(sizeof(AP_PASSWORD) >= 9 && sizeof(AP_PASSWORD) <= 64,
              "Set an 8-63 byte AP password in include/wifi_config.h");
static constexpr float MAX_POSITION_TURNS = 1000.0f;
static constexpr uint32_t UART_TIMEOUT_MS = 180;

HardwareSerial MotorUart(1);
WebServer server(80);
static String lastError;
static bool apStarted = false;
static bool currentLimitPending = true;

static String axisPath() { return "axis" + String(MOTOR_AXIS); }

static bool readLine(String& response, uint32_t timeoutMs = UART_TIMEOUT_MS) {
  response = "";
  const uint32_t started = millis();
  while (static_cast<uint32_t>(millis() - started) < timeoutMs) {
    while (MotorUart.available()) {
      const char c = static_cast<char>(MotorUart.read());
      if (c == '\n' || c == '!') {
        response.trim();
        return !response.isEmpty();
      }
      if (c != '\r') response += c;
    }
    delay(1);
  }
  response.trim();
  return !response.isEmpty();
}

static bool query(const String& command, String& response, uint32_t timeoutMs = UART_TIMEOUT_MS) {
  while (MotorUart.available()) MotorUart.read();
  Serial.printf("UART TX: %s\r\n", command.c_str());
  MotorUart.println(command);
  if (!readLine(response, timeoutMs)) {
    lastError = "UART timeout: " + command;
    Serial.printf("UART RX: <timeout after %lu ms>\r\n", static_cast<unsigned long>(timeoutMs));
    return false;
  }
  Serial.printf("UART RX: %s\r\n", response.c_str());
  if (response == "unknown command") {
    lastError = "Unknown DengFOC command: " + command;
    return false;
  }
  lastError = "";
  return true;
}

static bool readLong(const String& property, long& value) {
  String response;
  if (!query("r " + property, response)) return false;
  if (response.endsWith("d") || response.endsWith("D")) response.remove(response.length() - 1);
  char* end = nullptr;
  const long parsed = strtol(response.c_str(), &end, 0);
  if (end == response.c_str() || *end != '\0') {
    lastError = "Invalid integer for " + property + ": " + response;
    return false;
  }
  value = parsed;
  return true;
}

static bool readFloat(const String& property, float& value) {
  String response;
  if (!query("r " + property, response)) return false;
  char* end = nullptr;
  const float parsed = strtof(response.c_str(), &end);
  if (end == response.c_str() || *end != '\0' || !isfinite(parsed)) {
    lastError = "Invalid number for " + property + ": " + response;
    return false;
  }
  value = parsed;
  return true;
}

static bool writeProperty(const String& property, const String& value);

static bool ensureCurrentLimit() {
  const String p = axisPath();
  long state = -1;
  float currentLimit = NAN;
  if (!readFloat(p + ".motor.config.current_lim", currentLimit)
      || !readLong(p + ".current_state", state)) {
    Serial.printf("CURRENT_LIMIT not applied: %s\r\n", lastError.c_str());
    return false;
  }
  if (state != 1) {
    Serial.printf("CURRENT_LIMIT not applied: axis state is %ld (must be IDLE)\r\n", state);
    return false;
  }
  if (fabsf(currentLimit - MOTOR_CURRENT_LIMIT_A) < 0.001f) return true;

  if (!writeProperty(p + ".motor.config.current_lim", String(MOTOR_CURRENT_LIMIT_A, 1))) {
    Serial.println("CURRENT_LIMIT write failed");
    return false;
  }
  float readback = NAN;
  if (!readFloat(p + ".motor.config.current_lim", readback)
      || fabsf(readback - MOTOR_CURRENT_LIMIT_A) >= 0.001f) {
    Serial.printf("CURRENT_LIMIT readback failed: expected %.1f A, got %.3f A (%s)\r\n",
        MOTOR_CURRENT_LIMIT_A, readback, lastError.c_str());
    return false;
  }

  Serial.printf("CURRENT_LIMIT set in RAM: %.1f A; use the web save button while IDLE to persist it\r\n",
      readback);
  return true;
}

static bool writeProperty(const String& property, const String& value) {
  MotorUart.println("w " + property + " " + value);
  delay(12);
  return true;
}

static bool sendCommand(const String& command) {
  MotorUart.println(command);
  delay(12);
  return true;
}

static bool readStatus(String& json) {
  const String p = axisPath();
  long state = -1, axisError = -1, motorError = -1, encoderError = -1, controllerError = -1;
  long controlMode = -1, inputMode = -1, cpr = -1;
  float position = NAN, velocity = NAN, iq = NAN, iqSetpoint = NAN, velocityLimit = NAN;
  bool calibrated = false, encoderReady = false;
  if (!readLong(p + ".current_state", state)
      || !readLong(p + ".error", axisError)
      || !readLong(p + ".motor.error", motorError)
      || !readLong(p + ".encoder.error", encoderError)
      || !readLong(p + ".controller.error", controllerError)
      || !readLong(p + ".controller.config.control_mode", controlMode)
      || !readLong(p + ".controller.config.input_mode", inputMode)
      || !readLong(p + ".encoder.config.cpr", cpr)
      || !readFloat(p + ".encoder.pos_estimate", position)
      || !readFloat(p + ".encoder.vel_estimate", velocity)
      || !readFloat(p + ".motor.current_control.Iq_measured", iq)
      || !readFloat(p + ".motor.current_control.Iq_setpoint", iqSetpoint)
      || !readFloat(p + ".controller.config.vel_limit", velocityLimit)) return false;
  String ready;
  if (!query("r " + p + ".motor.is_calibrated", ready)) return false;
  calibrated = ready == "1" || ready.equalsIgnoreCase("true");
  if (!query("r " + p + ".encoder.is_ready", ready)) return false;
  encoderReady = ready == "1" || ready.equalsIgnoreCase("true");
  json = String("{\"online\":true,\"state\":") + state
      + ",\"axisError\":" + axisError + ",\"motorError\":" + motorError
      + ",\"encoderError\":" + encoderError + ",\"controllerError\":" + controllerError
      + ",\"controlMode\":" + controlMode + ",\"inputMode\":" + inputMode
      + ",\"calibrated\":" + (calibrated ? "true" : "false")
      + ",\"encoderReady\":" + (encoderReady ? "true" : "false")
      + ",\"position\":" + String(position, 5) + ",\"velocity\":" + String(velocity, 5)
      + ",\"iq\":" + String(iq, 4) + ",\"iqSetpoint\":" + String(iqSetpoint, 4)
      + ",\"velocityLimit\":" + String(velocityLimit, 3) + ",\"cpr\":" + cpr + "}";
  return true;
}

static bool readyForMotion(String& reason, long& state) {
  const String p = axisPath();
  if (!readLong(p + ".current_state", state)) { reason = lastError; return false; }
  long axisError = -1, motorError = -1, encoderError = -1, controllerError = -1;
  bool calibrated = false, encoderReady = false;
  String response;
  if (!readLong(p + ".error", axisError) || !readLong(p + ".motor.error", motorError)
      || !readLong(p + ".encoder.error", encoderError)
      || !readLong(p + ".controller.error", controllerError)) { reason = lastError; return false; }
  if (axisError || motorError || encoderError || controllerError) {
    reason = "Axis=" + String(axisError) + " Motor=" + String(motorError)
        + " Encoder=" + String(encoderError) + " Controller=" + String(controllerError);
    return false;
  }
  if (!query("r " + p + ".motor.is_calibrated", response)) { reason = lastError; return false; }
  calibrated = response == "1" || response.equalsIgnoreCase("true");
  if (!query("r " + p + ".encoder.is_ready", response)) { reason = lastError; return false; }
  encoderReady = response == "1" || response.equalsIgnoreCase("true");
  if (!calibrated || !encoderReady) { reason = "Motor calibration or encoder is not ready"; return false; }
  if (state != 1 && state != 8) { reason = "Axis must be IDLE or CLOSED_LOOP_CONTROL"; return false; }
  return true;
}

static bool enterMode(int controlMode, int inputMode, String& result) {
  const String p = axisPath();
  long state = -1;
  if (!readyForMotion(result, state)) return false;
  if (state == 8) {
    writeProperty(p + ".requested_state", "1");
    bool idle = false;
    for (int i = 0; i < 20; ++i) {
      delay(50);
      if (readLong(p + ".current_state", state) && state == 1) { idle = true; break; }
    }
    if (!idle) { result = "Could not return axis to IDLE before mode change"; return false; }
  }
  // The drive may have rebooted independently and restored its flash limit.
  currentLimitPending = false;
  if (!ensureCurrentLimit()) {
    result = "未能确认 FOC 电流上限为 10 A，未请求闭环，请重试";
    return false;
  }
  writeProperty(p + ".controller.config.control_mode", String(controlMode));
  writeProperty(p + ".controller.config.input_mode", String(inputMode));
  long actualControl = -1, actualInput = -1;
  if (!readLong(p + ".controller.config.control_mode", actualControl)
      || !readLong(p + ".controller.config.input_mode", actualInput)
      || actualControl != controlMode || actualInput != inputMode) {
    result = "Mode readback did not match; closed loop was not requested";
    return false;
  }
  if (controlMode == 2) sendCommand("v " + String(MOTOR_AXIS) + " 0 0");
  else {
    float currentPosition = NAN;
    if (!readFloat(p + ".encoder.pos_estimate", currentPosition)) { result = lastError; return false; }
    sendCommand("t " + String(MOTOR_AXIS) + " " + String(currentPosition, 6));
  }
  writeProperty(p + ".requested_state", "8");
  for (int i = 0; i < 20; ++i) {
    delay(60);
    if (readLong(p + ".current_state", state) && state == 8) {
      result = controlMode == 2 ? "Velocity mode is active at zero turns/s" : "Position mode is holding current position";
      return true;
    }
  }
  result = "Axis did not confirm closed loop; inspect driver errors";
  return false;
}

static bool stopMotor(String& result) {
  long state = -1;
  if (!readLong(axisPath() + ".current_state", state)) { result = lastError; return false; }
  sendCommand("v " + String(MOTOR_AXIS) + " 0 0");
  delay(10);
  writeProperty(axisPath() + ".requested_state", "1");
  result = "Zero velocity sent; requesting IDLE";
  return true;
}

static bool clearErrors(String& result) {
  long state = -1;
  if (!readLong(axisPath() + ".current_state", state)) { result = lastError; return false; }
  if (state != 1) {
    writeProperty(axisPath() + ".requested_state", "1");
    for (int i = 0; i < 20; ++i) {
      delay(50);
      if (readLong(axisPath() + ".current_state", state) && state == 1) break;
    }
  }
  if (state != 1) { result = "Axis did not enter IDLE; errors were not cleared"; return false; }
  String response;
  if (!query("sc " + String(MOTOR_AXIS), response, 1500)) { result = lastError; return false; }
  if (response != "errors cleared") { result = "Clear response: " + response; return false; }
  long axisError = -1, motorError = -1, encoderError = -1, controllerError = -1;
  if (!readLong(axisPath() + ".error", axisError) || !readLong(axisPath() + ".motor.error", motorError)
      || !readLong(axisPath() + ".encoder.error", encoderError)
      || !readLong(axisPath() + ".controller.error", controllerError)) { result = lastError; return false; }
  result = axisError == 0 && motorError == 0 && encoderError == 0 && controllerError == 0
      ? "Errors cleared and verified" : "Errors remain: axis=" + String(axisError)
          + " motor=" + String(motorError) + " encoder=" + String(encoderError)
          + " controller=" + String(controllerError);
  return axisError == 0 && motorError == 0 && encoderError == 0 && controllerError == 0;
}

static void sendResult(bool ok, const String& message) {
  String body = String("{\"ok\":") + (ok ? "true" : "false")
      + ",\"message\":\"" + message + "\"}";
  server.send(ok ? 200 : 400, "application/json; charset=utf-8", body);
}

static bool getTarget(float& value) {
  if (!server.hasArg("value")) return false;
  const String raw = server.arg("value");
  char* end = nullptr;
  value = strtof(raw.c_str(), &end);
  return end && end != raw.c_str() && *end == '\0' && isfinite(value);
}

static void handleStatus() {
  String json;
  if (!readStatus(json)) {
    server.send(503, "application/json; charset=utf-8",
        String("{\"online\":false,\"error\":\"") + lastError + "\"}");
    return;
  }
  server.send(200, "application/json; charset=utf-8", json);
}

static const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>M3508 单电机控制</title>
<style>body{font:16px system-ui,"Microsoft YaHei",sans-serif;background:#17191c;color:#eee;margin:0 auto;padding:16px;max-width:760px}section{background:#24272b;border:1px solid #41454b;border-radius:10px;padding:14px;margin:10px 0}h1{font-size:22px}button,input{font:inherit;color:#fff;background:#30343a;border:1px solid #555;border-radius:7px;padding:10px}button{cursor:pointer;margin:4px}.danger{border-color:#a64f4f}.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}.row input{flex:1;min-width:120px}.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}.item{background:#1b1d20;padding:9px;border-radius:6px}.item small{display:block;color:#aeb4bb}.ok{color:#91d28a}.bad{color:#ff8a82}</style></head><body>
<h1>DengFOC M3508 控制</h1><section><div id="connection">正在连接…</div><div class="grid" id="status"></div></section>
<section><h3>控制模式</h3><button onclick="post('/api/mode?mode=vel')">进入速度模式（零目标）</button><button onclick="post('/api/mode?mode=pos')">进入位置模式（保持当前位置）</button><div class="row"><input id="velocity" type="number" step="0.1" value="0.5" placeholder="速度 turns/s"><button onclick="post('/api/velocity?value='+encodeURIComponent(v('velocity'))) ">发送速度</button></div><div class="row"><input id="position" type="number" step="0.1" value="0" placeholder="位置 turns"><button onclick="post('/api/position?value='+encodeURIComponent(v('position'))) ">发送位置</button></div></section>
<section><h3>维护</h3><button class="danger" onclick="post('/api/stop')">停止并返回 IDLE</button><button onclick="post('/api/clear')">清除错误</button><button onclick="post('/api/save')">保存配置（要求 IDLE）</button><div id="message"></div></section>
<script>const labels={state:'状态码',axisError:'轴错误',motorError:'电机错误',encoderError:'编码器错误',controllerError:'控制器错误',controlMode:'控制模式',inputMode:'输入模式',calibrated:'已校准',encoderReady:'编码器就绪',position:'位置 turns',velocity:'速度 turns/s',iq:'Iq 实测 A',iqSetpoint:'Iq 设定 A',velocityLimit:'速度限制 turns/s',cpr:'编码器 CPR'};function v(id){return document.getElementById(id).value}async function post(url){try{const r=await fetch(url,{method:'POST'});const d=await r.json();document.getElementById('message').textContent=d.message||d.error||r.statusText;document.getElementById('message').className=d.ok?'ok':'bad';await refresh()}catch(e){document.getElementById('message').textContent='请求失败：'+e}}async function refresh(){try{const r=await fetch('/api/status',{cache:'no-store'});const d=await r.json();document.getElementById('connection').textContent=d.online?'已连接':'未连接：'+(d.error||'无状态');document.getElementById('connection').className=d.online?'ok':'bad';document.getElementById('status').innerHTML=Object.keys(labels).map(k=>`<div class="item"><small>${labels[k]}</small>${d[k]??'--'}</div>`).join('')}catch(e){document.getElementById('connection').textContent='读取状态失败'}}setInterval(refresh,1000);refresh();</script></body></html>)HTML";

void setup() {
  Serial.begin(115200);
  MotorUart.begin(UART_BAUD, SERIAL_8N1, MOTOR_RX, MOTOR_TX);
  delay(250);
  String probeResponse;
  const bool probeOk = query("r " + axisPath() + ".current_state", probeResponse);
  Serial.printf("UART_PROBE result=%s axis=%d RX=GPIO%d TX=GPIO%d baud=%lu response=%s\r\n",
      probeOk ? "REPLY" : "NO_REPLY", MOTOR_AXIS, MOTOR_RX, MOTOR_TX,
      static_cast<unsigned long>(UART_BAUD), probeResponse.c_str());
  if (probeOk) currentLimitPending = !ensureCurrentLimit();
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  apStarted = WiFi.softAP(AP_SSID, AP_PASSWORD, 6, false, 4);
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/mode", HTTP_POST, []() {
    const String mode = server.arg("mode");
    String result;
    const bool ok = mode == "vel" ? enterMode(2, 1, result)
        : mode == "pos" ? enterMode(3, 5, result) : false;
    if (mode != "vel" && mode != "pos") result = "mode must be vel or pos";
    sendResult(ok, result);
  });
  server.on("/api/velocity", HTTP_POST, []() {
    float target = 0, limit = NAN;
    long state = -1, mode = -1;
    String result;
    if (!getTarget(target)) return sendResult(false, "Invalid velocity value");
    if (!readFloat(axisPath() + ".controller.config.vel_limit", limit)
        || fabsf(target) > limit) return sendResult(false, "Velocity exceeds the configured vel_limit");
    if (!readLong(axisPath() + ".current_state", state)
        || !readLong(axisPath() + ".controller.config.control_mode", mode)
        || state != 8 || mode != 2) return sendResult(false, "Enter velocity mode and confirm closed loop first");
    sendCommand("v " + String(MOTOR_AXIS) + " " + String(target, 6) + " 0");
    sendResult(true, "Velocity target sent: " + String(target, 4) + " turns/s");
  });
  server.on("/api/position", HTTP_POST, []() {
    float target = 0;
    long state = -1, mode = -1;
    if (!getTarget(target) || fabsf(target) > MAX_POSITION_TURNS) return sendResult(false, "Invalid position (range +/-1000 turns)");
    if (!readLong(axisPath() + ".current_state", state)
        || !readLong(axisPath() + ".controller.config.control_mode", mode)
        || state != 8 || mode != 3) return sendResult(false, "Enter position mode and confirm closed loop first");
    sendCommand("t " + String(MOTOR_AXIS) + " " + String(target, 6));
    sendResult(true, "Position target sent: " + String(target, 4) + " turns");
  });
  server.on("/api/stop", HTTP_POST, []() { String result; sendResult(stopMotor(result), result); });
  server.on("/api/clear", HTTP_POST, []() { String result; sendResult(clearErrors(result), result); });
  server.on("/api/save", HTTP_POST, []() {
    long state = -1;
    if (!readLong(axisPath() + ".current_state", state) || state != 1) return sendResult(false, "Axis must be IDLE before saving");
    sendCommand("ss"); delay(2500);
    if (!readLong(axisPath() + ".current_state", state) || state != 1) return sendResult(false, "Save sent, but IDLE readback failed");
    sendResult(true, "Board save verified; axis1 responsive and IDLE");
  });
  server.begin();
  Serial.printf("M3508 single-board controller: axis%d UART1 RX=GPIO%d TX=GPIO%d; AP=%s IP=%s started=%d\r\n",
      MOTOR_AXIS, MOTOR_RX, MOTOR_TX, AP_SSID, WiFi.softAPIP().toString().c_str(), apStarted ? 1 : 0);
  Serial.printf("Boot current limit target: %.1f A; boot may update this ODrive RAM setting; no motion commands are sent.\r\n",
      MOTOR_CURRENT_LIMIT_A);
}

void loop() {
  server.handleClient();
  static uint32_t lastAttempt = 0;
  static unsigned retries = 0;
  if (currentLimitPending && retries < 10 && millis() - lastAttempt >= 1000) {
    lastAttempt = millis();
    ++retries;
    currentLimitPending = !ensureCurrentLimit();
  }
  static String serialCommand;
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      serialCommand.trim();
      serialCommand.toUpperCase();
      if (serialCommand == "UART?" || serialCommand == "PROBE") {
        String response;
        const bool ok = query("r " + axisPath() + ".current_state", response);
        Serial.printf("UART_PROBE result=%s axis=%d RX=GPIO%d TX=GPIO%d baud=%lu response=%s\r\n",
            ok ? "REPLY" : "NO_REPLY", MOTOR_AXIS, MOTOR_RX, MOTOR_TX,
            static_cast<unsigned long>(UART_BAUD), response.c_str());
        if (ok) {
          const String motor = "r " + axisPath() + ".motor.";
          query(motor + "config.current_lim", response);
          query(motor + "effective_current_lim", response);
          query(motor + "current_control.max_allowed_current", response);
          query(motor + "config.torque_lim", response);
          query(motor + "config.torque_constant", response);
        }
      } else if (serialCommand.length()) {
        Serial.println("USB commands: UART? or PROBE (read-only axis0 state query)");
      }
      serialCommand = "";
    } else if (c != '\r' && serialCommand.length() < 32) {
      serialCommand += c;
    }
  }
  delay(2);
}
