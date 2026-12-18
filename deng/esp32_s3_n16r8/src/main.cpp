#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// Four M2006 motors on two DengFOC dual-axis boards.
static constexpr uint32_t UART_BAUD = 115200;
static constexpr int BOARD_A_RX = 16, BOARD_A_TX = 15;
static constexpr int BOARD_B_RX = 17, BOARD_B_TX = 18;
static constexpr char AP_SSID[] = "DengFOC-4xM2006";
#include "wifi_config.h"
static_assert(sizeof(AP_PASSWORD) >= 9 && sizeof(AP_PASSWORD) <= 64,
              "Set an 8-63 byte AP password in include/wifi_config.h");
static constexpr uint32_t UART_TIMEOUT_MS = 150;
static constexpr float MAX_POSITION_TURNS = 1000.0f;

HardwareSerial BoardA(1), BoardB(2);
WebServer server(80);
static String lastUartError;

static HardwareSerial& boardFor(int motorId) { return motorId < 2 ? BoardA : BoardB; }
static int axisFor(int motorId) { return motorId % 2; }
static String axisPath(int motorId) { return "axis" + String(axisFor(motorId)); }

static bool query(HardwareSerial& port, const String& command, String& response,
                  uint32_t timeoutMs = UART_TIMEOUT_MS) {
  while (port.available()) port.read();
  port.println(command);
  response = "";
  const uint32_t started = millis();
  while (static_cast<uint32_t>(millis() - started) < timeoutMs) {
    while (port.available()) {
      const char c = static_cast<char>(port.read());
      if (c == '\n' || c == '!') { response.trim(); return !response.isEmpty(); }
      if (c != '\r') response += c;
    }
    delay(1);
  }
  response.trim();
  if (response.isEmpty()) lastUartError = "UART timeout: " + command;
  else lastUartError = "";
  return !response.isEmpty() && response != "unknown command";
}

static bool readLong(HardwareSerial& port, const String& property, long& value) {
  String response;
  if (!query(port, "r " + property, response)) return false;
  if (response.endsWith("d") || response.endsWith("D")) response.remove(response.length() - 1);
  char* end = nullptr;
  const long parsed = strtol(response.c_str(), &end, 0);
  if (end == response.c_str() || *end != '\0') { lastUartError = "Invalid integer: " + response; return false; }
  value = parsed;
  return true;
}

static bool readFloat(HardwareSerial& port, const String& property, float& value) {
  String response;
  if (!query(port, "r " + property, response)) return false;
  char* end = nullptr;
  const float parsed = strtof(response.c_str(), &end);
  if (end == response.c_str() || *end != '\0' || !isfinite(parsed)) { lastUartError = "Invalid number: " + response; return false; }
  value = parsed;
  return true;
}

static bool readBool(HardwareSerial& port, const String& property, bool& value) {
  String response;
  if (!query(port, "r " + property, response)) return false;
  value = response == "1" || response.equalsIgnoreCase("true");
  return response == "1" || response == "0" || response.equalsIgnoreCase("true") || response.equalsIgnoreCase("false");
}

static void writeProperty(HardwareSerial& port, const String& property, const String& value) {
  port.println("w " + property + " " + value);
  delay(12);
}

static bool motorStatus(int motorId, String& json) {
  HardwareSerial& port = boardFor(motorId);
  const String p = axisPath(motorId);
  long state = -1, axisError = -1, motorError = -1, encoderError = -1;
  long controllerError = -1, controlMode = -1, inputMode = -1;
  float position = NAN, velocity = NAN, iq = NAN, iqSetpoint = NAN, velocityLimit = NAN;
  float positionGain = NAN, velocityGain = NAN, velocityIntegratorGain = NAN;
  bool calibrated = false, encoderReady = false;
  if (!readLong(port, p + ".current_state", state)
      || !readLong(port, p + ".error", axisError)
      || !readLong(port, p + ".motor.error", motorError)
      || !readLong(port, p + ".encoder.error", encoderError)
      || !readLong(port, p + ".controller.error", controllerError)
      || !readLong(port, p + ".controller.config.control_mode", controlMode)
      || !readLong(port, p + ".controller.config.input_mode", inputMode)
      || !readFloat(port, p + ".encoder.pos_estimate", position)
      || !readFloat(port, p + ".encoder.vel_estimate", velocity)
      || !readFloat(port, p + ".motor.current_control.Iq_measured", iq)
      || !readFloat(port, p + ".motor.current_control.Iq_setpoint", iqSetpoint)
      || !readFloat(port, p + ".controller.config.vel_limit", velocityLimit)
      || !readFloat(port, p + ".controller.config.pos_gain", positionGain)
      || !readFloat(port, p + ".controller.config.vel_gain", velocityGain)
      || !readFloat(port, p + ".controller.config.vel_integrator_gain", velocityIntegratorGain)
      || !readBool(port, p + ".motor.is_calibrated", calibrated)
      || !readBool(port, p + ".encoder.is_ready", encoderReady)) return false;
  const char* stateName = state == 1 ? "IDLE" : state == 8 ? "CLOSED_LOOP_CONTROL" : "OTHER";
  json = String("{\"id\":") + motorId + ",\"name\":\"M2006-" + String(motorId + 1)
      + "\",\"online\":true,\"axis\":" + axisFor(motorId) + ",\"state\":" + state
      + ",\"stateName\":\"" + stateName + "\",\"axisError\":" + axisError
      + ",\"motorError\":" + motorError + ",\"encoderError\":" + encoderError
      + ",\"controllerError\":" + controllerError + ",\"controlMode\":" + controlMode
      + ",\"inputMode\":" + inputMode + ",\"calibrated\":" + (calibrated ? "true" : "false")
      + ",\"encoderReady\":" + (encoderReady ? "true" : "false")
      + ",\"position\":" + String(position, 5) + ",\"velocity\":" + String(velocity, 5)
      + ",\"iq\":" + String(iq, 4) + ",\"iqSetpoint\":" + String(iqSetpoint, 4)
      + ",\"velocityLimit\":" + String(velocityLimit, 3)
      + ",\"posGain\":" + String(positionGain, 5) + ",\"velGain\":" + String(velocityGain, 5)
      + ",\"velIntegratorGain\":" + String(velocityIntegratorGain, 5) + "}";
  return true;
}

static bool checkReady(int motorId, String& reason, long& state) {
  HardwareSerial& port = boardFor(motorId);
  const String p = axisPath(motorId);
  long ae = -1, me = -1, ee = -1, ce = -1;
  bool calibrated = false, encoderReady = false;
  if (!readLong(port, p + ".current_state", state)
      || !readLong(port, p + ".error", ae) || !readLong(port, p + ".motor.error", me)
      || !readLong(port, p + ".encoder.error", ee) || !readLong(port, p + ".controller.error", ce)) {
    reason = lastUartError; return false;
  }
  if (ae || me || ee || ce) { reason = "Errors: axis=" + String(ae) + " motor=" + me + " encoder=" + ee + " controller=" + ce; return false; }
  if (!readBool(port, p + ".motor.is_calibrated", calibrated)
      || !readBool(port, p + ".encoder.is_ready", encoderReady)) { reason = lastUartError; return false; }
  if (!calibrated || !encoderReady) { reason = "Motor calibration or encoder readiness check failed"; return false; }
  if (state != 1 && state != 8) { reason = "Axis must be IDLE or CLOSED_LOOP_CONTROL"; return false; }
  return true;
}

static bool enterMode(int motorId, int mode, int inputMode, String& result) {
  HardwareSerial& port = boardFor(motorId);
  const String p = axisPath(motorId);
  long state = -1;
  if (!checkReady(motorId, result, state)) return false;
  if (state == 8) {
    writeProperty(port, p + ".requested_state", "1");
    bool idle = false;
    for (int i = 0; i < 20; ++i) { delay(50); if (readLong(port, p + ".current_state", state) && state == 1) { idle = true; break; } }
    if (!idle) { result = "Could not return axis to IDLE before mode change"; return false; }
  }
  writeProperty(port, p + ".controller.config.control_mode", String(mode));
  writeProperty(port, p + ".controller.config.input_mode", String(inputMode));
  long actualMode = -1, actualInput = -1;
  if (!readLong(port, p + ".controller.config.control_mode", actualMode)
      || !readLong(port, p + ".controller.config.input_mode", actualInput)
      || actualMode != mode || actualInput != inputMode) { result = "Mode readback mismatch"; return false; }
  if (mode == 2) port.println("v " + String(axisFor(motorId)) + " 0 0");
  else {
    float position = NAN;
    if (!readFloat(port, p + ".encoder.pos_estimate", position)) { result = lastUartError; return false; }
    port.println("t " + String(axisFor(motorId)) + " " + String(position, 6));
  }
  writeProperty(port, p + ".requested_state", "8");
  for (int i = 0; i < 20; ++i) { delay(60); if (readLong(port, p + ".current_state", state) && state == 8) { result = "Closed loop active"; return true; } }
  result = "Axis did not confirm closed loop; inspect driver errors";
  return false;
}

static bool stopMotor(int motorId, String& result) {
  HardwareSerial& port = boardFor(motorId);
  long state = -1;
  if (!readLong(port, axisPath(motorId) + ".current_state", state)) { result = lastUartError; return false; }
  port.println("v " + String(axisFor(motorId)) + " 0 0");
  delay(10);
  writeProperty(port, axisPath(motorId) + ".requested_state", "1");
  result = "Zero velocity sent; requesting IDLE";
  return true;
}

static bool clearErrors(int motorId, String& result) {
  HardwareSerial& port = boardFor(motorId);
  const String p = axisPath(motorId);
  long state = -1;
  if (!readLong(port, p + ".current_state", state)) { result = lastUartError; return false; }
  if (state != 1) {
    writeProperty(port, p + ".requested_state", "1");
    for (int i = 0; i < 20; ++i) { delay(50); if (readLong(port, p + ".current_state", state) && state == 1) break; }
  }
  if (state != 1) { result = "Axis did not enter IDLE; errors were not cleared"; return false; }
  String response;
  if (!query(port, "sc " + String(axisFor(motorId)), response, 1500) || response != "errors cleared") { result = lastUartError.length() ? lastUartError : "Clear response: " + response; return false; }
  long ae = -1, me = -1, ee = -1, ce = -1;
  if (!readLong(port, p + ".error", ae) || !readLong(port, p + ".motor.error", me)
      || !readLong(port, p + ".encoder.error", ee) || !readLong(port, p + ".controller.error", ce)) { result = lastUartError; return false; }
  result = ae == 0 && me == 0 && ee == 0 && ce == 0 ? "Errors cleared and verified" : "Errors remain after clear";
  return ae == 0 && me == 0 && ee == 0 && ce == 0;
}

static bool saveBoard(int boardIndex, String& result) {
  if (boardIndex < 0 || boardIndex > 1) { result = "Board must be 0 or 1"; return false; }
  HardwareSerial& port = boardIndex == 0 ? BoardA : BoardB;
  for (int axis = 0; axis < 2; ++axis) {
    long state = -1;
    if (!readLong(port, "axis" + String(axis) + ".current_state", state)) { result = lastUartError; return false; }
    if (state != 1) { result = "Both axes must be IDLE before saving"; return false; }
  }
  port.println("ss"); delay(2500);
  for (int axis = 0; axis < 2; ++axis) {
    long state = -1;
    if (!readLong(port, "axis" + String(axis) + ".current_state", state) || state != 1) { result = "Save sent, but IDLE readback failed"; return false; }
  }
  result = String("Board ") + (boardIndex == 0 ? "A" : "B") + " saved; both axes verified IDLE";
  return true;
}

static bool setPidGain(int motorId, const String& key, float value, String& result) {
  if (motorId < 0 || motorId >= 4 || !isfinite(value)) { result = "Invalid motor or value"; return false; }
  String suffix;
  float maximum = 0;
  if (key == "pos") { suffix = "pos_gain"; maximum = 100.0f; }
  else if (key == "vel") { suffix = "vel_gain"; maximum = 50.0f; }
  else if (key == "vel_i") { suffix = "vel_integrator_gain"; maximum = 100.0f; }
  else { result = "PID key must be pos, vel or vel_i"; return false; }
  if (value < 0.0f || value > maximum) { result = "PID gain outside safe range 0 to " + String(maximum, 1); return false; }
  HardwareSerial& port = boardFor(motorId);
  const String property = axisPath(motorId) + ".controller.config." + suffix;
  long state = -1;
  if (!readLong(port, axisPath(motorId) + ".current_state", state)
      || (state != 1 && !(state == 8 && key != "pos"))) {
    result = "Write rejected: position gain needs IDLE; velocity gains can be set in closed loop";
    return false;
  }
  writeProperty(port, property, String(value, 6));
  float verified = NAN;
  if (!readFloat(port, property, verified) || fabsf(verified - value) > fmaxf(0.0005f, fabsf(value) * 0.002f)) {
    result = "PID gain readback did not match";
    return false;
  }
  result = "M2006-" + String(motorId + 1) + " " + suffix + " verified: " + String(verified, 5);
  return true;
}

static bool parseTarget(float& value) {
  if (!server.hasArg("value")) return false;
  const String raw = server.arg("value");
  char* end = nullptr;
  value = strtof(raw.c_str(), &end);
  return end && end != raw.c_str() && *end == '\0' && isfinite(value);
}

static int requestMotorId() {
  if (!server.hasArg("id")) return -1;
  const int id = server.arg("id").toInt();
  return id >= 0 && id < 4 ? id : -1;
}

static void sendResult(bool ok, const String& message) {
  String safe = message; safe.replace("\\", "\\\\"); safe.replace("\"", "\\\""); safe.replace("\n", " ");
  server.send(ok ? 200 : 400, "application/json; charset=utf-8",
      String("{\"ok\":") + (ok ? "true" : "false") + ",\"message\":\"" + safe + "\"}");
}

static void handleStatus() {
  String motors = "[";
  for (int id = 0; id < 4; ++id) {
    String item;
    if (id) motors += ',';
    if (motorStatus(id, item)) motors += item;
    else motors += String("{\"id\":") + id + ",\"name\":\"M2006-" + String(id + 1)
        + "\",\"online\":false,\"error\":\"" + lastUartError + "\"}";
  }
  motors += ']';
  server.send(200, "application/json; charset=utf-8", String("{\"motors\":") + motors + "}");
}

static const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>DengFOC 四电机控制</title>
<style>body{font:15px system-ui,"Microsoft YaHei",sans-serif;background:#17191c;color:#eee;margin:0 auto;padding:15px;max-width:1100px}header,.card,.bar{background:#24272b;border:1px solid #41454b;border-radius:10px;padding:13px;margin:10px 0}h1{font-size:22px;margin:0}h2{font-size:17px;margin:0 0 8px}.muted,small{color:#abb1b8}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(290px,1fr));gap:10px}.metrics{display:grid;grid-template-columns:1fr 1fr;gap:6px}.item{background:#1b1d20;padding:7px;border-radius:6px;overflow-wrap:anywhere}.item small{display:block}.controls,.row{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}input,button{font:inherit;padding:8px;border-radius:6px;border:1px solid #555;background:#30343a;color:#fff}input{width:100px}button{cursor:pointer}.danger{border-color:#a64f4f}.ok{color:#91d28a}.bad{color:#ff8a82}</style></head><body>
<header><h1>DengFOC 四路 M2006</h1><div class="muted">连接热点后访问串口显示的网关地址</div></header><div class="bar"><button onclick="refresh()">刷新状态</button><button class="danger" onclick="stopAll()">全部停止</button><button onclick="call('/api/save?board=0')">保存板 A</button><button onclick="call('/api/save?board=1')">保存板 B</button><span id="msg"></span></div><main id="motors" class="grid"></main><script>
const names=['M2006-1','M2006-2','M2006-3','M2006-4'];const root=document.getElementById('motors');root.innerHTML=names.map((n,i)=>`<section class="card"><h2>${n} <span id="online${i}" class="bad">离线</span></h2><div id="status${i}" class="metrics"></div><div class="row"><button onclick="call('/api/mode?id=${i}&mode=vel')">速度闭环</button><button onclick="call('/api/mode?id=${i}&mode=pos')">位置闭环</button><button class="danger" onclick="call('/api/stop?id=${i}')">停止 / IDLE</button><button onclick="call('/api/clear?id=${i}')">清除错误</button></div><div class="row"><input id="v${i}" type="number" step="0.1" value="0.5"><button onclick="target('velocity',${i})">目标速度 turns/s</button><input id="p${i}" type="number" step="0.1" value="0"><button onclick="target('position',${i})">目标位置 turns</button></div><div class="row"><input id="posPid${i}" type="number" step="0.01" placeholder="Pos P"><button onclick="pid(${i},'pos')">Set</button><input id="velPid${i}" type="number" step="0.001" placeholder="Vel P"><button onclick="pid(${i},'vel')">Set</button><input id="velIPid${i}" type="number" step="0.001" placeholder="Vel I"><button onclick="pid(${i},'vel_i')">Set</button></div></section>`).join('');
async function call(path){try{const r=await fetch(path,{method:'POST'}),d=await r.json();msg.textContent=d.message;msg.className=d.ok?'ok':'bad';refresh()}catch(e){msg.textContent='请求失败：'+e;msg.className='bad'}}function target(kind,id){const value=document.getElementById((kind==='velocity'?'v':'p')+id).value;call('/api/'+kind+'?id='+id+'&value='+encodeURIComponent(value))}function pid(id,key){const map={pos:'posPid',vel:'velPid',vel_i:'velIPid'},value=document.getElementById(map[key]+id).value;call('/api/pid?id='+id+'&key='+key+'&value='+encodeURIComponent(value))}function stopAll(){Promise.all([0,1,2,3].map(id=>call('/api/stop?id='+id)))}
async function refresh(){try{const d=await(await fetch('/api/status',{cache:'no-store'})).json();for(const m of d.motors){const online=document.getElementById('online'+m.id),box=document.getElementById('status'+m.id);online.textContent=m.online?'在线':'离线';online.className=m.online?'ok':'bad';box.innerHTML=m.online?`<div class="item"><small>状态 / 模式</small>${m.stateName} / ${m.controlMode}:${m.inputMode}</div><div class="item"><small>位置 turns</small>${m.position}</div><div class="item"><small>速度 turns/s</small>${m.velocity}</div><div class="item"><small>Iq 实测 / 设定 A</small>${m.iq} / ${m.iqSetpoint}</div><div class="item"><small>轴 / 电机 / 编码器 / 控制器错误</small>${m.axisError} / ${m.motorError} / ${m.encoderError} / ${m.controllerError}</div><div class="item"><small>校准 / 编码器就绪 / 速度限制</small>${m.calibrated} / ${m.encoderReady} / ${m.velocityLimit}</div><div class="item"><small>PID pos P / vel P / vel I</small>${m.posGain} / ${m.velGain} / ${m.velIntegratorGain}</div>`:`<div class="item">${m.error||'UART 无响应'}</div>`}}catch(e){msg.textContent='状态读取失败：'+e}}setInterval(refresh,1500);refresh();</script></body></html>)HTML";

void setup() {
  Serial.begin(115200);
  BoardA.begin(UART_BAUD, SERIAL_8N1, BOARD_A_RX, BOARD_A_TX);
  BoardB.begin(UART_BAUD, SERIAL_8N1, BOARD_B_RX, BOARD_B_TX);
  WiFi.mode(WIFI_AP); WiFi.setSleep(false);
  WiFi.softAPConfig(IPAddress(192,168,4,1), IPAddress(192,168,4,1), IPAddress(255,255,255,0));
  const bool ap = WiFi.softAP(AP_SSID, AP_PASSWORD, 6, false, 4);
  server.on("/", HTTP_GET, [](){ server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/mode", HTTP_POST, [](){ int id=requestMotorId(); String mode=server.arg("mode"), result; if(id<0)return sendResult(false,"motor id must be 0-3"); if(mode!="vel"&&mode!="pos")return sendResult(false,"mode must be vel or pos"); bool ok=enterMode(id,mode=="vel"?2:3,mode=="vel"?1:5,result); sendResult(ok,result); });
  server.on("/api/velocity", HTTP_POST, [](){ int id=requestMotorId(); float value=0,limit=NAN; String result; long state=-1,mode=-1; if(id<0)return sendResult(false,"motor id must be 0-3"); if(!parseTarget(value))return sendResult(false,"invalid velocity"); HardwareSerial& p=boardFor(id); String a=axisPath(id); if(!readFloat(p,a+".controller.config.vel_limit",limit)||fabsf(value)>limit)return sendResult(false,"target exceeds configured vel_limit"); if(!readLong(p,a+".current_state",state)||!readLong(p,a+".controller.config.control_mode",mode)||state!=8||mode!=2)return sendResult(false,"enter velocity mode first"); p.println("v "+String(axisFor(id))+" "+String(value,6)+" 0"); sendResult(true,"velocity target sent: "+String(value,4)+" turns/s"); });
  server.on("/api/position", HTTP_POST, [](){ int id=requestMotorId(); float value=0; if(id<0)return sendResult(false,"motor id must be 0-3"); if(!parseTarget(value)||fabsf(value)>MAX_POSITION_TURNS)return sendResult(false,"invalid position; range is +/-1000 turns"); HardwareSerial& p=boardFor(id); String a=axisPath(id); long state=-1,mode=-1; if(!readLong(p,a+".current_state",state)||!readLong(p,a+".controller.config.control_mode",mode)||state!=8||mode!=3)return sendResult(false,"enter position mode first"); p.println("t "+String(axisFor(id))+" "+String(value,6)); sendResult(true,"position target sent: "+String(value,4)+" turns"); });
  server.on("/api/stop", HTTP_POST, [](){ int id=requestMotorId(); String result; if(id<0)return sendResult(false,"motor id must be 0-3"); sendResult(stopMotor(id,result),result); });
  server.on("/api/clear", HTTP_POST, [](){ int id=requestMotorId(); String result; if(id<0)return sendResult(false,"motor id must be 0-3"); sendResult(clearErrors(id,result),result); });
  server.on("/api/pid", HTTP_POST, [](){ int id=requestMotorId(); float value=0; String result; if(id<0)return sendResult(false,"motor id must be 0-3"); if(!parseTarget(value))return sendResult(false,"invalid PID gain"); bool ok=setPidGain(id,server.arg("key"),value,result); sendResult(ok,result); });
  server.on("/api/save", HTTP_POST, [](){ String result; int board=server.hasArg("board")?server.arg("board").toInt():-1; sendResult(saveBoard(board,result),result); });
  server.begin();
  Serial.printf("Four M2006 controller; A RX/TX=%d/%d, B RX/TX=%d/%d baud=%lu; AP=%s started=%d IP=%s\r\n",BOARD_A_RX,BOARD_A_TX,BOARD_B_RX,BOARD_B_TX,static_cast<unsigned long>(UART_BAUD),AP_SSID,ap?1:0,WiFi.softAPIP().toString().c_str());
  Serial.println("No ODrive writes or motor motion are sent during boot.");
}

void loop() { server.handleClient(); delay(2); }
