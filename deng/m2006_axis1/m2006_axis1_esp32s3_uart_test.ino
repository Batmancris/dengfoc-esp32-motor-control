// DengFOC dual ODrive ASCII UART test for ESP32-S3.
// No motor movement occurs on boot. Initial motion is limited to 3 output rpm.
#include <Arduino.h>

// Change these to free UART-capable pins on your ESP32-S3 board.
static constexpr int ESP32_RX_PIN = 18; // ESP32 RX <- Deng UART TX
static constexpr int ESP32_TX_PIN = 17; // ESP32 TX -> Deng UART RX
static constexpr int AXIS = 1;          // M2006 on axis1
static constexpr float GEAR_RATIO = 36.0f;
static constexpr float MAX_TEST_OUTPUT_RPM = 3.0f;

HardwareSerial Drive(1);
bool moving = false;
unsigned long lastFeedbackMs = 0;

String queryDrive(const String& command, uint32_t timeoutMs = 500) {
  while (Drive.available()) Drive.read();
  Drive.println(command);
  String response;
  const uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    while (Drive.available()) {
      const char c = (char)Drive.read();
      if (c == '\n') {
        response.trim();
        return response;
      }
      if (c != '\r') response += c;
    }
    delay(1);
  }
  response.trim();
  return response;
}

void sendDrive(const String& command) {
  Drive.println(command);
}

void showStatus() {
  Serial.println("Vbus: " + queryDrive("r vbus_voltage") + " V");
  Serial.println("axis1 state: " + queryDrive("r axis1.current_state"));
  Serial.println("axis1 error: " + queryDrive("r axis1.error"));
  Serial.println("axis1 motor error: " + queryDrive("r axis1.motor.error"));
  Serial.println("axis1 controller error: " + queryDrive("r axis1.controller.error"));
  Serial.println("axis1 encoder error: " + queryDrive("r axis1.encoder.error"));
  Serial.println("axis1 rotor turns/s: " + queryDrive("r axis1.encoder.vel_estimate"));
}

void stopAxis() {
  sendDrive("v 1 0 0");
  delay(100);
  sendDrive("w axis1.requested_state 1"); // IDLE
  moving = false;
  Serial.println("axis1 stop requested; IDLE requested.");
}

void startAxis(float outputRpm) {
  if (outputRpm == 0.0f || fabsf(outputRpm) > MAX_TEST_OUTPUT_RPM) {
    Serial.println("For UART proof only, enter a nonzero speed up to +/-3 output rpm.");
    return;
  }
  const long axisError = queryDrive("r axis1.error").toInt();
  const long motorError = queryDrive("r axis1.motor.error").toInt();
  const long controllerError = queryDrive("r axis1.controller.error").toInt();
  const long encoderError = queryDrive("r axis1.encoder.error").toInt();
  if (axisError || motorError || controllerError || encoderError) {
    Serial.println("Fault present; refusing to move. Type s for status; this sketch does not clear faults.");
    return;
  }

  // ODrive enum values: velocity control=2, velocity ramp=2, closed loop=8.
  sendDrive("w axis1.controller.config.control_mode 2");
  sendDrive("w axis1.controller.config.input_mode 2");
  sendDrive("w axis1.controller.config.vel_ramp_rate 1.8"); // 3 output rpm/s
  sendDrive("w axis1.requested_state 8");

  bool closedLoop = false;
  for (int i = 0; i < 20; ++i) {
    delay(100);
    if (queryDrive("r axis1.current_state").toInt() == 8) {
      closedLoop = true;
      break;
    }
    if (queryDrive("r axis1.error").toInt() != 0) break;
  }
  if (!closedLoop) {
    Serial.println("axis1 did not enter closed loop; no velocity command sent.");
    return;
  }

  const float motorTurnsPerSecond = outputRpm * GEAR_RATIO / 60.0f;
  sendDrive("v 1 " + String(motorTurnsPerSecond, 4) + " 0");
  moving = true;
  Serial.printf("axis1 velocity command: output %.2f rpm\n", outputRpm);
}

void setup() {
  Serial.begin(115200); // USB serial monitor
  Serial.setTimeout(100);
  Drive.begin(115200, SERIAL_8N1, ESP32_RX_PIN, ESP32_TX_PIN);
  delay(300);
  Serial.println("ESP32-S3 <-> DengFOC ASCII UART; no automatic motor movement.");
  Serial.println("Commands: s=status, m <output_rpm>=move (max 3 rpm), x=stop/IDLE");
  showStatus();
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line == "s") {
      showStatus();
    } else if (line == "x") {
      stopAxis();
    } else if (line.startsWith("m ")) {
      startAxis(line.substring(2).toFloat());
    } else if (line.length()) {
      Serial.println("Use: s, m 1.0, or x");
    }
  }

  if (moving && millis() - lastFeedbackMs >= 100) {
    sendDrive("u 1"); // refresh ODrive watchdog if enabled
    const String feedback = queryDrive("f 1", 100);
    if (feedback.length()) Serial.println("axis1 pos/vel: " + feedback);
    if (queryDrive("r axis1.error", 100).toInt() != 0) {
      sendDrive("v 1 0 0");
      sendDrive("w axis1.requested_state 1");
      moving = false;
      Serial.println("axis1 reported an error; stop requested.");
    }
    lastFeedbackMs = millis();
  }
}
