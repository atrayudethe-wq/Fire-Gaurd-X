/*
========================================================
              FIRE GUARD ROBOT (SLAVE ESP32)
========================================================
Controller : ESP32-WROOM-32
Communication:
  - HTTP Client -> Raspberry Pi :5000 (/report, /status, /master)
  - HTTP Server :80  <- Raspberry Pi (/dispatch?cmd=..., /move?dir=...)
  - TCP Server  :5000 <- Legacy tower angle stream (ANGLE=0..180)

CHANGELOG / SUMMARY OF CHANGES (vs. Original Slave Code):
  [1] Network & Auto-Discovery:
      - Connects via DHCP first so any hotspot subnet works.
      - Auto-claims 10.59.177.228 on 10.59.177.x to match fire_gaurdx.py (SLAVE_ROBOT_IP).
      - Auto-discovers Pi via mDNS ("sapiens-x.local"), subnet .169, or incoming HTTP IP.
  [2] Structured Data Models (Structs & Enums):
      - Added MasterTelemetry, SlaveTelemetry, HeadingSteerState, ControlMode, ManualDirection.
  [3] Master 360-deg Heading & Pi Signal Sync:
      - Polls Pi GET /status (signal_high) & GET /master (0..360 deg heading) every 500 ms.
      - Accepts HTTP /dispatch?cmd=FIRE&heading=0..360 and turns briefly toward heading
        before driving forward (instead of requiring TCP ANGLE=0..180).
      - Falling edge on signal_high (or RESUME PATROL) returns robot to Standby.
  [4] Persistent Web UI Controls (/move & /extinguish):
      - Fixed 20 ms loop overwriting manual Left/Right/Backward/Stop/Extinguish commands.
      - Obstacle <= 20 cm blocks forward motion while still allowing manual reverse/turn.
  [5] Pump 10s Safety Cutoff:
      - Enforced MAX_PUMP_RUNTIME_MS (10,000 ms) on both local flame and manual extinguish.
  [6] Cleaned Telemetry JSON (/report):
      - Sends "--" instead of "NO ECHO" so Dashboard shows "-- cm" cleanly.
      - Uses "CLEAR (val)"/"DETECTED (val)" so alerts.js (<1000) does not false-alarm.
      - Sends "alert" on local flame detection and clears it once when flame resets.

ALL ORIGINAL GPIO ASSIGNMENTS PRESERVED
========================================================
*/

// [CHANGED] Added <ESPmDNS.h> & <math.h> for sapiens-x.local discovery and 360-deg angle math
#include <WiFi.h>
#include <HTTPClient.h>
#include <ESPmDNS.h>
#include <math.h>

// ======================================================
// 1. WI-FI & NETWORK CONFIGURATION
// ======================================================

const char* WIFI_SSID     = "Redmi 12 5G";
const char* WIFI_PASSWORD = "Atrayu@011";

// [CHANGED] Replaced single hardcoded RPI_IP with expected static Slave IP + fallback Pi IPs/mDNS
const IPAddress EXPECTED_SLAVE_IP(10, 59, 177, 228);
const char* FALLBACK_RPI_IP  = "10.59.177.169";
const char* FALLBACK_RPI_IP2 = "10.211.130.169";
const char* RPI_MDNS_HOST    = "sapiens-x";
const uint16_t RPI_HTTP_PORT = 5000;

WiFiServer server(5000);      // Legacy TCP server (ANGLE=0..180)
WiFiServer httpServer(80);    // Pi Flask HTTP command server (/dispatch, /move)
WiFiClient piClient;

// ======================================================
// 2. ORIGINAL MOTOR PINS — DO NOT CHANGE
// ======================================================

const int ENA = 25;
const int IN1 = 26;
const int IN2 = 27;

const int IN3 = 32;
const int IN4 = 33;
const int ENB = 14;

const int MOTOR_SPEED = 255;
const bool LEFT_MOTOR_REVERSED  = false;
const bool RIGHT_MOTOR_REVERSED = false;

// ======================================================
// 3. ORIGINAL SENSOR PINS — DO NOT CHANGE
// ======================================================

const int FLAME_PIN = 34;

const int TRIG_PIN = 5;
const int ECHO_PIN = 18;

// ======================================================
// 4. ORIGINAL OUTPUT PINS — DO NOT CHANGE
// ======================================================

const int RELAY_PIN  = 19;
const int LED_PIN    = 2;
const int BUZZER_PIN = 15;

// Most relay modules are active LOW. If yours activates on HIGH, set false.
const bool RELAY_ACTIVE_LOW = true;

// ======================================================
// 5. SENSOR, SAFETY & HEADING STEERING TUNING
// ======================================================

const int  FLAME_THRESHOLD       = 2000;
const bool FLAME_VALUE_DECREASES = false;   // true if flame drops ADC, false if HIGH >= 2000

const float OBSTACLE_DISTANCE_CM = 20.0f;

const unsigned long MAX_PUMP_RUNTIME_MS   = 10000UL;
const unsigned long PI_COMMAND_TIMEOUT_MS = 3000UL;
const unsigned long REPORT_INTERVAL_MS    = 1000UL;
const unsigned long PI_SYNC_INTERVAL_MS   = 500UL;
const unsigned long PI_DISCOVER_RETRY_MS  = 5000UL;

// Legacy 0..180 TCP tower angle mapping
const int ANGLE_LEFT_MAX    = 70;
const int ANGLE_FORWARD_MAX = 110;

// [CHANGED] Added 0..360 deg heading steering tuning (Master sweeps 0..360; Slave has no compass)
const float TOWER_FORWARD_HEADING    = 0.0f;   // Master heading corresponding to straight ahead
const float HEADING_DEADBAND_DEG     = 20.0f;  // +/- deg considered straight ahead
const float TURN_MS_PER_DEG          = 7.0f;   // Tune to match chassis turn rate (~630ms for 90 deg)
const unsigned long MAX_TURN_PULSE_MS = 1300UL;
const float REARM_HEADING_DELTA_DEG  = 25.0f;  // Re-orient if locked fire heading shifts markedly

// ======================================================
// 6. STRUCTS & STATE TYPES (DEFINED BEFORE FUNCTIONS)
// ======================================================

// [CHANGED] Added explicit state/telemetry structs & enums so modes persist across 20ms loops
enum ControlMode {
    MODE_AUTONOMOUS = 0,
    MODE_STANDBY,
    MODE_FIRE_DISPATCH,
    MODE_MANUAL,
    MODE_TCP_TOWER
};

enum ManualDirection {
    MANUAL_STOP = 0,
    MANUAL_FORWARD,
    MANUAL_BACKWARD,
    MANUAL_LEFT,
    MANUAL_RIGHT
};

struct MasterTelemetry {
    float heading;
    int servoAngle;
    String direction;
    String status;
    bool sweepActive;
    bool signalHigh;
    bool prevSignalHigh;
    bool valid;
    unsigned long lastSyncMs;
};

struct SlaveTelemetry {
    int flameAdc;
    bool flameDetected;
    float distanceCm;
    bool obstacleDetected;
    int mqGasPpm;
    bool pumpRunning;
    bool pumpTimedOut;
    bool fireActive;
    float activeTargetHeading;
    String modeLabel;
    String statusText;
    String alertText;
};

struct HeadingSteerState {
    bool active;
    bool turning;
    int turnDir;                    // -1 = left, 0 = straight, +1 = right
    float targetHeading;
    unsigned long turnStartMs;
    unsigned long turnDurationMs;
};

// ======================================================
// 7. ROBOT RUNTIME STATE
// ======================================================

MasterTelemetry masterState = { 0.0f, 0, "N", "Patrolling", true, false, false, false, 0 };
SlaveTelemetry  slaveState  = { 0, false, -1.0f, false, 420, false, false, false, 0.0f, "AUTONOMOUS", "Booting", "" };
HeadingSteerState steerState = { false, false, 0, 0.0f, 0, 0 };

ControlMode currentMode      = MODE_AUTONOMOUS;
ManualDirection manualDir    = MANUAL_STOP;
bool manualPumpRequested     = false;

bool piOnline                = false;
bool mdnsStarted             = false;
bool wifiIpPrinted           = false;
bool attemptedStaticAlign    = false;
bool staticAlignPending      = false;
unsigned long staticAlignStartMs = 0;

String activePiIp            = "";
int piFailStreak             = 0;
unsigned long lastDiscoverMs = 0;
unsigned long lastSyncMs     = 0;
unsigned long lastReportTime = 0;

bool angleCommandValid       = false;
int  towerAngle              = 90;
unsigned long lastPiCommandTime = 0;

unsigned long pumpStartTime  = 0;
bool pumpRunning             = false;
bool pumpTimedOut            = false;
bool prevLocalFlame          = false;
bool pendingClearAlert       = false;

String commandBuffer         = "";

// ======================================================
// 8. ANGLE HELPERS
// ======================================================

float normalizeHeading360(float angle) {
    float h = fmodf(angle, 360.0f);
    if (h < 0.0f) h += 360.0f;
    return h;
}

float shortestSignedAngleDiff(float target, float reference) {
    float diff = normalizeHeading360(target) - normalizeHeading360(reference);
    if (diff > 180.0f) diff -= 360.0f;
    if (diff < -180.0f) diff += 360.0f;
    return diff;
}

const char* modeToString(ControlMode mode) {
    switch (mode) {
        case MODE_AUTONOMOUS:    return "AUTONOMOUS";
        case MODE_STANDBY:       return "STANDBY";
        case MODE_FIRE_DISPATCH: return "FIRE_DISPATCH";
        case MODE_MANUAL:        return "MANUAL";
        case MODE_TCP_TOWER:     return "TCP_TOWER";
        default:                 return "UNKNOWN";
    }
}

void startHeadingDispatch(float headingDeg, bool forceReorient) {
    float normHeading = normalizeHeading360(headingDeg);
    float diffFromCurrent = fabsf(shortestSignedAngleDiff(normHeading, steerState.targetHeading));

    if (forceReorient || !steerState.active || diffFromCurrent >= REARM_HEADING_DELTA_DEG) {
        float rel = shortestSignedAngleDiff(normHeading, TOWER_FORWARD_HEADING);
        steerState.active = true;
        steerState.targetHeading = normHeading;

        if (fabsf(rel) <= HEADING_DEADBAND_DEG) {
            steerState.turning = false;
            steerState.turnDir = 0;
            steerState.turnDurationMs = 0;
        } else {
            steerState.turnDir = (rel > 0.0f) ? 1 : -1;
            unsigned long dur = (unsigned long)(fabsf(rel) * TURN_MS_PER_DEG);
            if (dur > MAX_TURN_PULSE_MS) dur = MAX_TURN_PULSE_MS;
            steerState.turnDurationMs = dur;
            steerState.turnStartMs = millis();
            steerState.turning = true;
        }
    }

    slaveState.activeTargetHeading = normHeading;
    currentMode = MODE_FIRE_DISPATCH;
    manualPumpRequested = false;
    lastPiCommandTime = millis();
}

// ======================================================
// 9. MOTOR CONTROL
// ======================================================

void driveMotor(int enablePin, int pinA, int pinB, int speedValue, bool reversed) {
    speedValue = constrain(speedValue, -255, 255);
    if (reversed) speedValue = -speedValue;

    if (speedValue > 0) {
        digitalWrite(pinA, HIGH);
        digitalWrite(pinB, LOW);
        analogWrite(enablePin, speedValue);
    } else if (speedValue < 0) {
        digitalWrite(pinA, LOW);
        digitalWrite(pinB, HIGH);
        analogWrite(enablePin, -speedValue);
    } else {
        analogWrite(enablePin, 0);
        digitalWrite(pinA, LOW);
        digitalWrite(pinB, LOW);
    }
}

void moveForward() {
    driveMotor(ENA, IN1, IN2, MOTOR_SPEED, LEFT_MOTOR_REVERSED);
    driveMotor(ENB, IN3, IN4, MOTOR_SPEED, RIGHT_MOTOR_REVERSED);
}

void moveBackward() {
    driveMotor(ENA, IN1, IN2, -MOTOR_SPEED, LEFT_MOTOR_REVERSED);
    driveMotor(ENB, IN3, IN4, -MOTOR_SPEED, RIGHT_MOTOR_REVERSED);
}

void turnLeft() {
    driveMotor(ENA, IN1, IN2, -MOTOR_SPEED, LEFT_MOTOR_REVERSED);
    driveMotor(ENB, IN3, IN4, MOTOR_SPEED, RIGHT_MOTOR_REVERSED);
}

void turnRight() {
    driveMotor(ENA, IN1, IN2, MOTOR_SPEED, LEFT_MOTOR_REVERSED);
    driveMotor(ENB, IN3, IN4, -MOTOR_SPEED, RIGHT_MOTOR_REVERSED);
}

void stopMotors() {
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}

// ======================================================
// 10. WATER PUMP CONTROL (WITH 10s SAFETY TIMEOUT)
// ======================================================

void setPump(bool state) {
    if (state && !pumpRunning) {
        pumpStartTime = millis();
    }
    pumpRunning = state;

    if (RELAY_ACTIVE_LOW) {
        digitalWrite(RELAY_PIN, state ? LOW : HIGH);
    } else {
        digitalWrite(RELAY_PIN, state ? HIGH : LOW);
    }
    digitalWrite(BUZZER_PIN, state ? HIGH : LOW);
}

// [CHANGED] Enforces MAX_PUMP_RUNTIME_MS (10s) cutoff (previously declared but never checked)
void runPumpWithTimeout() {
    if (pumpTimedOut) {
        setPump(false);
        return;
    }
    if (!pumpRunning) {
        setPump(true);
    }
    if (millis() - pumpStartTime >= MAX_PUMP_RUNTIME_MS) {
        pumpTimedOut = true;
        setPump(false);
        manualPumpRequested = false;
        Serial.println("SAFETY CUTOFF: Pump max runtime (10s) reached.");
    }
}

// ======================================================
// 11. SENSORS (ANALOG FLAME + ULTRASONIC)
// ======================================================

int readFlameSensor() {
    return analogRead(FLAME_PIN);
}

bool checkFlameDetected(int rawAdc) {
    if (FLAME_VALUE_DECREASES) {
        return rawAdc <= FLAME_THRESHOLD;
    }
    return rawAdc >= FLAME_THRESHOLD;
}

float readUltrasonicCM() {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(3);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000);
    if (duration == 0) return -1.0f;

    float cm = duration * 0.0343f / 2.0f;
    if (cm < 2.0f || cm > 400.0f) return -1.0f;
    return cm;
}

// ======================================================
// 12. LIGHTWEIGHT JSON FIELD PARSERS (NO EXTRA LIBS)
// ======================================================

// [CHANGED] Added lightweight JSON parsers for Pi /status and /master (zero external libs)
int findJsonKeyValueStart(const String& json, const char* key) {
    String pattern = String("\"") + key + "\"";
    int idx = json.indexOf(pattern);
    if (idx < 0) return -1;
    idx = json.indexOf(':', idx + pattern.length());
    if (idx < 0) return -1;
    idx++;
    while (idx < (int)json.length() && (json[idx] == ' ' || json[idx] == '\t')) idx++;
    return idx;
}

bool extractJsonBool(const String& json, const char* key, bool& outVal) {
    int idx = findJsonKeyValueStart(json, key);
    if (idx < 0) return false;
    if (json.startsWith("true", idx))  { outVal = true;  return true; }
    if (json.startsWith("false", idx)) { outVal = false; return true; }
    return false;
}

bool extractJsonFloat(const String& json, const char* key, float& outVal) {
    int idx = findJsonKeyValueStart(json, key);
    if (idx < 0) return false;
    int end = idx;
    while (end < (int)json.length()) {
        char c = json[end];
        if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') end++;
        else break;
    }
    if (end == idx) return false;
    outVal = json.substring(idx, end).toFloat();
    return true;
}

bool extractJsonInt(const String& json, const char* key, int& outVal) {
    float f = 0.0f;
    if (!extractJsonFloat(json, key, f)) return false;
    outVal = (int)roundf(f);
    return true;
}

bool extractJsonString(const String& json, const char* key, String& outVal) {
    int idx = findJsonKeyValueStart(json, key);
    if (idx < 0 || idx >= (int)json.length() || json[idx] != '"') return false;
    int closeQuote = json.indexOf('"', idx + 1);
    if (closeQuote < 0) return false;
    outVal = json.substring(idx + 1, closeQuote);
    return true;
}

// ======================================================
// 13. QUERY PARAMETER & COMMAND HANDLER
// ======================================================

bool extractParamValue(const String& upperCmd, const char* keyWithEq, String& outVal) {
    int tag = upperCmd.indexOf(keyWithEq);
    if (tag < 0) return false;
    int start = tag + strlen(keyWithEq);
    int end = start;
    while (end < (int)upperCmd.length()) {
        char c = upperCmd[end];
        if (c == ' ' || c == '&' || c == '\r' || c == '\n') break;
        end++;
    }
    outVal = upperCmd.substring(start, end);
    outVal.trim();
    return outVal.length() > 0;
}

bool isValidNumberStr(const String& s) {
    if (s.length() == 0) return false;
    bool hasDigit = false;
    for (int i = 0; i < (int)s.length(); i++) {
        char c = s[i];
        if (c >= '0' && c <= '9') hasDigit = true;
        else if ((c == '-' || c == '+') && i == 0) continue;
        else if (c == '.') continue;
        else return false;
    }
    return hasDigit;
}

// [CHANGED] Parses HEADING=, ANGLE=, CMD=, and DIR= independently (instead of mutually exclusive else-if)
void processCommand(String command) {
    command.trim();
    if (command.length() == 0) return;

    String upper = command;
    upper.toUpperCase();

    Serial.print("Command RX: ");
    Serial.println(upper);

    String val;
    bool handled = false;
    bool hasHeading = false;
    float parsedHeading = masterState.valid ? masterState.heading : TOWER_FORWARD_HEADING;

    // 1. Check HEADING=0..360 (used by fire_gaurdx.py /dispatch?cmd=FIRE&heading=...)
    if (extractParamValue(upper, "HEADING=", val) && isValidNumberStr(val)) {
        parsedHeading = normalizeHeading360(val.toFloat());
        hasHeading = true;
        handled = true;
        Serial.print("HEADING ACCEPTED: ");
        Serial.println(parsedHeading, 1);
    }

    // 2. Check legacy TCP ANGLE=0..180
    if (extractParamValue(upper, "ANGLE=", val) && isValidNumberStr(val)) {
        int parsedAngle = val.toInt();
        if (parsedAngle >= 0 && parsedAngle <= 180) {
            towerAngle = parsedAngle;
            angleCommandValid = true;
            lastPiCommandTime = millis();
            if (piClient && piClient.connected()) {
                currentMode = MODE_TCP_TOWER;
            }
            handled = true;
            Serial.print("TCP ANGLE ACCEPTED: ");
            Serial.println(towerAngle);
        } else {
            Serial.println("WARNING: INVALID TCP ANGLE (use 0-180)");
        }
    }

    // 3. Check CMD= or bare text command
    String cmdVal = "";
    extractParamValue(upper, "CMD=", cmdVal);

    if (cmdVal == "FIRE" || upper == "FIRE") {
        pumpTimedOut = false;
        startHeadingDispatch(parsedHeading, true);
        handled = true;
        Serial.print("PI DISPATCH: FIRE -> TARGET HEADING ");
        Serial.println(steerState.targetHeading, 1);
    } else if (cmdVal == "SAFE" || upper == "SAFE") {
        steerState.active = false;
        manualPumpRequested = false;
        pumpTimedOut = false;
        manualDir = MANUAL_STOP;
        currentMode = MODE_STANDBY;
        lastPiCommandTime = millis();
        handled = true;
        Serial.println("PI STATUS: SAFE -> STANDBY STOP");
    } else if (cmdVal == "EXTINGUISH" || upper == "EXTINGUISH") {
        stopMotors();
        steerState.active = false;
        manualDir = MANUAL_STOP;
        manualPumpRequested = true;
        pumpTimedOut = false;
        currentMode = MODE_MANUAL;
        lastPiCommandTime = millis();
        handled = true;
        Serial.println("PI COMMAND: EXTINGUISHER ACTIVATED (10s max safety)");
    }

    // 4. Check DIR= manual navigation (/move?dir=forward|backward|left|right|stop)
    String dirVal = "";
    if (extractParamValue(upper, "DIR=", dirVal)) {
        steerState.active = false;
        currentMode = MODE_MANUAL;
        lastPiCommandTime = millis();
        handled = true;

        if (dirVal == "FORWARD") {
            manualDir = MANUAL_FORWARD;
            Serial.println("MANUAL DRIVE: FORWARD");
        } else if (dirVal == "BACKWARD") {
            manualDir = MANUAL_BACKWARD;
            Serial.println("MANUAL DRIVE: BACKWARD");
        } else if (dirVal == "LEFT") {
            manualDir = MANUAL_LEFT;
            Serial.println("MANUAL DRIVE: LEFT");
        } else if (dirVal == "RIGHT") {
            manualDir = MANUAL_RIGHT;
            Serial.println("MANUAL DRIVE: RIGHT");
        } else if (dirVal == "STOP") {
            manualDir = MANUAL_STOP;
            manualPumpRequested = false;
            pumpTimedOut = false;
            currentMode = piOnline ? MODE_STANDBY : MODE_AUTONOMOUS;
            Serial.println("MANUAL DRIVE: STOP (PUMP OFF)");
        } else {
            handled = false;
        }
    }

    // If only HEADING= was updated while already dispatching
    if (hasHeading && !handled) {
        startHeadingDispatch(parsedHeading, false);
        handled = true;
    }

    if (upper == "STATUS") {
        handled = true;
        Serial.println("PI STATUS REQUEST RECEIVED");
    }

    if (!handled) {
        Serial.println("WARNING: UNKNOWN COMMAND");
    }
}

void handlePiCommunication() {
    // [CHANGED] Capture Pi's real IP from incoming requests & drain headers cleanly
    WiFiClient httpClient = httpServer.accept();
    if (httpClient) {
        IPAddress remoteIp = httpClient.remoteIP();
        if (remoteIp != IPAddress(0, 0, 0, 0)) {
            activePiIp = remoteIp.toString();
            piOnline = true;
            piFailStreak = 0;
        }

        unsigned long startMs = millis();
        String reqLine = "";
        while (httpClient.connected() && millis() - startMs < 250) {
            if (httpClient.available()) {
                char c = (char)httpClient.read();
                if (c == '\n') break;
                if (c != '\r' && reqLine.length() < 160) reqLine += c;
            }
        }
        // Drain leftover HTTP headers briefly to prevent TCP reset
        while (httpClient.available()) httpClient.read();

        if (reqLine.length() > 0) {
            processCommand(reqLine);
        }

        httpClient.println("HTTP/1.1 200 OK");
        httpClient.println("Content-Type: application/json");
        httpClient.println("Connection: close");
        httpClient.println();
        httpClient.println("{\"status\":\"ok\"}");
        httpClient.stop();
    }

    // 2. Handle legacy TCP Server (Port 5000)
    if (!piClient || !piClient.connected()) {
        if (piClient) piClient.stop();
        WiFiClient newClient = server.accept();
        if (newClient) {
            piClient = newClient;
            piClient.setNoDelay(true);
            commandBuffer = "";
            angleCommandValid = false;
            lastPiCommandTime = millis();
            currentMode = MODE_TCP_TOWER;
            Serial.println("\nTCP TOWER CLIENT CONNECTED");
        }
    }

    if (piClient && piClient.connected()) {
        while (piClient.available()) {
            char c = (char)piClient.read();
            if (c == '\n') {
                if (commandBuffer.length() > 0) {
                    processCommand(commandBuffer);
                }
                commandBuffer = "";
            } else if (c != '\r') {
                if (commandBuffer.length() < 128) commandBuffer += c;
                else commandBuffer = "";
            }
        }
    } else if (currentMode == MODE_TCP_TOWER) {
        angleCommandValid = false;
        currentMode = piOnline ? MODE_STANDBY : MODE_AUTONOMOUS;
    }
}

// ======================================================
// 14. WI-FI ALIGNMENT, PI DISCOVERY & MASTER SYNC
// ======================================================

void maintainWifiAndIp() {
    if (WiFi.status() != WL_CONNECTED) {
        wifiIpPrinted = false;
        mdnsStarted = false;
        if (staticAlignPending && millis() - staticAlignStartMs > 8000) {
            Serial.println("Static 10.59.177.228 alignment timed out; reverting to DHCP.");
            staticAlignPending = false;
            WiFi.disconnect(false);
            WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
        return;
    }

    staticAlignPending = false;
    IPAddress local = WiFi.localIP();

    // [CHANGED] Auto-claim 10.59.177.228 on 10.59.177.x so fire_gaurdx.py SLAVE_ROBOT_IP matches!
    if (!attemptedStaticAlign && local[0] == 10 && local[1] == 59 && local[2] == 177 && local != EXPECTED_SLAVE_IP) {
        attemptedStaticAlign = true;
        staticAlignPending = true;
        staticAlignStartMs = millis();
        IPAddress gw = WiFi.gatewayIP();
        IPAddress mask = WiFi.subnetMask();
        IPAddress dns = WiFi.dnsIP();
        Serial.println("10.59.177.x subnet detected; binding Slave to 10.59.177.228...");
        WiFi.disconnect(false);
        delay(50);
        WiFi.config(EXPECTED_SLAVE_IP, gw, mask, dns);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        return;
    }

    if (!mdnsStarted) {
        if (MDNS.begin("fireguard-slave")) {
            mdnsStarted = true;
        }
    }

    if (!wifiIpPrinted) {
        wifiIpPrinted = true;
        Serial.print("ESP32 SLAVE IP: ");
        Serial.println(local);
        if (local != EXPECTED_SLAVE_IP) {
            Serial.println("Note: fire_gaurdx.py SLAVE_ROBOT_IP=10.59.177.228; /report & /master sync still active via Pi discovery.");
        }
    }
}

bool probePiStatusAt(const String& candidateIp) {
    if (candidateIp.length() == 0) return false;
    HTTPClient http;
    http.setConnectTimeout(250);
    http.setTimeout(300);
    String url = String("http://") + candidateIp + ":" + RPI_HTTP_PORT + "/status";
    if (!http.begin(url)) return false;
    int code = http.GET();
    bool ok = false;
    if (code == 200) {
        String body = http.getString();
        if (body.indexOf("signal_high") >= 0) ok = true;
    }
    http.end();
    return ok;
}

void discoverPiIfNeeded() {
    if (WiFi.status() != WL_CONNECTED) {
        piOnline = false;
        return;
    }
    if (activePiIp.length() > 0 && piOnline) return;
    if (millis() - lastDiscoverMs < PI_DISCOVER_RETRY_MS) return;
    lastDiscoverMs = millis();

    // 1. mDNS query for sapiens-x.local
    if (mdnsStarted) {
        IPAddress mdnsIp = MDNS.queryHost(RPI_MDNS_HOST, 250);
        if (mdnsIp != IPAddress(0, 0, 0, 0)) {
            String candidate = mdnsIp.toString();
            if (probePiStatusAt(candidate)) {
                activePiIp = candidate;
                piOnline = true;
                piFailStreak = 0;
                Serial.print("Pi discovered via mDNS: ");
                Serial.println(activePiIp);
                return;
            }
        }
    }

    // 2. Try <current_subnet>.169 and known static Pi IPs
    IPAddress local = WiFi.localIP();
    IPAddress sameSubnet169(local[0], local[1], local[2], 169);
    String candidates[3] = {
        sameSubnet169.toString(),
        String(FALLBACK_RPI_IP),
        String(FALLBACK_RPI_IP2)
    };

    for (int i = 0; i < 3; i++) {
        if (i > 0 && (candidates[i] == candidates[0])) continue;
        if (i == 2 && (candidates[2] == candidates[1])) continue;
        if (probePiStatusAt(candidates[i])) {
            activePiIp = candidates[i];
            piOnline = true;
            piFailStreak = 0;
            Serial.print("Pi discovered via IP probe: ");
            Serial.println(activePiIp);
            return;
        }
    }
}

void recordPiHttpOutcome(bool success) {
    if (success) {
        piFailStreak = 0;
        piOnline = true;
    } else {
        piFailStreak++;
        if (piFailStreak >= 3) {
            piOnline = false;
            activePiIp = "";
            if (currentMode == MODE_STANDBY || currentMode == MODE_FIRE_DISPATCH) {
                steerState.active = false;
                currentMode = MODE_AUTONOMOUS;
            }
        }
    }
}

void syncWithPiMaster() {
    if (WiFi.status() != WL_CONNECTED || activePiIp.length() == 0) return;

    // [CHANGED] Poll /status & /master so Slave syncs with YOLO signal & 0..360 Master heading
    bool statusOk = false;
    {
        HTTPClient http;
        http.setConnectTimeout(250);
        http.setTimeout(300);
        String url = String("http://") + activePiIp + ":" + RPI_HTTP_PORT + "/status";
        if (http.begin(url)) {
            int code = http.GET();
            if (code == 200) {
                String body = http.getString();
                bool sig = false;
                if (extractJsonBool(body, "signal_high", sig)) {
                    masterState.prevSignalHigh = masterState.signalHigh;
                    masterState.signalHigh = sig;
                    statusOk = true;
                }
            }
            http.end();
        }
    }

    if (!statusOk) {
        recordPiHttpOutcome(false);
        return;
    }

    {
        HTTPClient http;
        http.setConnectTimeout(250);
        http.setTimeout(300);
        String url = String("http://") + activePiIp + ":" + RPI_HTTP_PORT + "/master";
        if (http.begin(url)) {
            int code = http.GET();
            if (code == 200) {
                String body = http.getString();
                float h = 0.0f;
                int ang = 0;
                bool sw = true;
                String dirStr, stStr;
                if (extractJsonFloat(body, "heading", h)) {
                    masterState.heading = normalizeHeading360(h);
                    masterState.valid = true;
                }
                if (extractJsonInt(body, "servoAngle", ang))    masterState.servoAngle = ang;
                if (extractJsonBool(body, "sweepActive", sw))   masterState.sweepActive = sw;
                if (extractJsonString(body, "direction", dirStr)) masterState.direction = dirStr;
                if (extractJsonString(body, "status", stStr))     masterState.status = stStr;
                masterState.lastSyncMs = millis();
            }
            http.end();
        }
    }

    recordPiHttpOutcome(true);

    // Rising edge on Pi fire signal -> steer toward Master heading automatically!
    if (masterState.signalHigh && currentMode != MODE_MANUAL && currentMode != MODE_TCP_TOWER) {
        if (!masterState.prevSignalHigh || currentMode != MODE_FIRE_DISPATCH) {
            pumpTimedOut = false;
            float hdg = masterState.valid ? masterState.heading : TOWER_FORWARD_HEADING;
            startHeadingDispatch(hdg, !masterState.prevSignalHigh);
        } else if (masterState.valid) {
            startHeadingDispatch(masterState.heading, false);
        }
    }
    // Falling edge on Pi fire signal (AI cooldown or RESUME PATROL /override/off)
    else if (!masterState.signalHigh && masterState.prevSignalHigh) {
        if (currentMode == MODE_FIRE_DISPATCH) {
            steerState.active = false;
            currentMode = MODE_STANDBY;
        }
    }
}

void sendReadingsToPi() {
    if (WiFi.status() != WL_CONNECTED || activePiIp.length() == 0) return;

    HTTPClient http;
    http.setConnectTimeout(300);
    http.setTimeout(350);
    String url = String("http://") + activePiIp + ":" + RPI_HTTP_PORT + "/report";
    if (!http.begin(url)) {
        recordPiHttpOutcome(false);
        return;
    }
    http.addHeader("Content-Type", "application/json");

    // [CHANGED] Format distance as "--" on no echo (fixes "NO ECHO cm" on dashboard.js)
    String distStr = (slaveState.distanceCm < 0.0f) ? "--" : String(slaveState.distanceCm, 1);
    // [CHANGED] Keep non-numeric label on clear so alerts.js (flameNum < 1000) never false-alarms
    String flameStr = slaveState.flameDetected
        ? ("DETECTED (" + String(slaveState.flameAdc) + ")")
        : ("CLEAR (" + String(slaveState.flameAdc) + ")");

    String json = "{";
    json += "\"flame_adc\":" + String(slaveState.flameAdc) + ",";
    json += "\"ir_flame\":\"" + flameStr + "\",";
    json += "\"flame\":\"" + flameStr + "\",";
    json += "\"mq\":" + String(slaveState.mqGasPpm) + ",";
    json += "\"gas\":\"" + String(slaveState.mqGasPpm) + " PPM\",";
    json += "\"distance_cm\":" + String(slaveState.distanceCm, 1) + ",";
    json += "\"dist\":\"" + distStr + "\",";
    json += "\"distance\":\"" + distStr + "\",";
    json += "\"obstacle\":" + String(slaveState.obstacleDetected ? 1 : 0) + ",";
    json += "\"pump\":" + String(slaveState.pumpRunning ? 1 : 0) + ",";
    json += "\"fire_command\":" + String(slaveState.fireActive ? 1 : 0) + ",";
    json += "\"target_heading\":" + String(slaveState.activeTargetHeading, 1) + ",";
    json += "\"slave_ip\":\"" + WiFi.localIP().toString() + "\",";
    json += "\"mode\":\"" + slaveState.modeLabel + "\",";
    if (slaveState.flameDetected) {
        json += "\"alert\":\"" + slaveState.alertText + "\",";
    } else if (pendingClearAlert) {
        json += "\"alert\":\"\",";
    }
    json += "\"status\":\"" + slaveState.statusText + "\"";
    json += "}";

    int code = http.POST(json);
    http.end();

    if (code == 200) {
        pendingClearAlert = false;
        recordPiHttpOutcome(true);
    } else {
        recordPiHttpOutcome(false);
    }
}

// ======================================================
// 15. SERIAL MONITOR DIAGNOSTICS
// ======================================================

void printStatus() {
    Serial.println();
    Serial.println("========================================");
    Serial.println("        FIRE GUARD ROBOT (SLAVE)");
    Serial.println("========================================");
    Serial.print("Wi-Fi / IP        : ");
    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("CONNECTED (");
        Serial.print(WiFi.localIP());
        Serial.println(")");
    } else {
        Serial.println("DISCONNECTED");
    }

    Serial.print("Raspberry Pi      : ");
    if (piOnline && activePiIp.length() > 0) {
        Serial.print("ONLINE (");
        Serial.print(activePiIp);
        Serial.println(":5000)");
    } else {
        Serial.println("OFFLINE / SEARCHING");
    }

    if (masterState.valid) {
        Serial.print("Master Tower      : ");
        Serial.print(masterState.heading, 1);
        Serial.print(" deg (");
        Serial.print(masterState.direction);
        Serial.print(") | ");
        Serial.print(masterState.status);
        Serial.print(" | Signal=");
        Serial.println(masterState.signalHigh ? "HIGH" : "LOW");
    }

    Serial.print("Control Mode      : ");
    Serial.print(slaveState.modeLabel);
    Serial.print(" -> ");
    Serial.println(slaveState.statusText);

    Serial.print("Flame ADC / State : ");
    Serial.print(slaveState.flameAdc);
    Serial.println(slaveState.flameDetected ? " (FLAME DETECTED)" : " (CLEAR)");

    Serial.print("Ultrasonic        : ");
    if (slaveState.distanceCm < 0.0f) Serial.println("NO ECHO");
    else { Serial.print(slaveState.distanceCm, 1); Serial.println(" cm"); }

    Serial.print("Water Pump        : ");
    Serial.println(slaveState.pumpRunning ? "ON" : "OFF");

    // Display-only sample lines preserved; no MQ/DHT11/HMC5883L hardware attached
    Serial.print("MQ Gas Sensor     : ");
    Serial.println(slaveState.mqGasPpm);
    if (slaveState.pumpTimedOut) {
        Serial.println("Pump safety timeout reached (10s cutoff)");
    }
    Serial.println("========================================");
}

// ======================================================
// 16. MAIN ROBOT DECISION LOGIC
// ======================================================

void updateRobot() {
    int flameAdc = readFlameSensor();
    bool flame = checkFlameDetected(flameAdc);
    float distCm = readUltrasonicCM();
    bool obstacle = (distCm >= 0.0f && distCm <= OBSTACLE_DISTANCE_CM);

    // Emit one alert-clear packet when local flame goes true -> false
    if (prevLocalFlame && !flame) {
        pendingClearAlert = true;
    }
    prevLocalFlame = flame;

    // Transition between Autonomous and Standby as Pi availability changes
    if (currentMode == MODE_AUTONOMOUS && piOnline) {
        currentMode = MODE_STANDBY;
    } else if (currentMode == MODE_STANDBY && !piOnline && (!piClient || !piClient.connected())) {
        currentMode = MODE_AUTONOMOUS;
    }

    // Populate telemetry struct defaults
    slaveState.flameAdc = flameAdc;
    slaveState.flameDetected = flame;
    slaveState.distanceCm = distCm;
    slaveState.obstacleDetected = obstacle;
    slaveState.modeLabel = modeToString(currentMode);
    slaveState.alertText = "";

    // [CHANGED] Mode-based arbitration: preserves manual/extinguish/fire-dispatch states across 20ms ticks
    // Priority 1: Local Flame Sensor (Stops chassis & pumps up to MAX_PUMP_RUNTIME_MS)
    if (flame) {
        stopMotors();
        runPumpWithTimeout();
        slaveState.fireActive = true;
        slaveState.alertText = "SLAVE FLAME DETECTED - PUMP ON";
        slaveState.statusText = pumpTimedOut ? "Flame Detected - Pump Timeout" : "Local Flame - Extinguishing";
    }
    // Priority 2: Manual /extinguish Pump Burst (auto cut off after MAX_PUMP_RUNTIME_MS)
    else if (currentMode == MODE_MANUAL && manualPumpRequested) {
        stopMotors();
        runPumpWithTimeout();
        slaveState.fireActive = true;
        slaveState.statusText = obstacle ? "Obstacle + Manual Extinguish" : "Pump Active (Manual Extinguish)";
    }
    // Priority 3: Obstacle / Safe Driving Arbitration
    else {
        setPump(false);
        pumpTimedOut = false;

        if (currentMode == MODE_MANUAL) {
            slaveState.fireActive = false;
            switch (manualDir) {
                case MANUAL_FORWARD:
                    if (obstacle) {
                        stopMotors();
                        slaveState.statusText = "Stopped - Obstacle Ahead";
                    } else {
                        moveForward();
                        slaveState.statusText = "Manual Forward";
                    }
                    break;
                case MANUAL_BACKWARD:
                    moveBackward();
                    slaveState.statusText = "Manual Backward";
                    break;
                case MANUAL_LEFT:
                    turnLeft();
                    slaveState.statusText = "Manual Left";
                    break;
                case MANUAL_RIGHT:
                    turnRight();
                    slaveState.statusText = "Manual Right";
                    break;
                case MANUAL_STOP:
                default:
                    stopMotors();
                    slaveState.statusText = "Manual Stop";
                    break;
            }
        }
        else if (obstacle) {
            stopMotors();
            slaveState.fireActive = (currentMode == MODE_FIRE_DISPATCH);
            slaveState.statusText = "Stopped - Obstacle Ahead";
        }
        else if (currentMode == MODE_FIRE_DISPATCH) {
            slaveState.fireActive = true;
            if (steerState.turning) {
                if (millis() - steerState.turnStartMs < steerState.turnDurationMs) {
                    if (steerState.turnDir < 0) turnLeft();
                    else turnRight();
                    slaveState.statusText = String("Orienting to Heading ") + String(steerState.targetHeading, 0);
                } else {
                    steerState.turning = false;
                    moveForward();
                    slaveState.statusText = String("Tracking Fire Heading ") + String(steerState.targetHeading, 0);
                }
            } else {
                moveForward();
                slaveState.statusText = String("Tracking Fire Heading ") + String(steerState.targetHeading, 0);
            }
        }
        else if (currentMode == MODE_TCP_TOWER && piClient && piClient.connected()) {
            slaveState.fireActive = false;
            if (!angleCommandValid || millis() - lastPiCommandTime >= PI_COMMAND_TIMEOUT_MS) {
                stopMotors();
                slaveState.statusText = "Stopped - Waiting TCP Angle";
            } else if (towerAngle <= ANGLE_LEFT_MAX) {
                turnLeft();
                slaveState.statusText = "Turning Left - TCP Tower";
            } else if (towerAngle <= ANGLE_FORWARD_MAX) {
                moveForward();
                slaveState.statusText = "Moving Forward - TCP Tower";
            } else {
                turnRight();
                slaveState.statusText = "Turning Right - TCP Tower";
            }
        }
        else if (currentMode == MODE_STANDBY) {
            stopMotors();
            slaveState.fireActive = false;
            slaveState.statusText = "Pi Connected - Standby";
        }
        else {
            // MODE_AUTONOMOUS (Pi & TCP tower offline)
            moveForward();
            slaveState.fireActive = false;
            slaveState.statusText = "Moving Forward - Autonomous";
        }
    }

    slaveState.pumpRunning = pumpRunning;
    slaveState.pumpTimedOut = pumpTimedOut;

    digitalWrite(LED_PIN, (millis() / 500) % 2);
}

// ======================================================
// 17. SETUP & MAIN LOOP
// ======================================================

void setup() {
    Serial.begin(115200);

    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    pinMode(FLAME_PIN, INPUT);
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    pinMode(RELAY_PIN, OUTPUT);
    pinMode(LED_PIN, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);

    analogReadResolution(12);

    stopMotors();
    setPump(false);
    digitalWrite(LED_PIN, LOW);
    digitalWrite(TRIG_PIN, LOW);

    Serial.println();
    Serial.println("========================================");
    Serial.println("     FIRE GUARD SLAVE (INTEGRATED)");
    Serial.println("========================================");
    Serial.print("Relay active level: ");
    Serial.println(RELAY_ACTIVE_LOW ? "ACTIVE LOW" : "ACTIVE HIGH");
    Serial.print("Obstacle stop distance: ");
    Serial.print(OBSTACLE_DISTANCE_CM, 1);
    Serial.println(" cm");

    // Non-blocking Wi-Fi so autonomous/safety starts immediately
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    server.begin();
    httpServer.begin();
    Serial.println("HTTP Command Server: Port 80 | TCP Tower Server: Port 5000");
}

void loop() {
    maintainWifiAndIp();
    discoverPiIfNeeded();
    handlePiCommunication();

    updateRobot();

    if (piOnline && (millis() - lastSyncMs >= PI_SYNC_INTERVAL_MS)) {
        lastSyncMs = millis();
        syncWithPiMaster();
    }

    if (millis() - lastReportTime >= REPORT_INTERVAL_MS) {
        lastReportTime = millis();
        printStatus();
        sendReadingsToPi();
    }

    delay(20);
}
