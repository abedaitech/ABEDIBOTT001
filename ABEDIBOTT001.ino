/*
 * ABEDIBOTT Smart Car Firmware – Optimized for ESP32 Core 3.x
 Pin map used in this firmware:
 - MFRC522 RFID: SS=D5, RST=D4, SCK=D18, MISO=D35, MOSI=D23
 - LCD I2C 16x2: SDA=D21, SCL=D22
 - HC-SR04: Trig=D13, Echo=D34
 - SG90 Servo: Pin D25
 - Piezo Buzzer: Pin D2
 - L298N Motor Driver: ENA=D19, IN1=D14, IN2=D27, ENB=D33, IN3=D32, IN4=D26
 - Utility Status RGB: RED=D12, GREEN=D15
 */
#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <freertos/semphr.h>
#include <LittleFS.h>
#include <DNSServer.h>   // <-- ADDED for DNS redirection

// #define DEBUG  // Uncomment for serial debug

// ===== Pin Definitions =====
#define RFID_SS      5
#define RFID_RST     4
#define SERVO_PIN    25
#define TRIG_PIN     13
#define ECHO_PIN     34
#define BUZZER_PIN   2
#define LED_RED      12
#define LED_GREEN    15
#define ENA          19
#define IN1          14
#define IN2          27
#define ENB          33
#define IN3          32
#define IN4          26

// ===== Constants =====
#define VALID_PIN       "1234"
#define SAFE_DISTANCE   40
#define FOLLOW_MIN      15
#define FOLLOW_MAX      25
#define SERVO_MIN_PULSE 500
#define SERVO_MAX_PULSE 2400
#define SERVO_CENTER    90
#define SCAN_DELAY      250
#define AUTO_LOCK_TIMEOUT 600000  // 10 minutes

// ===== LEDC Channels =====
#define BUZZER_CHANNEL  3
#define BUZZER_FREQ     1000
#define BUZZER_RES      10
#define MOTOR_CHANNEL_A 1
#define MOTOR_CHANNEL_B 2
#define MOTOR_FREQ      1000
#define MOTOR_RES       8

// ===== State Machine =====
enum SystemState {
  STATE_LOCKED,
  STATE_READY,
  STATE_MANUAL,
  STATE_OBSTACLE_AVOID,
  STATE_FOLLOW
};

volatile SystemState currentState = STATE_LOCKED;
SemaphoreHandle_t stateMutex;
SemaphoreHandle_t speedMutex;
int motorSpeed = 180;
unsigned long lastCommandTime = 0;
unsigned long lastTelemetry = 0;
unsigned long lastRFIDCheck = 0;
String oldLine1 = "", oldLine2 = "";

// ===== Effect State Machines (non‑blocking) =====
enum EffectType { EFFECT_NONE, EFFECT_DISCO, EFFECT_HORN, EFFECT_MELODY };
EffectType currentEffect = EFFECT_NONE;
unsigned long effectStartTime = 0;
int effectStep = 0;          // for disco/horn state
String melodyCommand = "";   // for melodies

LiquidCrystal_I2C lcd(0x27, 16, 2);
MFRC522 rfid(RFID_SS, RFID_RST);
Servo scanServo;
WebServer server(80);
DNSServer dnsServer;          // <-- ADDED DNS server object
byte masterUID[4] = {0xAD, 0xD9, 0x3D, 0x02};

// ===== Prototypes =====
void stopMotors();
void setMotorSpeed(int speed);
void lcdPrint(String l1, String l2);
bool validatePIN(String pin);
bool handleCommand(String cmd);
void ledOff();
void initServo();
void initBuzzer();
void initMotors();
void moveForward(int speed);
void moveBackward(int speed);
void turnLeft(int speed);
void turnRight(int speed);
void rotateCW(int speed);
void rotateCCW(int speed);
void moveNE(int speed);
void moveNW(int speed);
void moveSE(int speed);
void moveSW(int speed);
long readDistanceCM();
long scanDirection(int angle);
void obstacleAvoidance();
void followMode();
void updateTelemetry();
void processEffects();       // main loop effect processor
void startDisco();
void startHorn();
void startMelody(String cmd);

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  stateMutex = xSemaphoreCreateMutex();
  speedMutex = xSemaphoreCreateMutex();

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS Mount Failed");
    return;
  }

  initServo();
  initBuzzer();
  initMotors();

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  ledOff();

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();

  SPI.begin(18, 35, 23, 5);
  rfid.PCD_Init();

  WiFi.softAP("ABEDIBOTT7", "12345678");
  IPAddress IP = WiFi.softAPIP();
  Serial.print("AP IP: "); Serial.println(IP);

  // ---------- DNS server start ----------
  dnsServer.start(53, "*", IP);   // respond to any domain with our IP
  Serial.println("DNS server active: any domain name resolves to " + IP.toString());
  // -------------------------------------

  // ===== Web Server =====
  server.on("/", []() {
    File file = LittleFS.open("/index.html", "r");
    if (!file) { server.send(404, "text/plain", "Not Found"); return; }
    server.streamFile(file, "text/html");
    file.close();
  });

  // ===== /ping endpoint =====
  server.on("/ping", []() {
    SystemState snap;
    if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
      snap = currentState;
      xSemaphoreGive(stateMutex);
    }
    String response = "{\"connected\":true,\"locked\":";
    response += (snap == STATE_LOCKED) ? "true" : "false";
    response += "}";
    server.send(200, "application/json", response);
  });

  // ===== /cmd endpoint =====
  server.on("/cmd", []() {
    bool authed = false;
    if (server.hasArg("pin") && validatePIN(server.arg("pin"))) {
      authed = true;
    }

    if (server.hasArg("move")) {
      SystemState snap;
      if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
        snap = currentState;
        xSemaphoreGive(stateMutex);
      }
      if (!authed && snap == STATE_LOCKED) {
        server.send(423, "application/json", "{\"status\":\"locked\",\"error\":\"ACCESS DENIED\"}");
        return;
      }

      String cmd = server.arg("move");
      #ifdef DEBUG
      Serial.print("Received command: ");
      Serial.println(cmd);
      #endif

      bool success = handleCommand(cmd);

      if (success) {
        String response = "{\"status\":\"ok\",\"cmd\":\"" + cmd + "\"}";
        server.send(200, "application/json", response);
      } else {
        String response = "{\"status\":\"error\",\"cmd\":\"" + cmd + "\"}";
        server.send(400, "application/json", response);
      }
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"missing 'move' parameter\"}");
    }
  });

  server.onNotFound([]() {
    String path = server.uri();
    if (LittleFS.exists(path)) {
      File file = LittleFS.open(path, "r");
      if (file) {
        String ct = "text/plain";
        if (path.endsWith(".html")) ct = "text/html";
        else if (path.endsWith(".css")) ct = "text/css";
        else if (path.endsWith(".js")) ct = "application/javascript";
        else if (path.endsWith(".png")) ct = "image/png";
        else if (path.endsWith(".jpg") || path.endsWith(".jpeg")) ct = "image/jpeg";
        else if (path.endsWith(".ico")) ct = "image/x-icon";
        server.streamFile(file, ct);
        file.close();
        return;
      }
    }
    server.send(404, "text/plain", "Not Found");
  });

  server.begin();

  // WiFi task on core 0
  xTaskCreatePinnedToCore(
    [](void*) { while (true) { server.handleClient(); vTaskDelay(10 / portTICK_PERIOD_MS); } },
    "wifiTask", 4096, NULL, 1, NULL, 0
  );

  // Startup tone (blocking but short)
  secureBeep(800, 100);
  delay(120);
  secureBeep(1200, 150);
  lcdPrint("SYSTEM LOCKED", "SCAN RFID/PIN");
  lastCommandTime = millis();
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  dnsServer.processNextRequest();   // <-- ADDED: handle DNS queries

  checkRFID();

  SystemState localState;
  if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
    localState = currentState;
    xSemaphoreGive(stateMutex);
  }

  // Auto-lock timeout
  if (localState != STATE_LOCKED && millis() - lastCommandTime > AUTO_LOCK_TIMEOUT) {
    if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
      currentState = STATE_LOCKED;
      stopMotors();
      ledOff();
      xSemaphoreGive(stateMutex);
    }
    secureBeep(500, 200);
    lcdPrint("AUTO-LOCKED", "SCAN RFID/PIN");
  }

  switch (localState) {
    case STATE_LOCKED: stopMotors(); break;
    case STATE_READY:  stopMotors(); break;
    case STATE_MANUAL: updateTelemetry(); break;
    case STATE_OBSTACLE_AVOID: obstacleAvoidance(); break;
    case STATE_FOLLOW: followMode(); break;
  }

  // Process non‑blocking effects (disco, horn, melody)
  processEffects();
}

// ============================================================
//  EFFECT PROCESSOR (non‑blocking)
// ============================================================
void processEffects() {
  static unsigned long lastEffectTime = 0;
  unsigned long now = millis();

  if (currentEffect == EFFECT_DISCO) {
    const int totalSteps = 40;  // 20 cycles * 2 toggles
    if (effectStep < totalSteps) {
      if (now - lastEffectTime >= 150) {
        lastEffectTime = now;
        bool redOn = (effectStep % 2 == 0);
        digitalWrite(LED_RED, redOn ? HIGH : LOW);
        digitalWrite(LED_GREEN, redOn ? LOW : HIGH);
        effectStep++;
      }
    } else {
      ledOff();
      currentEffect = EFFECT_NONE;
    }
    return;
  }

  if (currentEffect == EFFECT_HORN) {
    const int hornFreqs[] = {420, 470, 520};
    const int hornDurations[] = {180, 220, 350};
    const int totalBeeps = 3;
    if (effectStep < totalBeeps) {
      if (now - lastEffectTime >= hornDurations[effectStep] * 0.9) {
        ledcWriteTone(BUZZER_PIN, hornFreqs[effectStep]);
        lastEffectTime = now;
        effectStep++;
      }
    } else {
      if (now - lastEffectTime >= hornDurations[totalBeeps-1] * 0.1) {
        ledcWriteTone(BUZZER_PIN, 0);
        currentEffect = EFFECT_NONE;
      }
    }
    return;
  }

  if (currentEffect == EFFECT_MELODY) {
    if (melodyCommand != "") {
      #ifdef DEBUG
      Serial.print("Playing melody: ");
      Serial.println(melodyCommand);
      #endif
      if (melodyCommand == "BUZZER_A") playJingleBells();
      else if (melodyCommand == "BUZZER_B") playHappyBirthday();
      else if (melodyCommand == "BUZZER_C") playCarAlarm();
      melodyCommand = "";
      currentEffect = EFFECT_NONE;
    }
    return;
  }
}

// ============================================================
//  EFFECT STARTERS
// ============================================================
void startDisco() {
  currentEffect = EFFECT_NONE;
  ledOff();
  effectStep = 0;
  effectStartTime = millis();
  currentEffect = EFFECT_DISCO;
}

void startHorn() {
  currentEffect = EFFECT_NONE;
  ledcWriteTone(BUZZER_PIN, 0);
  effectStep = 0;
  effectStartTime = millis();
  currentEffect = EFFECT_HORN;
}

void startMelody(String cmd) {
  currentEffect = EFFECT_NONE;
  melodyCommand = cmd;
  currentEffect = EFFECT_MELODY;
}

// ============================================================
//  HARDWARE INIT
// ============================================================
void initServo() {
  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, SERVO_MIN_PULSE, SERVO_MAX_PULSE);
  scanServo.write(SERVO_CENTER);
  delay(300);
}

void initBuzzer() {
  ledcAttach(BUZZER_PIN, BUZZER_FREQ, BUZZER_RES);
  ledcWriteTone(BUZZER_PIN, 0);
}

void initMotors() {
  ledcAttach(ENA, MOTOR_FREQ, MOTOR_RES);
  ledcAttach(ENB, MOTOR_FREQ, MOTOR_RES);
  setMotorSpeed(0);
}

// ============================================================
//  UTILITY FUNCTIONS
// ============================================================
void setMotorSpeed(int speed) {
  int s = constrain(speed, 0, 255);
  ledcWrite(ENA, s);
  ledcWrite(ENB, s);
}

void stopMotors() {
  setMotorSpeed(0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void moveForward(int speed) {
  setMotorSpeed(speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void moveBackward(int speed) {
  setMotorSpeed(speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}

void turnLeft(int speed) {
  setMotorSpeed(speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void turnRight(int speed) {
  setMotorSpeed(speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}

void rotateCW(int speed) {
  setMotorSpeed(speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}

void rotateCCW(int speed) {
  setMotorSpeed(speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void moveNE(int speed) {
  ledcWrite(ENA, speed);
  ledcWrite(ENB, speed * 0.4);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}
void moveNW(int speed) {
  ledcWrite(ENA, speed * 0.4);
  ledcWrite(ENB, speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}
void moveSE(int speed) {
  ledcWrite(ENA, speed);
  ledcWrite(ENB, speed * 0.4);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}
void moveSW(int speed) {
  ledcWrite(ENA, speed * 0.4);
  ledcWrite(ENB, speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}

// Secure beep – used for short tones (startup, success, fail). Still blocking but short.
void secureBeep(int freq, int duration_ms) {
  ledcWriteTone(BUZZER_PIN, freq);
  delay(duration_ms * 0.9);
  ledcWriteTone(BUZZER_PIN, 0);
  delay(duration_ms * 0.1);
}

void ledOff() { digitalWrite(LED_RED, LOW); digitalWrite(LED_GREEN, LOW); }
void redOn() { digitalWrite(LED_GREEN, LOW); digitalWrite(LED_RED, HIGH); }
void greenOn() { digitalWrite(LED_RED, LOW); digitalWrite(LED_GREEN, HIGH); }

// ============================================================
//  LCD
// ============================================================
String pad16(const String &s) {
  String out = s.substring(0, 16);
  while (out.length() < 16) out += ' ';
  return out;
}
void lcdPrint(String l1, String l2) {
  if (l1 != oldLine1) { lcd.setCursor(0,0); lcd.print(pad16(l1)); oldLine1 = l1; }
  if (l2 != oldLine2) { lcd.setCursor(0,1); lcd.print(pad16(l2)); oldLine2 = l2; }
}

void updateTelemetry() {
  if (millis() - lastTelemetry < 500) return;
  lastTelemetry = millis();
  if (currentState == STATE_MANUAL) {
    int spd;
    if (xSemaphoreTake(speedMutex, portMAX_DELAY) == pdTRUE) {
      spd = motorSpeed;
      xSemaphoreGive(speedMutex);
    }
    float kmh = (spd / 255.0) * 8.0;
    lcdPrint("MODE: MANUAL", "SPD:" + String(kmh, 1) + "km/h");
  }
}

// ============================================================
//  SENSORS
// ============================================================
long readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  return (duration == 0) ? 999 : duration * 0.034 / 2;
}

long scanDirection(int angle) {
  scanServo.write(angle);
  delay(SCAN_DELAY);
  return readDistanceCM();
}

// ============================================================
//  RFID
// ============================================================
bool checkRFID() {
  if (millis() - lastRFIDCheck < 250) return false;
  lastRFIDCheck = millis();
  if (!rfid.PICC_IsNewCardPresent()) return false;
  if (!rfid.PICC_ReadCardSerial()) return false;

  bool match = true;
  for (int i = 0; i < 4; i++) {
    if (rfid.uid.uidByte[i] != masterUID[i]) {
      match = false;
      break;
    }
  }

  if (!match) {
    lcdPrint("ACCESS DENIED", "INVALID CARD");
    secureBeep(300, 300);
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
    return false;
  }

  // ---- SUCCESS ----
  if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
    currentState = STATE_READY;
    xSemaphoreGive(stateMutex);
  }
  lastCommandTime = millis();
  lcdPrint("RFID SUCCESS", "UNLOCKED");
  secureBeep(1200, 100);
  delay(100);
  secureBeep(1500, 150);
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  return true;
}

bool validatePIN(String pin) {
  if (pin == VALID_PIN) {
    if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
      currentState = STATE_READY;
      xSemaphoreGive(stateMutex);
    }
    lastCommandTime = millis();
    lcdPrint("PIN SUCCESS", "SYSTEM READY");
    secureBeep(1200, 100);
    delay(100);
    secureBeep(1500, 150);
    return true;
  }
  lcdPrint("PIN INVALID", "ACCESS DENIED");
  secureBeep(300, 300);
  return false;
}

// ============================================================
//  AUTONOMOUS MODES
// ============================================================
void obstacleAvoidance() {
  int spd;
  if (xSemaphoreTake(speedMutex, portMAX_DELAY) == pdTRUE) {
    spd = motorSpeed;
    xSemaphoreGive(speedMutex);
  }

  long front = readDistanceCM();
  lcdPrint("MODE: AVOID", "OBJ:" + String(front) + "CM");

  if (front > SAFE_DISTANCE) {
    moveForward(spd);
    return;
  }

  stopMotors();
  delay(50);

  long left = scanDirection(150);
  long center = scanDirection(90);
  long right = scanDirection(30);
  scanServo.write(SERVO_CENTER);
  delay(200);

  if (left > right && left > SAFE_DISTANCE) {
    turnLeft(spd);
    unsigned long start = millis();
    while (millis() - start < 600) {
      if (readDistanceCM() > SAFE_DISTANCE) break;
      delay(20);
    }
  } else if (right > SAFE_DISTANCE) {
    turnRight(spd);
    unsigned long start = millis();
    while (millis() - start < 600) {
      if (readDistanceCM() > SAFE_DISTANCE) break;
      delay(20);
    }
  } else {
    moveBackward(spd);
    delay(500);
    rotateCW(spd);
    delay(600);
  }
  stopMotors();
}

void followMode() {
  int spd;
  if (xSemaphoreTake(speedMutex, portMAX_DELAY) == pdTRUE) {
    spd = motorSpeed;
    xSemaphoreGive(speedMutex);
  }

  long dist = readDistanceCM();
  lcdPrint("Follow Mode", "OBJ:" + String(dist) + "CM");

  if (dist > 80) {
    stopMotors();
    return;
  }

  int error = dist - FOLLOW_MAX;
  int speed = constrain(spd * error / 10, -spd, spd);

  if (abs(speed) < 20) {
    stopMotors();
  } else if (speed > 0) {
    moveForward(speed);
  } else {
    moveBackward(-speed);
  }
}

// ============================================================
//  MELODIES (blocking, but only called from main loop)
// ============================================================
void playJingleBells() { 
    int melody[] = {330,330,330,330,330,330,330,392,262,294,330,349,349,349,349,349,330,330,330,330,294,294,330,294,392};
    int duration[] = {250,250,500,250,250,500,250,250,250,250,750,250,250,250,250,250,250,250,250,250,250,250,250,250,750};
    int notes = sizeof(melody)/sizeof(melody[0]);
    for (int i=0; i<notes; i++) { secureBeep(melody[i], duration[i]); delay(duration[i]*0.15); }
}
void playHappyBirthday() {
    int melody[] = {264,264,297,264,352,330,264,264,297,264,396,352,264,264,528,440,352,330,297,466,466,440,352,396,352};
    int duration[] = {250,250,500,500,500,1000,250,250,500,500,500,1000,250,250,500,500,500,500,1000,250,250,500,500,500,1000};
    int notes = sizeof(melody)/sizeof(melody[0]);
    for (int i=0; i<notes; i++) { secureBeep(melody[i], duration[i]); delay(duration[i]*0.12); }
}
void playCarAlarm() {
    for (int cycle=0; cycle<8; cycle++) {
        for (int f=700; f<=1600; f+=40) { ledcWriteTone(BUZZER_PIN, f); delay(15); }
        for (int f=1600; f>=700; f-=40) { ledcWriteTone(BUZZER_PIN, f); delay(15); }
        for (int i=0; i<6; i++) { ledcWriteTone(BUZZER_PIN, 1300); delay(60); ledcWriteTone(BUZZER_PIN, 0); delay(40); }
    }
    ledcWriteTone(BUZZER_PIN, 0);
}

// ============================================================
//  COMMAND HANDLER (runs in WiFi task – fast, non‑blocking)
// ============================================================
bool handleCommand(String cmd) {
  int spd;
  bool success = true;

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    if (currentState == STATE_LOCKED) {
      xSemaphoreGive(stateMutex);
      #ifdef DEBUG
      Serial.println("Command ignored: system locked");
      #endif
      return false;
    }

    // ===== LED Commands (non‑blocking) =====
    if (cmd == "LED_R") { redOn(); }
    else if (cmd == "LED_G") { greenOn(); }
    else if (cmd == "LED_DISCO") { startDisco(); }
    else if (cmd == "LED_OFF") { ledOff(); }

    // ===== Movement (blocking but short, fine) =====
    else if (cmd == "F") { currentState = STATE_MANUAL; moveForward(motorSpeed); }
    else if (cmd == "B") { currentState = STATE_MANUAL; moveBackward(motorSpeed); }
    else if (cmd == "L") { currentState = STATE_MANUAL; turnLeft(motorSpeed); }
    else if (cmd == "R") { currentState = STATE_MANUAL; turnRight(motorSpeed); }
    else if (cmd == "CW") { currentState = STATE_MANUAL; rotateCW(motorSpeed); }
    else if (cmd == "CCW") { currentState = STATE_MANUAL; rotateCCW(motorSpeed); }
    else if (cmd == "NE") { currentState = STATE_MANUAL; moveNE(motorSpeed); }
    else if (cmd == "NW") { currentState = STATE_MANUAL; moveNW(motorSpeed); }
    else if (cmd == "SE") { currentState = STATE_MANUAL; moveSE(motorSpeed); }
    else if (cmd == "SW") { currentState = STATE_MANUAL; moveSW(motorSpeed); }
    else if (cmd == "STOP") { stopMotors(); currentState = STATE_READY; }

    // ===== Modes =====
    else if (cmd == "AVOID") { 
      stopMotors(); 
      currentState = STATE_OBSTACLE_AVOID; 
      #ifdef DEBUG
      Serial.println("State set to AVOID");
      #endif
    }
    else if (cmd == "FOLLOW") { 
      stopMotors(); 
      currentState = STATE_FOLLOW; 
      #ifdef DEBUG
      Serial.println("State set to FOLLOW");
      #endif
    }
    else if (cmd == "LOCK") { 
      stopMotors(); 
      currentState = STATE_LOCKED; 
      ledOff(); 
      secureBeep(500, 200); 
      #ifdef DEBUG
      Serial.println("State set to LOCKED");
      #endif
    }

    // ===== Speed =====
    else if (cmd.startsWith("SPD")) {
      int s = cmd.substring(3).toInt();
      if (xSemaphoreTake(speedMutex, portMAX_DELAY) == pdTRUE) {
        motorSpeed = constrain(s, 0, 255);
        spd = motorSpeed;
        xSemaphoreGive(speedMutex);
      }
      setMotorSpeed(spd);
    }

    // ===== Sounds – start non‑blocking effects =====
    else if (cmd == "BUZZER_A" || cmd == "BUZZER_B" || cmd == "BUZZER_C") {
      startMelody(cmd);
    }
    else if (cmd == "CENTER_HORN") {
      startHorn();
    }
    else {
      success = false;
    }

    if (success) {
      lastCommandTime = millis();
    }

    xSemaphoreGive(stateMutex);
  } else {
    #ifdef DEBUG
    Serial.println("Failed to take state mutex!");
    #endif
    return false;
  }

  return success;
}