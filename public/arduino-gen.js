/**
 * Generatore di codice Arduino Uno (.ino) — v3.0
 * Novità v3.0:
 *  - Salvataggio/caricamento automatico calibrazione in EEPROM (comandi SAVE_CAL, RESET_CAL)
 *  - Comando di emergenza STOP (interrompe il movimento anche a metà corsa e alza la penna!)
 *  - Memorizzazione traiettoria Stand-alone in Flash (PROGMEM) per supportare centinaia di punti
 *    (inclusa interpolazione cartesiana rettilinea!) senza esaurire i 2 KB di RAM di Arduino Uno
 *  - Supporto completo Servomotori (3 pin PWM) e Stepper (STEP + DIR, Bresenham sincronizzato)
 */
(function (global) {
  function fmtFloat(n, decimals = 2) {
    const num = Number(n);
    return Number.isFinite(num) ? num.toFixed(decimals) : '0.00';
  }

  function buildHeaderComment(cfg, standalone, pointCount) {
    const now = new Date().toISOString().slice(0, 19).replace('T', ' ');
    return `/*
 * ============================================================================
 * Braccio Robotico Planare 2 DOF + 3° Asse Pennarello (Arduino Uno) [v3.0]
 * Modalità: ${standalone ? `STAND-ALONE (${pointCount} punti in PROGMEM)` : 'FIRMWARE USB LIVE (Web Serial 115200 baud + EEPROM + STOP)'}
 * Tipo motori: ${cfg.motorType === 'stepper' ? 'STEPPER (STEP/DIR)' : 'SERVOMOTORI (3 pin PWM)'}
 * Movimento predefinito: ${cfg.syncMove ? 'SINCRONIZZATO (assi insieme)' : 'SEQUENZIALE (uno alla volta)'}
 * Interpolazione cartesiana rettilinea: ${cfg.linearInterp ? `ATTIVA (passo ${fmtFloat(cfg.linearStepCm, 2)} cm)` : 'DISATTIVA'}
 * Generato il: ${now}
 * ============================================================================
 * Calibrazione inclusa (e salvabile in EEPROM con SAVE_CAL):
 *   Asse 1: zero=${fmtFloat(cfg.cal.a1.zero, 1)}°, offset=${fmtFloat(cfg.cal.a1.offset, 2)}°, scala=${fmtFloat(cfg.cal.a1.scale, 3)}, inverti=${cfg.cal.a1.invert ? 'SI' : 'NO'}, range=[${cfg.cal.a1.min}, ${cfg.cal.a1.max}]
 *   Asse 2: zero=${fmtFloat(cfg.cal.a2.zero, 1)}°, offset=${fmtFloat(cfg.cal.a2.offset, 2)}°, scala=${fmtFloat(cfg.cal.a2.scale, 3)}, inverti=${cfg.cal.a2.invert ? 'SI' : 'NO'}, range=[${cfg.cal.a2.min}, ${cfg.cal.a2.max}]
 *   Penna : SU=${fmtFloat(cfg.cal.penUp, 1)}, GIU=${fmtFloat(cfg.cal.penDown, 1)}, ritardo=${cfg.cal.penDelay} ms
 * ============================================================================
 */`;
  }

  function buildCalAndEepromBlock(cfg) {
    const c = cfg.cal;
    return `#include <EEPROM.h>

const unsigned long EEPROM_MAGIC = 0x52413330UL; // "RA30"

struct CalConfig {
  unsigned long magic;
  float zero1, offset1, scale1;
  int8_t dir1;
  float min1, max1;
  float zero2, offset2, scale2;
  int8_t dir2;
  float min2, max2;
  float penUp, penDown;
  int16_t penDelay;
};

CalConfig cal = {
  EEPROM_MAGIC,
  ${fmtFloat(c.a1.zero, 2)}f, ${fmtFloat(c.a1.offset, 2)}f, ${fmtFloat(c.a1.scale, 3)}f, ${c.a1.invert ? -1 : 1}, ${fmtFloat(c.a1.min, 2)}f, ${fmtFloat(c.a1.max, 2)}f,
  ${fmtFloat(c.a2.zero, 2)}f, ${fmtFloat(c.a2.offset, 2)}f, ${fmtFloat(c.a2.scale, 3)}f, ${c.a2.invert ? -1 : 1}, ${fmtFloat(c.a2.min, 2)}f, ${fmtFloat(c.a2.max, 2)}f,
  ${fmtFloat(c.penUp, 2)}f, ${fmtFloat(c.penDown, 2)}f, ${Math.max(0, Math.round(Number(c.penDelay) || 250))}
};

const CalConfig DEFAULT_CAL = cal;
bool defaultSyncMove = ${cfg.syncMove ? 'true' : 'false'};
volatile bool emergencyStopFlag = false;

void loadCalibrationFromEeprom() {
  CalConfig stored;
  EEPROM.get(0, stored);
  if (stored.magic == EEPROM_MAGIC) {
    cal = stored;
    Serial.println("INFO EEPROM_CAL_LOADED");
  } else {
    Serial.println("INFO DEFAULT_CAL_USED");
  }
}

void saveCalibrationToEeprom() {
  cal.magic = EEPROM_MAGIC;
  EEPROM.put(0, cal);
}

void resetCalibrationEeprom() {
  unsigned long invalid = 0UL;
  EEPROM.put(0, invalid);
  cal = DEFAULT_CAL;
}

float applyCalibration(float thetaDeg, float zeroDeg, float offsetDeg, float scale, int8_t dir, float minDeg, float maxDeg) {
  float val = zeroDeg + (float)dir * (thetaDeg * scale + offsetDeg);
  if (val < minDeg) val = minDeg;
  if (val > maxDeg) val = maxDeg;
  return val;
}

// Controlla durante il movimento se è arrivato il comando di emergenza STOP via USB
bool checkEmergencyStop() {
  if (emergencyStopFlag) return true;
  if (Serial.available() > 0 && Serial.peek() == '!') {
    while (Serial.available() > 0) Serial.read();
    emergencyStopFlag = true;
    return true;
  }
  return false;
}`;
  }

  function buildServoDriver(cfg) {
    return `#include <Servo.h>

// --- Pin Servomotori (modificabili a piacere) ---
const int PIN_SERVO_1   = ${cfg.pins.servo1};
const int PIN_SERVO_2   = ${cfg.pins.servo2};
const int PIN_SERVO_PEN = ${cfg.pins.servoPen};

Servo servo1;
Servo servo2;
Servo servoPen;

${buildCalAndEepromBlock(cfg)}

float curA1Deg = 90.0f;
float curA2Deg = 90.0f;
bool  curPenDown = false;

int degToUs(float deg) {
  if (deg < 0.0f) deg = 0.0f;
  if (deg > 180.0f) deg = 180.0f;
  return (int)(544.0f + (deg / 180.0f) * (2400.0f - 544.0f));
}

void writeServoDeg(Servo &s, float deg) {
  s.writeMicroseconds(degToUs(deg));
}

void setPen(bool down) {
  if (down == curPenDown) return;
  writeServoDeg(servoPen, down ? cal.penDown : cal.penUp);
  curPenDown = down;
  if (cal.penDelay > 0) delay(cal.penDelay);
}

void triggerEmergencyStop() {
  emergencyStopFlag = true;
  writeServoDeg(servoPen, cal.penUp);
  curPenDown = false;
}

void moveAxesTo(float targetTheta1, float targetTheta2, bool penDown, bool syncMove, int durationMs) {
  emergencyStopFlag = false;
  float targetA1 = applyCalibration(targetTheta1, cal.zero1, cal.offset1, cal.scale1, cal.dir1, cal.min1, cal.max1);
  float targetA2 = applyCalibration(targetTheta2, cal.zero2, cal.offset2, cal.scale2, cal.dir2, cal.min2, cal.max2);

  // Alza la penna PRIMA di muovere se si passa da GIU a SU
  if (!penDown && curPenDown) {
    setPen(false);
  }

  if (durationMs < 15) durationMs = 15;
  const int stepDelayMs = 12;
  int steps = durationMs / stepDelayMs;
  if (steps < 1) steps = 1;

  if (syncMove) {
    float startA1 = curA1Deg;
    float startA2 = curA2Deg;
    for (int i = 1; i <= steps; i++) {
      if (checkEmergencyStop()) { triggerEmergencyStop(); return; }
      float t = (float)i / (float)steps;
      curA1Deg = startA1 + (targetA1 - startA1) * t;
      curA2Deg = startA2 + (targetA2 - startA2) * t;
      writeServoDeg(servo1, curA1Deg);
      writeServoDeg(servo2, curA2Deg);
      delay(stepDelayMs);
    }
  } else {
    int halfSteps = steps / 2;
    if (halfSteps < 1) halfSteps = 1;

    float startA1 = curA1Deg;
    for (int i = 1; i <= halfSteps; i++) {
      if (checkEmergencyStop()) { triggerEmergencyStop(); return; }
      float t = (float)i / (float)halfSteps;
      curA1Deg = startA1 + (targetA1 - startA1) * t;
      writeServoDeg(servo1, curA1Deg);
      delay(stepDelayMs);
    }

    float startA2 = curA2Deg;
    for (int i = 1; i <= halfSteps; i++) {
      if (checkEmergencyStop()) { triggerEmergencyStop(); return; }
      float t = (float)i / (float)halfSteps;
      curA2Deg = startA2 + (targetA2 - startA2) * t;
      writeServoDeg(servo2, curA2Deg);
      delay(stepDelayMs);
    }
  }

  curA1Deg = targetA1;
  curA2Deg = targetA2;
  writeServoDeg(servo1, curA1Deg);
  writeServoDeg(servo2, curA2Deg);

  if (penDown && !curPenDown) {
    setPen(true);
  }
}

void initHardware() {
  servo1.attach(PIN_SERVO_1);
  servo2.attach(PIN_SERVO_2);
  servoPen.attach(PIN_SERVO_PEN);

  curA1Deg = applyCalibration(0.0f, cal.zero1, cal.offset1, cal.scale1, cal.dir1, cal.min1, cal.max1);
  curA2Deg = applyCalibration(0.0f, cal.zero2, cal.offset2, cal.scale2, cal.dir2, cal.min2, cal.max2);
  writeServoDeg(servoPen, cal.penUp);
  curPenDown = false;
  writeServoDeg(servo1, curA1Deg);
  writeServoDeg(servo2, curA2Deg);
  delay(250);
}`;
  }

  function buildStepperDriver(cfg) {
    const p = cfg.pins;
    const stepsPerRev = Math.max(10, Math.round(Number(cfg.stepsPerRev) || 200));
    return `// --- Pin Motori Stepper (STEP + DIR, compatibile A4988 / DRV8825 / CNC Shield) ---
const int PIN_STEP_1   = ${p.step1};
const int PIN_DIR_1    = ${p.dir1};
const int PIN_STEP_2   = ${p.step2};
const int PIN_DIR_2    = ${p.dir2};
const int PIN_STEP_PEN = ${p.stepPen};
const int PIN_DIR_PEN  = ${p.dirPen};
const int PIN_ENABLE   = 8;

const float STEPS_PER_REV = ${fmtFloat(stepsPerRev, 1)}f;

${buildCalAndEepromBlock(cfg)}

long curStep1   = 0;
long curStep2   = 0;
long curStepPen = 0;
bool curPenDown = false;

long degToSteps(float deg) {
  return lround((deg / 360.0f) * STEPS_PER_REV);
}

void pulsePin(int pin) {
  digitalWrite(pin, HIGH);
  delayMicroseconds(12);
  digitalWrite(pin, LOW);
}

void moveSingleStepper(int stepPin, int dirPin, long &curPos, long targetPos, int pulseDelayUs) {
  long diff = targetPos - curPos;
  if (diff == 0) return;
  int stepDir = diff > 0 ? 1 : -1;
  digitalWrite(dirPin, diff > 0 ? HIGH : LOW);
  long count = labs(diff);
  for (long i = 0; i < count; i++) {
    if (checkEmergencyStop()) return;
    pulsePin(stepPin);
    curPos += stepDir;
    delayMicroseconds(pulseDelayUs);
  }
}

void setPen(bool down) {
  if (down == curPenDown) return;
  long targetPen = lround(down ? cal.penDown : cal.penUp);
  bool prevFlag = emergencyStopFlag;
  emergencyStopFlag = false;
  moveSingleStepper(PIN_STEP_PEN, PIN_DIR_PEN, curStepPen, targetPen, 1200);
  emergencyStopFlag = prevFlag;
  curPenDown = down;
  if (cal.penDelay > 0) delay(cal.penDelay);
}

void triggerEmergencyStop() {
  emergencyStopFlag = true;
  if (curPenDown) setPen(false);
}

void moveAxesTo(float targetTheta1, float targetTheta2, bool penDown, bool syncMove, int durationMs) {
  emergencyStopFlag = false;
  float calDeg1 = applyCalibration(targetTheta1, cal.zero1, cal.offset1, cal.scale1, cal.dir1, cal.min1, cal.max1) - cal.zero1;
  float calDeg2 = applyCalibration(targetTheta2, cal.zero2, cal.offset2, cal.scale2, cal.dir2, cal.min2, cal.max2) - cal.zero2;

  long targetS1 = degToSteps(calDeg1);
  long targetS2 = degToSteps(calDeg2);

  if (!penDown && curPenDown) {
    setPen(false);
  }

  long d1 = targetS1 - curStep1;
  long d2 = targetS2 - curStep2;
  long ad1 = labs(d1);
  long ad2 = labs(d2);
  long maxSteps = ad1 > ad2 ? ad1 : ad2;

  int delayUs = 1500;
  if (maxSteps > 0 && durationMs > 0) {
    long calcUs = ((long)durationMs * 1000L) / maxSteps;
    if (calcUs < 600) calcUs = 600;
    if (calcUs > 8000) calcUs = 8000;
    delayUs = (int)calcUs;
  }

  if (syncMove) {
    int s1Dir = d1 >= 0 ? 1 : -1;
    int s2Dir = d2 >= 0 ? 1 : -1;
    digitalWrite(PIN_DIR_1, d1 >= 0 ? HIGH : LOW);
    digitalWrite(PIN_DIR_2, d2 >= 0 ? HIGH : LOW);

    if (ad1 >= ad2 && ad1 > 0) {
      long err = ad1 / 2;
      for (long i = 0; i < ad1; i++) {
        if (checkEmergencyStop()) { triggerEmergencyStop(); return; }
        pulsePin(PIN_STEP_1);
        curStep1 += s1Dir;
        err -= ad2;
        if (err < 0) {
          pulsePin(PIN_STEP_2);
          curStep2 += s2Dir;
          err += ad1;
        }
        delayMicroseconds(delayUs);
      }
    } else if (ad2 > 0) {
      long err = ad2 / 2;
      for (long i = 0; i < ad2; i++) {
        if (checkEmergencyStop()) { triggerEmergencyStop(); return; }
        pulsePin(PIN_STEP_2);
        curStep2 += s2Dir;
        err -= ad1;
        if (err < 0) {
          pulsePin(PIN_STEP_1);
          curStep1 += s1Dir;
          err += ad2;
        }
        delayMicroseconds(delayUs);
      }
    }
  } else {
    moveSingleStepper(PIN_STEP_1, PIN_DIR_1, curStep1, targetS1, delayUs);
    if (emergencyStopFlag) { triggerEmergencyStop(); return; }
    moveSingleStepper(PIN_STEP_2, PIN_DIR_2, curStep2, targetS2, delayUs);
    if (emergencyStopFlag) { triggerEmergencyStop(); return; }
  }

  if (penDown && !curPenDown) {
    setPen(true);
  }
}

void initHardware() {
  pinMode(PIN_STEP_1, OUTPUT);
  pinMode(PIN_DIR_1, OUTPUT);
  pinMode(PIN_STEP_2, OUTPUT);
  pinMode(PIN_DIR_2, OUTPUT);
  pinMode(PIN_STEP_PEN, OUTPUT);
  pinMode(PIN_DIR_PEN, OUTPUT);
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, LOW);

  curStep1 = 0;
  curStep2 = 0;
  curStepPen = lround(cal.penUp);
  curPenDown = false;
  delay(200);
}`;
  }

  function buildLiveUsbLoop() {
    return `
String rxLine = "";

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "!" || line == "STOP") {
    triggerEmergencyStop();
    Serial.println("OK STOP");
    return;
  }

  if (line == "PING") {
    Serial.println("PONG");
    return;
  }

  if (line == "HOME") {
    moveAxesTo(0.0f, 0.0f, false, defaultSyncMove, 700);
    Serial.println(emergencyStopFlag ? "OK STOP" : "OK HOME");
    return;
  }

  if (line == "SAVE_CAL") {
    saveCalibrationToEeprom();
    Serial.println("OK SAVE_CAL");
    return;
  }

  if (line == "RESET_CAL") {
    resetCalibrationEeprom();
    Serial.println("OK RESET_CAL");
    return;
  }

  if (line.startsWith("PEN ")) {
    int p = line.substring(4).toInt();
    setPen(p != 0);
    Serial.println("OK PEN");
    return;
  }

  // Formato: MOVE <theta1> <theta2> <pen 0|1> <sync 0|1> <durationMs>
  if (line.startsWith("MOVE ")) {
    float t1 = 0.0f, t2 = 0.0f;
    int pen = 0, sync = defaultSyncMove ? 1 : 0, dur = 600;
    char buf[96];
    line.toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, " ");
    tok = strtok(NULL, " "); if (tok) t1   = atof(tok);
    tok = strtok(NULL, " "); if (tok) t2   = atof(tok);
    tok = strtok(NULL, " "); if (tok) pen  = atoi(tok);
    tok = strtok(NULL, " "); if (tok) sync = atoi(tok);
    tok = strtok(NULL, " "); if (tok) dur  = atoi(tok);

    moveAxesTo(t1, t2, pen != 0, sync != 0, dur);
    Serial.println(emergencyStopFlag ? "OK STOP" : "OK");
    return;
  }

  // Formato: CAL z1 o1 s1 d1 min1 max1 z2 o2 s2 d2 min2 max2 penUp penDown penDelay
  if (line.startsWith("CAL ")) {
    char buf[160];
    line.toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, " ");
    float vals[15];
    int count = 0;
    while ((tok = strtok(NULL, " ")) != NULL && count < 15) {
      vals[count++] = atof(tok);
    }
    if (count == 15) {
      cal.zero1    = vals[0];
      cal.offset1  = vals[1];
      cal.scale1   = vals[2];
      cal.dir1     = vals[3] < 0 ? -1 : 1;
      cal.min1     = vals[4];
      cal.max1     = vals[5];
      cal.zero2    = vals[6];
      cal.offset2  = vals[7];
      cal.scale2   = vals[8];
      cal.dir2     = vals[9] < 0 ? -1 : 1;
      cal.min2     = vals[10];
      cal.max2     = vals[11];
      cal.penUp    = vals[12];
      cal.penDown  = vals[13];
      cal.penDelay = (int16_t)vals[14];
      Serial.println("OK CAL");
    } else {
      Serial.println("ERR CAL");
    }
    return;
  }

  Serial.println("ERR UNKNOWN");
}

void setup() {
  Serial.begin(115200);
  loadCalibrationFromEeprom();
  initHardware();
  Serial.println("READY ROBOTARM 2DOF+Z v3.0");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '!') {
      triggerEmergencyStop();
      rxLine = "";
      Serial.println("OK STOP");
      continue;
    }
    if (c == '\\n' || c == '\\r') {
      if (rxLine.length() > 0) {
        handleCommand(rxLine);
        rxLine = "";
      }
    } else if (rxLine.length() < 150) {
      rxLine += c;
    }
  }
}
`;
  }

  function buildStandaloneLoop(cfg, points) {
    const safePoints = points.length > 0
      ? points
      : [{ theta1: 35, theta2: 45, pen: 1, xT: 18.99, yT: 26.24, durMs: cfg.stepMs }];

    // Compattiamo i gradi in centesimi di grado (int16_t) in PROGMEM (solo 5 byte/punto!)
    const rows = safePoints
      .map((pt, idx) => {
        const t1c = Math.round(pt.theta1 * 100);
        const t2c = Math.round(pt.theta2 * 100);
        const dur = Math.max(40, Math.round(pt.durMs || cfg.stepMs || 650));
        return `  { ${t1c}, ${t2c}, ${pt.pen ? 1 : 0}, ${dur} }${idx < safePoints.length - 1 ? ',' : ''} // #${idx + 1}: t1=${fmtFloat(pt.theta1, 1)}°, t2=${fmtFloat(pt.theta2, 1)}°, ${pt.pen ? 'GIU' : 'SU'}`;
      })
      .join('\n');

    return `
#include <avr/pgmspace.h>

struct Waypoint {
  int16_t theta1_cdeg; // centesimi di grado
  int16_t theta2_cdeg; // centesimi di grado
  uint8_t penDown;
  uint16_t durationMs;
};

const int NUM_POINTS = ${safePoints.length};

// Salvato in memoria Flash (PROGMEM) per non occupare la RAM di Arduino Uno
const Waypoint TRAJECTORY[NUM_POINTS] PROGMEM = {
${rows}
};

void setup() {
  Serial.begin(115200);
  loadCalibrationFromEeprom();
  initHardware();
  Serial.println("Avvio traiettoria stand-alone...");
  delay(1000);

  for (int i = 0; i < NUM_POINTS; i++) {
    Waypoint wp;
    memcpy_P(&wp, &TRAJECTORY[i], sizeof(Waypoint));
    moveAxesTo(
      wp.theta1_cdeg / 100.0f,
      wp.theta2_cdeg / 100.0f,
      wp.penDown != 0,
      defaultSyncMove,
      wp.durationMs
    );
    if (emergencyStopFlag) break;
  }

  setPen(false);
  moveAxesTo(0.0f, 0.0f, false, defaultSyncMove, 800);
  Serial.println("Traiettoria completata!");
}

void loop() {
  // Premi RESET su Arduino per rieseguire il disegno.
}
`;
  }

  function generateArduinoSketch(cfg, trajectory, standalone) {
    const header = buildHeaderComment(cfg, standalone, trajectory.length);
    const driver = cfg.motorType === 'stepper'
      ? buildStepperDriver(cfg)
      : buildServoDriver(cfg);
    const body = standalone
      ? buildStandaloneLoop(cfg, trajectory)
      : buildLiveUsbLoop();

    return `${header}\n\n${driver}\n${body}`;
  }

  global.ArduinoGenerator = {
    generateArduinoSketch
  };
})(window);
