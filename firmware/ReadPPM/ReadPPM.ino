#include "FlyskyPPM.h"
#include <Arduino.h>
#include <math.h>

// ============================================================
// Declaraciones adelantadas (IDE Arduino)
// ============================================================

enum Dir { DIR_NEUTRAL=0, DIR_FORWARD=1, DIR_BACKWARD=-1 };
enum RunState { STOPPED, KICKING, RUNNING, REVERSING_DECEL, REVERSING_COAST, REVERSING_SETTLE, REVERSING_SOFTSTART };
void signedPwmToDirMag(float signedPWM, Dir &d, int &mag);

// ============================================================
// Pines (Arduino UNO) — 4 motores: UR, UL, LR, LL
// ============================================================
#define PWM_UR 3
#define DIR_UR 8
#define PWM_UL 5
#define DIR_UL 10
#define PWM_LR 6
#define DIR_LR 11
#define PWM_LL 9
#define DIR_LL 12

// Polaridad del driver
const bool FORWARD_LEVEL  = LOW;
const bool BACKWARD_LEVEL = !FORWARD_LEVEL;

// ============================================================
// Parámetros globales (tuning)
// ============================================================
int   maxPWM            = 220;

int   throttleMaxPWM    = 220;  // componente avance/retroceso
int   turnMaxPWM        = 100;  // componente giro

int   deadzone          = 50;
int   minRunPWM         = 40;

int   kickPWM           = 140;
int   kickDurationMs    = 120;
int   retriggerDelayMs  = 300;

float tauAccelMs        = 180.0f;
float tauDecelMs        = 320.0f;

int   stickQuietBand    = 6;
int   keepBandPWM       = 2;

int   coastMs           = 80;
int   dirSettleMs       = 80;
int   softStartMs       = 200;

int   risePerStepMax    = 6;
int   fallPerStepMax    = 10;

const int center = 500;

// ============================================================
// Helpers
// ============================================================
static inline int clampi(int v, int lo, int hi){ if(v<lo) return lo; if(v>hi) return hi; return v; }

static inline float alphaFromTau(float dtMs, float tauMs) {
  if (tauMs <= 1.0f) return 1.0f;
  double a = 1.0 - exp(-((double)dtMs / (double)tauMs));
  if (a < 0.0) a = 0.0; if (a > 1.0) a = 1.0;
  return (float)a;
}

// Convierte lectura (0..1000) a [-1..+1] con zona muerta
static inline float mapStickToSigned01(int ch, int lower, int upper) {
  if (ch <= lower) { // lado bajo → negativo
    float num=(float)(lower - ch), den=(float)lower; if(den<1)den=1;
    float v=num/den; if(v>1)v=1; return -v;
  }
  if (ch >= upper) { // lado alto → positivo
    float num=(float)(ch - upper), den=(float)(1000 - upper); if(den<1)den=1;
    float v=num/den; if(v>1)v=1; return +v;
  }
  return 0.0f;
}

// ============================================================
// Estructura Motor (máquina de estados segura)
// ============================================================
struct Motor {
  const char* name;
  uint8_t pwmPin;
  uint8_t dirPin;
  bool invertForward;

  Motor(const char* n, uint8_t pwm, uint8_t dir, bool inv=false)
  : name(n), pwmPin(pwm), dirPin(dir), invertForward(inv) {}

  RunState state = STOPPED;
  Dir currentDir = DIR_NEUTRAL;
  int pwmOut = 0;

  unsigned long lastStopMs   = 0;
  unsigned long phaseStartMs = 0;
  unsigned long kickStartMs  = 0;

  void begin() {
    pinMode(pwmPin, OUTPUT);
    pinMode(dirPin, OUTPUT);
    analogWrite(pwmPin, 0);
    digitalWrite(dirPin, FORWARD_LEVEL);
  }

  void writeDirection(Dir d) {
    bool fwd = FORWARD_LEVEL;
    bool bwd = BACKWARD_LEVEL;
    if (invertForward) { fwd = BACKWARD_LEVEL; bwd = FORWARD_LEVEL; }
    if (d == DIR_FORWARD) digitalWrite(dirPin, fwd);
    else if (d == DIR_BACKWARD) digitalWrite(dirPin, bwd);
  }

  void writePwm(int val) {
    if (val < 0) val = 0;
    if (val > maxPWM) val = maxPWM;
    analogWrite(pwmPin, val);
  }

  int softStartTarget(unsigned long now, unsigned long startMs, int target) {
    unsigned long dt = now - startMs;
    if (dt >= (unsigned long)softStartMs) return target;
    long val = (long)target * (long)dt / (long)softStartMs;
    return (int)val;
  }

  void update(Dir desiredDir, int desiredMag, float dtMs) {
    if (dtMs < 1.0f) dtMs = 1.0f;
    unsigned long now = millis();

    switch (state) {
      case STOPPED:
        pwmOut = 0; writePwm(0);
        if (desiredDir != DIR_NEUTRAL && (long)(now - lastStopMs) >= retriggerDelayMs) {
          writeDirection(desiredDir);
          currentDir = desiredDir;
          state = KICKING;
          kickStartMs = now;
          writePwm(clampi(kickPWM, 0, maxPWM));
        }
        break;

      case KICKING:
        if (desiredDir == DIR_NEUTRAL || desiredMag == 0) {
          state = STOPPED; lastStopMs = now; writePwm(0); break;
        }
        if ((long)(now - kickStartMs) >= kickDurationMs) {
          state = RUNNING;
          if (desiredMag < minRunPWM) desiredMag = minRunPWM;
        } else {
          writePwm(clampi(kickPWM, 0, maxPWM));
        }
        break;

      case RUNNING:
        if (desiredDir == DIR_NEUTRAL || desiredMag == 0) {
          state = STOPPED; lastStopMs = now; writePwm(0); break;
        }
        if (desiredDir != currentDir && pwmOut > 0) {
          state = REVERSING_DECEL;
          phaseStartMs = now;
          break;
        }
        {
          float alpha = (desiredMag > pwmOut) ? alphaFromTau(dtMs, tauAccelMs)
                                              : alphaFromTau(dtMs, tauDecelMs);
          int next = (int)((float)pwmOut + alpha * ((float)desiredMag - (float)pwmOut) + 0.5f);
          int delta = next - pwmOut;
          if (delta > 0) delta = min(delta, risePerStepMax);
          else           delta = max(delta, -fallPerStepMax);
          pwmOut += delta;
          pwmOut = clampi(pwmOut, 0, maxPWM);
          writePwm(pwmOut);
        }
        break;

      case REVERSING_DECEL: {
        float alpha = alphaFromTau(dtMs, tauDecelMs);
        int next = (int)((float)pwmOut + alpha * (0.0f - (float)pwmOut) + 0.5f);
        int delta = next - pwmOut;
        delta = max(delta, -fallPerStepMax);
        pwmOut += delta;
        if (pwmOut < 0) pwmOut = 0;
        writePwm(pwmOut);
        if (pwmOut == 0) { state = REVERSING_COAST; phaseStartMs = now; }
      } break;

      case REVERSING_COAST:
        writePwm(0);
        if ((long)(now - phaseStartMs) >= coastMs) {
          writeDirection(desiredDir);
          currentDir = desiredDir;
          state = REVERSING_SETTLE; phaseStartMs = now;
        }
        break;

      case REVERSING_SETTLE:
        writePwm(0);
        if ((long)(now - phaseStartMs) >= dirSettleMs) {
          state = REVERSING_SOFTSTART; phaseStartMs = now;
        }
        break;

      case REVERSING_SOFTSTART: {
        if (desiredDir == DIR_NEUTRAL || desiredMag == 0) {
          state = STOPPED; lastStopMs = now; writePwm(0); break;
        }
        int target = clampi(desiredMag, 0, maxPWM);
        int ramp   = softStartTarget(now, phaseStartMs, target);
        int delta = ramp - pwmOut;
        if (delta > 0) delta = min(delta, risePerStepMax);
        else           delta = max(delta, -fallPerStepMax);
        pwmOut += delta;
        pwmOut = clampi(pwmOut, 0, maxPWM);
        writePwm(pwmOut);
        if ((long)(now - phaseStartMs) >= softStartMs || pwmOut >= target) state = RUNNING;
      } break;
    }
  }
};

// ============================================================
// Instancias de motores
// ============================================================
Motor mUR("UR", PWM_UR, DIR_UR, false);
Motor mUL("UL", PWM_UL, DIR_UL, false);
Motor mLR("LR", PWM_LR, DIR_LR, false);
Motor mLL("LL", PWM_LL, DIR_LL, false);

unsigned long lastLoopMs = 0;
int lastCh2 = center, lastCh4 = center;  // solo CH2 (throttle) y CH4 (steering)

// ============================================================
// Convierte PWM con signo a (dirección, magnitud)
// ============================================================
void signedPwmToDirMag(float signedPWM, Dir &d, int &mag) {
  if (fabs(signedPWM) < 0.5f) { d = DIR_NEUTRAL; mag = 0; return; }
  d = (signedPWM > 0.0f) ? DIR_FORWARD : DIR_BACKWARD;
  int m = (int)(fabs(signedPWM) + 0.5f);
  m = clampi(m, 0, maxPWM);
  if (m > 0 && m < minRunPWM) m = minRunPWM;
  mag = m;
}

// ============================================================
// Setup y Loop
// ============================================================
void setup() {
  Serial.begin(115200);
  initPPM();
  mUR.begin(); mUL.begin(); mLR.begin(); mLL.begin();
  lastLoopMs = millis();
}

void loop() {
  readPPM();
  unsigned long now = millis();
  float dt = (float)(now - lastLoopMs);
  if (dt < 1.0f) dt = 1.0f;
  lastLoopMs = now;

  // --- Leer canales utilizados ---
  int ch2 = getChannel(2);   // avance/retroceso
  int ch4 = getChannel(4);   // dirección (única fuente)

  // --- Zona quieta para estabilidad ---
  if (abs(ch2 - lastCh2) <= stickQuietBand) ch2 = lastCh2;
  if (abs(ch4 - lastCh4) <= stickQuietBand) ch4 = lastCh4;
  lastCh2 = ch2; lastCh4 = ch4;

  int lower = center - deadzone, upper = center + deadzone;

  // --- CH2 → v en [-1..+1] (adelante/atrás) ---
  float v = 0.0f;
  if (ch2 <= lower) { float num=(float)(lower - ch2), den=(float)lower; if(den<1)den=1; v = num/den; if(v>1)v=1; }
  else if (ch2 >= upper) { float num=(float)(ch2 - upper), den=(float)(1000 - upper); if(den<1)den=1; float b=num/den; if(b>1)b=1; v=-b; }

  // --- CH4 → w en [-1..+1] (giro) ---
  float w = -mapStickToSigned01(ch4, lower, upper);

  // --- Mezcla diferencial por lado ---
  float leftSigned  =  v * (float)throttleMaxPWM - w * (float)turnMaxPWM;
  float rightSigned =  v * (float)throttleMaxPWM + w * (float)turnMaxPWM;

  leftSigned  = constrain(leftSigned,  -(float)maxPWM, (float)maxPWM);
  rightSigned = constrain(rightSigned, -(float)maxPWM, (float)maxPWM);

  // Convertir a (dir, magnitud)
  Dir dirL, dirR; int magL, magR;
  signedPwmToDirMag(leftSigned,  dirL, magL);
  signedPwmToDirMag(rightSigned, dirR, magR);

  // --- Actualizar motores ---
  mUL.update(dirL, magL, dt);
  mLL.update(dirL, magL, dt);
  mUR.update(dirR, magR, dt);
  mLR.update(dirR, magR, dt);

  // --- Telemetría JSON ---
  Serial.print("TEL: ");
  Serial.print("{\"ch2\":");  Serial.print(ch2);
  Serial.print(",\"ch4\":");  Serial.print(ch4);
  Serial.print(",\"v\":");    Serial.print(v, 3);
  Serial.print(",\"w\":");    Serial.print(w, 3);
  Serial.print(",\"lspwm\":");Serial.print(leftSigned, 1);
  Serial.print(",\"rspwm\":");Serial.print(rightSigned, 1);
  Serial.print(",\"ldir\":\""); Serial.print(dirL==DIR_FORWARD?'F':(dirL==DIR_BACKWARD?'B':'N')); Serial.print("\"");
  Serial.print(",\"lmag\":");  Serial.print(magL);
  Serial.print(",\"rdir\":\""); Serial.print(dirR==DIR_FORWARD?'F':(dirR==DIR_BACKWARD?'B':'N')); Serial.print("\"");
  Serial.print(",\"rmag\":");  Serial.print(magR);
  Serial.print(",\"ul\":");    Serial.print(mUL.pwmOut);
  Serial.print(",\"ll\":");    Serial.print(mLL.pwmOut);
  Serial.print(",\"ur\":");    Serial.print(mUR.pwmOut);
  Serial.print(",\"lr\":");    Serial.print(mLR.pwmOut);
  Serial.println("}");

  delay(20);
}
