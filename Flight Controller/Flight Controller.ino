#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

// [FIX] Forward declaration — fixes Arduino IDE prototype ordering
struct ControlData;

// ==========================================
// 1. تعريفات المنافذ والثوابت
// ==========================================
#define RXD2 18
#define TXD2 17
#define LED_PIN 2

#define MPU_ADDR 0x68
#define MAG_ADDR 0x1E

#define SDA_PIN  9
#define SCL_PIN  8

#define PIN_MOTOR_M1  13  // FR
#define PIN_MOTOR_M2  10   // RR
#define PIN_MOTOR_M3  47   // RL
#define PIN_MOTOR_M4  4   // FL
const int MOTOR_PIN[4] = {PIN_MOTOR_M1, PIN_MOTOR_M2, PIN_MOTOR_M3, PIN_MOTOR_M4};
const int MOTOR_CHAN[4] = {0, 1, 2, 3};

#define PWM_FREQ          50
#define PWM_RES           14
#define STOP_THRESHOLD    1050
#define STOP_PWM          1000
#define KEEP_ALIVE_INTERVAL_MS  2500
#define KEEP_ALIVE_PULSE_MS     100
#define KEEP_ALIVE_PWM          1020

uint32_t toDuty(int us) {
  return ((uint32_t)us * 16383UL) / 20000UL;
}

constexpr bool motorPinAllowed(int p) {
  return p >= 0 && p <= 48 && !(p == 0 || p == 3 || p == 45 || p == 46 ||
                                p == 19 || p == 20 || p == 43 || p == 44 ||
                                (p >= 22 && p <= 25) || (p >= 26 && p <= 37));
}
static_assert(motorPinAllowed(PIN_MOTOR_M1) && motorPinAllowed(PIN_MOTOR_M2) && motorPinAllowed(PIN_MOTOR_M3) && motorPinAllowed(PIN_MOTOR_M4), "motor pin reserved");
static_assert(PIN_MOTOR_M1 != PIN_MOTOR_M2 && PIN_MOTOR_M1 != PIN_MOTOR_M3 && PIN_MOTOR_M1 != PIN_MOTOR_M4 &&
              PIN_MOTOR_M2 != PIN_MOTOR_M3 && PIN_MOTOR_M2 != PIN_MOTOR_M4 && PIN_MOTOR_M3 != PIN_MOTOR_M4, "motor pins unique");
#define V2_NOT_MOTOR(p) (PIN_MOTOR_M1 != (p) && PIN_MOTOR_M2 != (p) && PIN_MOTOR_M3 != (p) && PIN_MOTOR_M4 != (p))
static_assert(V2_NOT_MOTOR(SDA_PIN) && V2_NOT_MOTOR(SCL_PIN) && V2_NOT_MOTOR(RXD2) && V2_NOT_MOTOR(TXD2) && V2_NOT_MOTOR(LED_PIN), "motor pin collides");
static_assert(SDA_PIN != SCL_PIN && RXD2 != TXD2 && SDA_PIN != RXD2 && SDA_PIN != TXD2 && SCL_PIN != RXD2 && SCL_PIN != TXD2 &&
              LED_PIN != SDA_PIN && LED_PIN != SCL_PIN && LED_PIN != RXD2 && LED_PIN != TXD2, "peripheral pin collision");

const float LOOP_FREQ = 400.0f;
const float DT = 1.0f / LOOP_FREQ;
const float GRAVITY = 9.81f;
const int IDLE_PWM = 1070;

static const float C_CB[3][3] = { {1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, -1.0f} };
#define YAW_MIX_SIGN (1.0f)

#ifndef ACCEL_R_MUL_GROUND
#define ACCEL_R_MUL_GROUND 1.0f
#endif
#ifndef ACCEL_R_MUL_FLIGHT
#define ACCEL_R_MUL_FLIGHT 40.0f
#endif
#ifndef TRIM_KI
#define TRIM_KI 0.05f
#endif
#ifndef TRIM_I_CLAMP
#define TRIM_I_CLAMP 0.03f
#endif
#ifndef TRIM_ERR_GATE_RAD
#define TRIM_ERR_GATE_RAD (2.0f * 0.0174533f)
#endif
#ifndef TRIM_RATE_GATE_RAD_S
#define TRIM_RATE_GATE_RAD_S (20.0f * 0.0174533f)
#endif
#ifndef TRIM_ARM_HOLDOFF_MS
#define TRIM_ARM_HOLDOFF_MS 1000
#endif
#ifndef MPC_PROFILE
#define MPC_PROFILE 1
#endif
#if MPC_PROFILE == 0
  #ifndef MPC_Q_ANGLE
  #define MPC_Q_ANGLE 5.7389f
  #endif
  #ifndef MPC_Q_RATE
  #define MPC_Q_RATE  0.03618f
  #endif
#else
  #ifndef MPC_Q_ANGLE
  #define MPC_Q_ANGLE 22.5f
  #endif
  #ifndef MPC_Q_RATE
  #define MPC_Q_RATE  0.08f
  #endif
#endif
#ifndef MPC_Q_YAW_RATE
#define MPC_Q_YAW_RATE 0.1479f
#endif
#ifndef MPC_R_U
#define MPC_R_U 1.0f
#endif
#ifndef MPC_LR_XY
#define MPC_LR_XY 0.95f
#endif
#ifndef MPC_LR_Z
#define MPC_LR_Z 0.95f
#endif
#ifndef MPC_ITERATIONS
#define MPC_ITERATIONS 2
#endif
#ifndef MPC_NP
#define MPC_NP 10
#endif
#ifndef MPC_PRED_DT
#define MPC_PRED_DT 0.0025f
#endif
#ifndef MPC_YAW_HEADING_P
#define MPC_YAW_HEADING_P 2.0f
#endif

struct AngleTrim {
  float I = 0.0f;
  void reset() { I = 0.0f; }
  void update(float err, float rate, float dt) {
    if (fabsf(err) <= TRIM_ERR_GATE_RAD && fabsf(rate) < TRIM_RATE_GATE_RAD_S)
      I = constrain(I + TRIM_KI * err * dt, -TRIM_I_CLAMP, TRIM_I_CLAMP);
  }
};

Preferences magPrefs;
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

// [DBG] CONFIG
#define DBG_ENABLED 1
#define DBG_PERIOD_MS 100

struct BiquadFilter {
  float b0, b1, b2, a1, a2;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  void init(float cutoffFreq, float sampleFreq) {
    float omega = 2.0f * PI * cutoffFreq / sampleFreq;
    float sn = sinf(omega), cs = cosf(omega);
    float alpha = sn / (2.0f * 0.7071f);
    float a0 = 1.0f + alpha;
    b0 = ((1.0f - cs) / 2.0f) / a0;
    b1 = (1.0f - cs) / a0;
    b2 = ((1.0f - cs) / 2.0f) / a0;
    a1 = (-2.0f * cs) / a0;
    a2 = (1.0f - alpha) / a0;
  }
  float apply(float x) {
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x;
    y2 = y1; y1 = y;
    return y;
  }
};

BiquadFilter gyroFilterX, gyroFilterY, gyroFilterZ;
BiquadFilter accelFilterX, accelFilterY, accelFilterZ;

struct AttitudeEKF7 {
  float x[7];
  float P[7][7];
  const float sigma_g_sq  = 1.0e-4f;
  const float sigma_bg_sq = 1.0e-7f;
  float magRefX = 1.0f, magRefZ = 0.0f, refMagNorm = 0.0f;
  bool magRefLocked = false;
  uint16_t accelRejectCount = 0, magRejectCount = 0;
  float accelRMul = ACCEL_R_MUL_GROUND;

  void setFlightAccelWeighting(bool inFlight) {
    float m = inFlight ? ACCEL_R_MUL_FLIGHT : ACCEL_R_MUL_GROUND;
    accelRMul = constrain(m, 1.0f, 100.0f);
  }
  void init() {
    memset(x, 0, sizeof(x)); x[0] = 1.0f;
    memset(P, 0, sizeof(P));
    for (int i = 0; i < 4; i++) P[i][i] = 0.01f;
    for (int i = 4; i < 7; i++) P[i][i] = 0.0005f;
    magRefLocked = false; magRefX = 1.0f; magRefZ = 0.0f; refMagNorm = 0.0f;
    accelRejectCount = 0; magRejectCount = 0;
  }
  bool isStateValid() const {
    for (int i = 0; i < 4; i++) if (!isfinite(x[i])) return false;
    float normSq = x[0]*x[0] + x[1]*x[1] + x[2]*x[2] + x[3]*x[3];
    if (normSq < 0.5f || normSq > 1.5f) return false;
    for (int i = 4; i < 7; i++) {
      if (!isfinite(x[i])) return false;
      if (fabsf(x[i]) > 1.0f) return false;
    }
    for (int i = 0; i < 7; i++) if (!isfinite(P[i][i]) || P[i][i] < 0.0f) return false;
    for (int i = 0; i < 7; i++) for (int j = i + 1; j < 7; j++) {
      if (!isfinite(P[i][j])) return false;
      float scale = 1.0f + fabsf(P[i][i]) + fabsf(P[j][j]);
      if (fabsf(P[i][j] - P[j][i]) > 0.01f * scale) return false;
    }
    if (magRefLocked) {
      if (!isfinite(magRefX) || !isfinite(magRefZ) || !isfinite(refMagNorm)) return false;
      if (refMagNorm < 1.0f || refMagNorm > 1000.0f) return false;
    }
    return true;
  }
  void normalizeQuatWithFullCovariance() {
    float q0 = x[0], q1 = x[1], q2 = x[2], q3 = x[3];
    float normSq = (q0*q0) + (q1*q1) + (q2*q2) + (q3*q3);
    float norm = sqrtf(normSq);
    if (norm < 1e-6f) return;
    float invNorm = 1.0f / norm;
    x[0] *= invNorm; x[1] *= invNorm; x[2] *= invNorm; x[3] *= invNorm;
    float J_full[7][7]; memset(J_full, 0, sizeof(J_full));
    float q[4] = {q0, q1, q2, q3};
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++)
      J_full[i][j] = (((i == j) ? 1.0f : 0.0f) - ((q[i] * q[j]) / normSq)) * invNorm;
    J_full[4][4] = 1.0f; J_full[5][5] = 1.0f; J_full[6][6] = 1.0f;
    float JP[7][7];
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += J_full[i][k] * P[k][j];
      JP[i][j] = sum;
    }
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += JP[i][k] * J_full[j][k];
      P[i][j] = sum;
    }
  }
  bool invert3x3(const float A[3][3], float Ainv[3][3]) {
    float det = A[0][0]*(A[1][1]*A[2][2] - A[1][2]*A[2][1]) -
                A[0][1]*(A[1][0]*A[2][2] - A[1][2]*A[2][0]) +
                A[0][2]*(A[1][0]*A[2][1] - A[1][1]*A[2][0]);
    if (fabsf(det) < 1e-10f) return false;
    float invDet = 1.0f / det;
    Ainv[0][0] =  (A[1][1]*A[2][2] - A[1][2]*A[2][1]) * invDet;
    Ainv[0][1] = -(A[0][1]*A[2][2] - A[0][2]*A[2][1]) * invDet;
    Ainv[0][2] =  (A[0][1]*A[1][2] - A[0][2]*A[1][1]) * invDet;
    Ainv[1][0] = -(A[1][0]*A[2][2] - A[1][2]*A[2][0]) * invDet;
    Ainv[1][1] =  (A[0][0]*A[2][2] - A[0][2]*A[2][0]) * invDet;
    Ainv[1][2] = -(A[0][0]*A[1][2] - A[0][2]*A[1][0]) * invDet;
    Ainv[2][0] =  (A[1][0]*A[2][1] - A[1][1]*A[2][0]) * invDet;
    Ainv[2][1] = -(A[0][0]*A[2][1] - A[0][1]*A[2][0]) * invDet;
    Ainv[2][2] =  (A[0][0]*A[1][1] - A[0][1]*A[1][0]) * invDet;
    return true;
  }
  void predict(float gx, float gy, float gz, float dt) {
    float wx = gx - x[4], wy = gy - x[5], wz = gz - x[6];
    float q0 = x[0], q1 = x[1], q2 = x[2], q3 = x[3];
    float halfDt = 0.5f * dt;
    x[0] = q0 + halfDt*(-q1*wx - q2*wy - q3*wz);
    x[1] = q1 + halfDt*( q0*wx - q3*wy + q2*wz);
    x[2] = q2 + halfDt*( q3*wx + q0*wy - q1*wz);
    x[3] = q3 + halfDt*(-q2*wx + q1*wy + q0*wz);
    float F[7][7]; memset(F, 0, sizeof(F));
    for (int i = 0; i < 7; i++) F[i][i] = 1.0f;
    F[0][1] = -halfDt*wx; F[0][2] = -halfDt*wy; F[0][3] = -halfDt*wz;
    F[1][0] =  halfDt*wx; F[1][2] =  halfDt*wz; F[1][3] = -halfDt*wy;
    F[2][0] =  halfDt*wy; F[2][1] = -halfDt*wz; F[2][3] =  halfDt*wx;
    F[3][0] =  halfDt*wz; F[3][1] =  halfDt*wy; F[3][2] = -halfDt*wx;
    F[0][4] =  halfDt*q1; F[0][5] =  halfDt*q2; F[0][6] =  halfDt*q3;
    F[1][4] = -halfDt*q0; F[1][5] =  halfDt*q3; F[1][6] = -halfDt*q2;
    F[2][4] = -halfDt*q3; F[2][5] = -halfDt*q0; F[2][6] =  halfDt*q1;
    F[3][4] =  halfDt*q2; F[3][5] = -halfDt*q1; F[3][6] = -halfDt*q0;
    float W[4][3] = {
      {-0.5f*q1, -0.5f*q2, -0.5f*q3}, { 0.5f*q0, -0.5f*q3,  0.5f*q2},
      { 0.5f*q3,  0.5f*q0, -0.5f*q1}, {-0.5f*q2,  0.5f*q1,  0.5f*q0}
    };
    float Qd[7][7]; memset(Qd, 0, sizeof(Qd));
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++)
      Qd[i][j] = ((W[i][0]*W[j][0]) + (W[i][1]*W[j][1]) + (W[i][2]*W[j][2])) * sigma_g_sq * dt;
    Qd[4][4] = sigma_bg_sq*dt; Qd[5][5] = sigma_bg_sq*dt; Qd[6][6] = sigma_bg_sq*dt;
    float FP[7][7];
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += F[i][k]*P[k][j];
      FP[i][j] = sum;
    }
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += FP[i][k]*F[j][k];
      P[i][j] = sum + Qd[i][j];
    }
    normalizeQuatWithFullCovariance();
  }
  bool applyMeasurementUpdateJoseph(const float y[3], const float H[3][7], float R_var, float nisThreshold, bool forceAccept) {
    float HP[3][7];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += H[i][k]*P[k][j];
      HP[i][j] = sum;
    }
    float S[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += HP[i][k]*H[j][k];
      S[i][j] = sum + ((i == j) ? R_var : 0.0f);
    }
    float Sinv[3][3];
    if (!invert3x3(S, Sinv)) return false;
    if (!forceAccept) {
      float nis = 0.0f;
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
        nis += y[i] * Sinv[i][j] * y[j];
      if (nis > nisThreshold) return false;
    }
    float PHT[7][3];
    for (int i = 0; i < 7; i++) for (int j = 0; j < 3; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += P[i][k]*H[j][k];
      PHT[i][j] = sum;
    }
    float K[7][3];
    for (int i = 0; i < 7; i++) for (int j = 0; j < 3; j++)
      K[i][j] = (PHT[i][0]*Sinv[0][j]) + (PHT[i][1]*Sinv[1][j]) + (PHT[i][2]*Sinv[2][j]);
    for (int i = 0; i < 7; i++)
      x[i] += (K[i][0]*y[0]) + (K[i][1]*y[1]) + (K[i][2]*y[2]);
    float I_KH[7][7];
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float kh = (K[i][0]*H[0][j]) + (K[i][1]*H[1][j]) + (K[i][2]*H[2][j]);
      I_KH[i][j] = ((i == j) ? 1.0f : 0.0f) - kh;
    }
    float IKH_P[7][7];
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += I_KH[i][k]*P[k][j];
      IKH_P[i][j] = sum;
    }
    for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 7; k++) sum += IKH_P[i][k]*I_KH[j][k];
      float krkt = ((K[i][0]*K[j][0]) + (K[i][1]*K[j][1]) + (K[i][2]*K[j][2])) * R_var;
      P[i][j] = sum + krkt;
    }
    normalizeQuatWithFullCovariance();
    return true;
  }
  void updateAccel(float ax, float ay, float az) {
    float norm = sqrtf((ax*ax) + (ay*ay) + (az*az));
    if (norm < 1.0f) return;
    float accelDiff = fabsf(norm - GRAVITY);
    if (accelDiff > 2.5f && accelRejectCount < 50) { accelRejectCount++; return; }
    bool forceAccept = (accelRejectCount >= 50);
    float R_acc = (0.04f + (accelDiff*accelDiff)*0.4f + (forceAccept ? 1.5f : 0.0f)) * accelRMul;
    float zx = ax/norm, zy = ay/norm, zz = az/norm;
    float q0 = x[0], q1 = x[1], q2 = x[2], q3 = x[3];
    float hx = 2.0f*((q1*q3) - (q0*q2));
    float hy = 2.0f*((q2*q3) + (q0*q1));
    float hz = 1.0f - 2.0f*((q1*q1) + (q2*q2));
    float y[3] = {zx - hx, zy - hy, zz - hz};
    float H[3][7]; memset(H, 0, sizeof(H));
    H[0][0] = -2.0f*q2; H[0][1] =  2.0f*q3; H[0][2] = -2.0f*q0; H[0][3] =  2.0f*q1;
    H[1][0] =  2.0f*q1; H[1][1] =  2.0f*q0; H[1][2] =  2.0f*q3; H[1][3] =  2.0f*q2;
    H[2][0] =  0.0f;    H[2][1] = -4.0f*q1; H[2][2] = -4.0f*q2; H[2][3] =  0.0f;
    if (applyMeasurementUpdateJoseph(y, H, R_acc, 11.34f, forceAccept)) accelRejectCount = 0;
    else accelRejectCount++;
  }
  void lockEarthMagReference(float mx, float my, float mz) {
    float norm = sqrtf((mx*mx) + (my*my) + (mz*mz));
    if (norm < 5.0f) return;
    float zx = mx/norm, zy = my/norm, zz = mz/norm;
    float q0 = x[0], q1 = x[1], q2 = x[2], q3 = x[3];
    float R00 = 1.0f - 2.0f*((q2*q2) + (q3*q3));
    float R01 = 2.0f*((q1*q2) - (q0*q3));
    float R02 = 2.0f*((q1*q3) + (q0*q2));
    float R10 = 2.0f*((q1*q2) + (q0*q3));
    float R11 = 1.0f - 2.0f*((q1*q1) + (q3*q3));
    float R12 = 2.0f*((q2*q3) - (q0*q1));
    float R20 = 2.0f*((q1*q3) - (q0*q2));
    float R21 = 2.0f*((q2*q3) + (q0*q1));
    float R22 = 1.0f - 2.0f*((q1*q1) + (q2*q2));
    float mwx = (R00*zx) + (R01*zy) + (R02*zz);
    float mwy = (R10*zx) + (R11*zy) + (R12*zz);
    float mwz = (R20*zx) + (R21*zy) + (R22*zz);
    float hmag = sqrtf((mwx*mwx) + (mwy*mwy));
    if (hmag < 0.05f) return;
    float psi = atan2f(mwy, mwx);
    float ch = cosf(0.5f*psi), sh = sinf(0.5f*psi);
    float n0 = ch*q0 + sh*q3, n1 = ch*q1 + sh*q2, n2 = ch*q2 - sh*q1, n3 = ch*q3 - sh*q0;
    x[0] = n0; x[1] = n1; x[2] = n2; x[3] = n3;
    {
      float L[4][4] = { {ch,0,0,sh}, {0,ch,sh,0}, {0,-sh,ch,0}, {-sh,0,0,ch} };
      float J[7][7]; memset(J, 0, sizeof(J));
      for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) J[i][j] = L[i][j];
      J[4][4] = J[5][5] = J[6][6] = 1.0f;
      float T1[7][7], T2[7][7];
      for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) { float a=0; for (int k=0;k<7;k++) a+=J[i][k]*P[k][j]; T1[i][j]=a; }
      for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) { float a=0; for (int k=0;k<7;k++) a+=T1[i][k]*J[j][k]; T2[i][j]=a; }
      memcpy(P, T2, sizeof(P));
    }
    magRefX = hmag; magRefZ = mwz; refMagNorm = norm; magRefLocked = true; magRejectCount = 0;
  }
  void updateMag(float mx, float my, float mz, bool canLockMag) {
    float norm = sqrtf((mx*mx) + (my*my) + (mz*mz));
    if (norm < 5.0f) return;
    if (!magRefLocked) { if (canLockMag) lockEarthMagReference(mx, my, mz); return; }
    if (fabsf(norm - refMagNorm) > (0.25f * refMagNorm)) {
      if (++magRejectCount >= 200) { magRefLocked = false; magRejectCount = 0; }
      return;
    }
    float zx = mx/norm, zy = my/norm, zz = mz/norm;
    float q0 = x[0], q1 = x[1], q2 = x[2], q3 = x[3];
    float bx = magRefX, bz = magRefZ;
    float hx = bx*(1.0f - 2.0f*((q2*q2)+(q3*q3))) + bz*(2.0f*((q1*q3)-(q0*q2)));
    float hy = bx*(2.0f*((q1*q2)-(q0*q3))) + bz*(2.0f*((q2*q3)+(q0*q1)));
    float hz = bx*(2.0f*((q1*q3)+(q0*q2))) + bz*(1.0f - 2.0f*((q1*q1)+(q2*q2)));
    float y[3] = {zx - hx, zy - hy, zz - hz};
    float H[3][7]; memset(H, 0, sizeof(H));
    H[0][0] = -2.0f*bz*q2; H[0][1] =  2.0f*bz*q3; H[0][2] = -4.0f*bx*q2 - 2.0f*bz*q0; H[0][3] = -4.0f*bx*q3 + 2.0f*bz*q1;
    H[1][0] = -2.0f*bx*q3 + 2.0f*bz*q1; H[1][1] =  2.0f*bx*q2 + 2.0f*bz*q0; H[1][2] =  2.0f*bx*q1 + 2.0f*bz*q3; H[1][3] = -2.0f*bx*q0 + 2.0f*bz*q2;
    H[2][0] =  2.0f*bx*q2; H[2][1] =  2.0f*bx*q3 - 4.0f*bz*q1; H[2][2] =  2.0f*bx*q0 - 4.0f*bz*q2; H[2][3] =  2.0f*bx*q1;
    if (applyMeasurementUpdateJoseph(y, H, 0.12f, 11.34f, false)) magRejectCount = 0;
    else { if (++magRejectCount >= 200) { magRefLocked = false; magRejectCount = 0; } }
  }
};

AttitudeEKF7 ekf;

struct CoupledConstrainedMPC {
  const float Ixx = 0.015f, Iyy = 0.015f, Izz = 0.028f;
  const float armL = 0.235f, kTorque = 0.018f, maxThrustPerMotor = 7.0f;
  static const int Np = MPC_NP;
  float base_Q_angle = MPC_Q_ANGLE, Q_rate = MPC_Q_RATE;
  float Q_yaw_rate = MPC_Q_YAW_RATE, R_u = MPC_R_U;
  float uRoll[Np] = {0}, uPitch[Np] = {0}, uYaw[Np] = {0};

  void computeAvailableTorqueBounds(float totalThrustN, float &maxTauXY, float &maxTauZ, float &effectiveQAngle) {
    float f_per_motor = totalThrustN * 0.25f;
    float marginN = fminf(f_per_motor, maxThrustPerMotor - f_per_motor);
    marginN = fmaxf(marginN, 0.05f);
    if (marginN < 0.25f) effectiveQAngle = base_Q_angle * (marginN / 0.25f);
    else effectiveQAngle = base_Q_angle;
    float L_eff = armL * 0.70710678f;
    maxTauXY = 2.0f * marginN * L_eff;
    maxTauZ  = 2.0f * marginN * kTorque;
  }
  void solve3AxisMPC(float initRoll, float initPitch, float initYawErr,
                     float initP, float initQ, float initR,
                     float targetRoll, float targetPitch, float targetYawRate,
                     float totalThrustN, float predDt, float &outTauX, float &outTauY, float &outTauZ) {
    for (int k = 0; k < Np - 1; k++) {
      uRoll[k] = uRoll[k + 1]; uPitch[k] = uPitch[k + 1]; uYaw[k] = uYaw[k + 1];
    }
    float maxTauXY, maxTauZ, activeQAngle;
    computeAvailableTorqueBounds(totalThrustN, maxTauXY, maxTauZ, activeQAngle);
    const float lr_xy = MPC_LR_XY, lr_z = MPC_LR_Z;
    const int iterations = MPC_ITERATIONS;
    float refYawRate = targetYawRate + (initYawErr * MPC_YAW_HEADING_P);
    for (int iter = 0; iter < iterations; iter++) {
      float phi[Np + 1], theta[Np + 1], p[Np + 1], q[Np + 1], r[Np + 1];
      phi[0] = initRoll; theta[0] = initPitch;
      p[0] = initP; q[0] = initQ; r[0] = initR;
      for (int k = 0; k < Np; k++) {
        float gyroCoupleX = (Iyy - Izz) * q[k] * r[k];
        float gyroCoupleY = (Izz - Ixx) * p[k] * r[k];
        float gyroCoupleZ = (Ixx - Iyy) * p[k] * q[k];
        float p_dot = (uRoll[k]  + gyroCoupleX) / Ixx;
        float q_dot = (uPitch[k] + gyroCoupleY) / Iyy;
        float r_dot = (uYaw[k]   + gyroCoupleZ) / Izz;
        p[k+1] = p[k] + p_dot * predDt;
        q[k+1] = q[k] + q_dot * predDt;
        r[k+1] = r[k] + r_dot * predDt;
        phi[k+1]   = phi[k]   + p[k] * predDt + 0.5f * p_dot * predDt * predDt;
        theta[k+1] = theta[k] + q[k] * predDt + 0.5f * q_dot * predDt * predDt;
      }
      float lamPhi = 0.0f, lamTheta = 0.0f, lamP = 0.0f, lamQ = 0.0f, lamR = 0.0f;
      for (int k = Np - 1; k >= 0; k--) {
        float lamPhi_next   = lamPhi   + activeQAngle * (phi[k+1]   - targetRoll);
        float lamTheta_next = lamTheta + activeQAngle * (theta[k+1] - targetPitch);
        float lamP_next     = lamP     + Q_rate       * (p[k+1] - 0.0f);
        float lamQ_next     = lamQ     + Q_rate       * (q[k+1] - 0.0f);
        float lamR_next     = lamR     + Q_yaw_rate   * (r[k+1] - refYawRate);
        float grad_uX = lamP_next*(predDt/Ixx) + lamPhi_next*(0.5f*predDt*predDt/Ixx) + R_u*uRoll[k];
        float grad_uY = lamQ_next*(predDt/Iyy) + lamTheta_next*(0.5f*predDt*predDt/Iyy) + R_u*uPitch[k];
        float grad_uZ = lamR_next*(predDt/Izz) + R_u*uYaw[k];
        uRoll[k]  = constrain(uRoll[k]  - lr_xy*grad_uX, -maxTauXY, maxTauXY);
        uPitch[k] = constrain(uPitch[k] - lr_xy*grad_uY, -maxTauXY, maxTauXY);
        uYaw[k]   = constrain(uYaw[k]   - lr_z*grad_uZ, -maxTauZ,  maxTauZ);
        lamPhi = lamPhi_next; lamTheta = lamTheta_next;
        lamP = lamP_next + predDt * lamPhi_next;
        lamQ = lamQ_next + predDt * lamTheta_next;
        lamR = lamR_next;
      }
    }
    outTauX = uRoll[0]; outTauY = uPitch[0]; outTauZ = uYaw[0];
  }
  void allocateMotors(float totalThrustN, float tauX, float tauY, float tauZ, int pwmOut[4]) {
    float L_eff = armL * 0.70710678f;
    float f_base  = totalThrustN * 0.25f;
    float f_roll  = tauX / (4.0f * L_eff);
    float f_pitch = tauY / (4.0f * L_eff);
    float f_yaw   = YAW_MIX_SIGN * tauZ / (4.0f * kTorque);
    float rp[4] = { -f_roll + f_pitch, -f_roll - f_pitch, f_roll - f_pitch, f_roll + f_pitch };
    const float fy[4] = { -f_yaw, f_yaw, -f_yaw, f_yaw };
    float lo = rp[0], hi = rp[0];
    for (int i = 1; i < 4; i++) { lo = fminf(lo, rp[i]); hi = fmaxf(hi, rp[i]); }
    if ((hi - lo) > maxThrustPerMotor) {
      float sc = maxThrustPerMotor / (hi - lo);
      for (int i = 0; i < 4; i++) rp[i] *= sc;
      lo *= sc; hi *= sc;
    }
    float base = constrain(f_base, -lo, maxThrustPerMotor - hi);
    float sy = 1.0f;
    for (int i = 0; i < 4; i++) {
      float c = base + rp[i];
      if (fy[i] > 1e-6f)       sy = fminf(sy, (maxThrustPerMotor - c) / fy[i]);
      else if (fy[i] < -1e-6f) sy = fminf(sy, c / (-fy[i]));
    }
    sy = fmaxf(sy, 0.0f);
    float f[4];
    for (int i = 0; i < 4; i++) f[i] = base + rp[i] + sy * fy[i];
    for (int i = 0; i < 4; i++) {
      f[i] = constrain(f[i], 0.0f, maxThrustPerMotor);
      float normThrust = f[i] / maxThrustPerMotor;
      pwmOut[i] = IDLE_PWM + (int)(sqrtf(normThrust) * (2000 - IDLE_PWM));
      pwmOut[i] = constrain(pwmOut[i], IDLE_PWM, 2000);
    }
  }
};

CoupledConstrainedMPC mpc;

struct __attribute__((packed)) ControlData {
  uint8_t header1, header2;
  int16_t throttle, roll, pitch, yaw;
  uint8_t checksum;
};

ControlData sharedRxData;
unsigned long lastReceiveTime = 0;
bool isConnected = false;
bool isArmed = false;
AngleTrim trimRoll, trimPitch;
uint32_t trimHoldUntilMs = 0;
bool flightAccelState = false;
unsigned long disarmHoldStartTime = 0;

float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
float accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;
float magOffsetX = 0, magOffsetY = 0, magOffsetZ = 0;
float magScaleX = 1.0f, magScaleY = 1.0f, magScaleZ = 1.0f;
float magSoftX = 1.0f, magSoftY = 1.0f, magSoftZ = 1.0f;
float targetYawHeading = 0;
unsigned long lastKeepAlivePulse = 0;
bool keepAliveActive = false;
unsigned long keepAliveStartMs = 0;

// [DEBUG] globals
#if DBG_ENABLED
static unsigned long dbg_lastPrintMs = 0;
static int16_t dbg_accRaw[3] = {0,0,0};
static int16_t dbg_gyrRaw[3] = {0,0,0};
static float dbg_accBody[3] = {0,0,0};
static float dbg_gyrBody[3] = {0,0,0};
static float dbg_magBody[3] = {0,0,0};
static bool  dbg_magValid = false;
static float dbg_rollDeg = 0, dbg_pitchDeg = 0, dbg_yawDeg = 0;
static float dbg_rates[3] = {0,0,0};
static int16_t dbg_rx[4] = {1000,1500,1500,1500};
static bool  dbg_connected = false;
static float dbg_targetRollDeg = 0, dbg_targetPitchDeg = 0;
static float dbg_targetYawRate = 0, dbg_yawErrDeg = 0;
static float dbg_errRollDeg = 0, dbg_errPitchDeg = 0;
static float dbg_thrustN = 0, dbg_baseN = 0;
static float dbg_tau[3] = {0,0,0};
static float dbg_maxTauXY = 0, dbg_maxTauZ = 0, dbg_qAngle = 0;
static int   dbg_pwm[4] = {1000,1000,1000,1000};

static void dbg_printAll() {
  Serial.printf("\n========== [DBG t=%lu] ==========\n", millis());
  Serial.printf("IMU raw: acc=[%d,%d,%d] gyr=[%d,%d,%d]\n",
    dbg_accRaw[0], dbg_accRaw[1], dbg_accRaw[2],
    dbg_gyrRaw[0], dbg_gyrRaw[1], dbg_gyrRaw[2]);
  Serial.printf("IMU cal: acc=[%.2f,%.2f,%.2f] m/s2 gyr=[%.4f,%.4f,%.4f] rad/s\n",
    dbg_accBody[0], dbg_accBody[1], dbg_accBody[2],
    dbg_gyrBody[0], dbg_gyrBody[1], dbg_gyrBody[2]);
  Serial.printf("MAG: body=[%.2f,%.2f,%.2f] valid=%d\n",
    dbg_magBody[0], dbg_magBody[1], dbg_magBody[2], dbg_magValid);
  Serial.printf("MAG: off=[%.1f,%.1f,%.1f] soft=[%.2f,%.2f,%.2f]\n",
    magOffsetX, magOffsetY, magOffsetZ, magSoftX, magSoftY, magSoftZ);
  Serial.printf("EKF q: [%.4f,%.4f,%.4f,%.4f] bias=[%.5f,%.5f,%.5f]\n",
    ekf.x[0], ekf.x[1], ekf.x[2], ekf.x[3],
    ekf.x[4], ekf.x[5], ekf.x[6]);
  Serial.printf("EKF eul: roll=%.2f pitch=%.2f yaw=%.2f deg\n",
    dbg_rollDeg, dbg_pitchDeg, dbg_yawDeg);
  Serial.printf("EKF rates: p=%.3f q=%.3f r=%.3f rad/s\n",
    dbg_rates[0], dbg_rates[1], dbg_rates[2]);
  Serial.printf("EKF flags: valid=%d magLock=%d aRej=%u mRej=%u accelRMul=%.1f\n",
    ekf.isStateValid(), ekf.magRefLocked,
    ekf.accelRejectCount, ekf.magRejectCount, ekf.accelRMul);
  Serial.printf("EKF magRef: bx=%.2f bz=%.2f norm=%.2f\n",
    ekf.magRefX, ekf.magRefZ, ekf.refMagNorm);
  Serial.printf("RX: T=%d R=%d P=%d Y=%d conn=%d\n",
    dbg_rx[0], dbg_rx[1], dbg_rx[2], dbg_rx[3], dbg_connected);
  Serial.printf("STATE: armed=%d flight=%d\n", isArmed, flightAccelState);
  Serial.printf("TGT: roll=%.2f pitch=%.2f deg yawErr=%.2f yawRate=%.2f deg/s\n",
    dbg_targetRollDeg, dbg_targetPitchDeg, dbg_yawErrDeg, dbg_targetYawRate);
  Serial.printf("ERR: rollErr=%.2f pitchErr=%.2f deg\n",
    dbg_errRollDeg, dbg_errPitchDeg);
  Serial.printf("MPC: thrust=%.3fN base=%.3fN tau=[%.4f,%.4f,%.4f]\n",
    dbg_thrustN, dbg_baseN, dbg_tau[0], dbg_tau[1], dbg_tau[2]);
  Serial.printf("MPC bounds: maxTauXY=%.4f maxTauZ=%.4f activeQAngle=%.4f\n",
    dbg_maxTauXY, dbg_maxTauZ, dbg_qAngle);
  Serial.printf("MPC cfg: Qang=%.2f Qr=%.3f Qy=%.4f Ru=%.2f Np=%d predDt=%.4f\n",
    MPC_Q_ANGLE, MPC_Q_RATE, MPC_Q_YAW_RATE, MPC_R_U, MPC_NP, MPC_PRED_DT);
  Serial.printf("PWM: [%d,%d,%d,%d] us IDLE=%d\n",
    dbg_pwm[0], dbg_pwm[1], dbg_pwm[2], dbg_pwm[3], IDLE_PWM);
  Serial.println("=================================");
}
#endif

uint8_t calculateChecksum(ControlData &data) {
  uint8_t *ptr = (uint8_t*)&data;
  uint8_t crc = 0xFF;
  for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
    crc ^= ptr[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
  }
  return crc;
}

void ReceiverTask(void *pvParameters) {
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);
  Serial2.setTimeout(2);
  ControlData temp;
  uint8_t frame[sizeof(ControlData)];
  size_t framePos = 0;
  for (;;) {
    while (Serial2.available()) {
      uint8_t b = Serial2.read();
      if (framePos == 0) { if (b != 0xAA) continue; frame[framePos++] = b; continue; }
      if (framePos == 1) {
        if (b == 0x55) frame[framePos++] = b;
        else if (b == 0xAA) { frame[0] = b; framePos = 1; }
        else framePos = 0;
        continue;
      }
      frame[framePos++] = b;
      if (framePos < sizeof(ControlData)) continue;
      memcpy(&temp, frame, sizeof(ControlData));
      framePos = 0;
      if (temp.checksum == calculateChecksum(temp)) {
        portENTER_CRITICAL(&rxMux);
        sharedRxData = temp; lastReceiveTime = millis(); isConnected = true;
        portEXIT_CRITICAL(&rxMux);
      }
    }
    portENTER_CRITICAL(&rxMux);
    if (millis() - lastReceiveTime > 400) {
      isConnected = false;
      sharedRxData.throttle = 1000; sharedRxData.roll = 1500;
      sharedRxData.pitch = 1500; sharedRxData.yaw = 1500;
    }
    portEXIT_CRITICAL(&rxMux);
    vTaskDelay(1);
  }
}

void setupMPU9250() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(5);
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x02); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission();
  delay(10);
  Wire.beginTransmission(MAG_ADDR); Wire.write(0x00); Wire.write(0x78); Wire.endTransmission();
  Wire.beginTransmission(MAG_ADDR); Wire.write(0x01); Wire.write(0x20); Wire.endTransmission();
  Wire.beginTransmission(MAG_ADDR); Wire.write(0x02); Wire.write(0x00); Wire.endTransmission();
  delay(10);
}

void transformRawMagToBody(int16_t rawMx, int16_t rawMy, int16_t rawMz, float &bodyMx, float &bodyMy, float &bodyMz) {
  float cx = (float)rawMx * magScaleX, cy = (float)rawMy * magScaleY, cz = (float)rawMz * magScaleZ;
  bodyMx = C_CB[0][0]*cx + C_CB[0][1]*cy + C_CB[0][2]*cz;
  bodyMy = C_CB[1][0]*cx + C_CB[1][1]*cy + C_CB[1][2]*cz;
  bodyMz = C_CB[2][0]*cx + C_CB[2][1]*cy + C_CB[2][2]*cz;
}

bool readIMU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

bool readMagOnly(float &bodyMx, float &bodyMy, float &bodyMz) {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x09);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MAG_ADDR, 1, true) != 1) return false;
  if (Wire.read() & 0x01) {
    Wire.beginTransmission(MAG_ADDR);
    Wire.write(0x03);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(MAG_ADDR, 6, true) != 6) return false;
    uint8_t xH = Wire.read(), xL = Wire.read();
    uint8_t zH = Wire.read(), zL = Wire.read();
    uint8_t yH = Wire.read(), yL = Wire.read();
    int16_t rawMx = (int16_t)((xH << 8) | xL);
    int16_t rawMz = (int16_t)((zH << 8) | zL);
    int16_t rawMy = (int16_t)((yH << 8) | yL);
    transformRawMagToBody(rawMx, rawMy, rawMz, bodyMx, bodyMy, bodyMz);
    return true;
  }
  return false;
}

void calibrate2Seconds() {
  Serial.println("Calibrating Gyro/Accel (2 Seconds)... Keep Flat & Still!");
  bool valid = false;
  while (!valid) {
    long gxSum = 0, gySum = 0, gzSum = 0, axSum = 0, aySum = 0, azSum = 0;
    int16_t gxMin = 32767, gxMax = -32768, gyMin = 32767, gyMax = -32768, gzMin = 32767, gzMax = -32768;
    int validSamples = 0;
    for (int i = 0; i < 1000; i++) {
      int16_t ax, ay, az, gx, gy, gz;
      if (readIMU(ax, ay, az, gx, gy, gz)) {
        gxSum += gx; gySum += gy; gzSum += gz;
        axSum += ax; aySum += ay; azSum += az;
        if (gx < gxMin) gxMin = gx; if (gx > gxMax) gxMax = gx;
        if (gy < gyMin) gyMin = gy; if (gy > gyMax) gyMax = gy;
        if (gz < gzMin) gzMin = gz; if (gz > gzMax) gzMax = gz;
        validSamples++;
      }
      delay(2);
    }
    if (validSamples > 900 && (gxMax - gxMin) < 400 && (gyMax - gyMin) < 400 && (gzMax - gzMin) < 400) {
      gyroOffsetX = gxSum / (float)validSamples;
      gyroOffsetY = gySum / (float)validSamples;
      gyroOffsetZ = gzSum / (float)validSamples;
      accelOffsetX = axSum / (float)validSamples;
      accelOffsetY = aySum / (float)validSamples;
      accelOffsetZ = (azSum / (float)validSamples) - 4096.0f;
      valid = true;
      Serial.println("3-Axis Calibration Succeeded!");
    } else {
      Serial.println("Movement or I2C glitch detected! Retrying...");
      delay(500);
    }
  }
}

// ==========================================
// [HARDCODED] Mag Calibration — values from standalone 150s calibration
// Offset [423.5, -511.0, 599.0]  |offset|=894 counts (82.2 uT)
// Soft   [0.967, 1.053, 0.984]
// ==========================================
void loadMagCalibration() {
  magOffsetX = 423.5f;
  magOffsetY = 511.0f;
  magOffsetZ = -599.0f;
  magSoftX   = 0.967f;
  magSoftY   = 1.053f;
  magSoftZ   = 0.984f;
}

void setupMotors() {
  for (int i = 0; i < 4; i++) {
    bool ok = ledcAttachChannel(MOTOR_PIN[i], PWM_FREQ, PWM_RES, MOTOR_CHAN[i]);
    Serial.printf("[ESC] Motor %d | GPIO %d | CH %d | %s\n",
                  i + 1, MOTOR_PIN[i], MOTOR_CHAN[i], ok ? "OK" : "FAILED");
  }
  Serial.println();
  Serial.println("=============================================");
  Serial.println("=== ESC CALIBRATION ===");
  Serial.println("1. Sending 2000us (MAX throttle) for 3s...");
  Serial.println("   >>> CONNECT BATTERY NOW <<<");
  Serial.println("=============================================");
  for (int i = 0; i < 4; i++) ledcWriteChannel(MOTOR_CHAN[i], toDuty(2000));
  delay(3000);
  Serial.println("2. Sending 1000us (MIN throttle) for 3s...");
  for (int i = 0; i < 4; i++) ledcWriteChannel(MOTOR_CHAN[i], toDuty(1000));
  delay(3000);
  Serial.println("=== ESC CALIBRATION DONE ===");
  Serial.println();
}

void writeMotors(int m1, int m2, int m3, int m4) {
  int m[4] = { constrain(m1,1000,2000), constrain(m2,1000,2000), constrain(m3,1000,2000), constrain(m4,1000,2000) };
  for (int i = 0; i < 4; i++) {
    ledcWriteChannel(MOTOR_CHAN[i], toDuty(m[i]));
    #if DBG_ENABLED
    dbg_pwm[i] = m[i];
    #endif
  }
}

void writeMotorsStop() {
  unsigned long now = millis();
  if (keepAliveActive) { if (now - keepAliveStartMs >= KEEP_ALIVE_PULSE_MS) keepAliveActive = false; }
  if (!keepAliveActive && (now - lastKeepAlivePulse >= KEEP_ALIVE_INTERVAL_MS)) {
    keepAliveActive = true; keepAliveStartMs = now; lastKeepAlivePulse = now;
  }
  int pwm = keepAliveActive ? KEEP_ALIVE_PWM : STOP_PWM;
  writeMotors(pwm, pwm, pwm, pwm);
}

float applyExpo(float inputNorm, float expoFactor) {
  return inputNorm * (1.0f - expoFactor) + (inputNorm * inputNorm * inputNorm) * expoFactor;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  setupMotors();
  setupMPU9250();

  gyroFilterX.init(80.0f, LOOP_FREQ);
  gyroFilterY.init(80.0f, LOOP_FREQ);
  gyroFilterZ.init(70.0f, LOOP_FREQ);
  accelFilterX.init(30.0f, LOOP_FREQ);
  accelFilterY.init(30.0f, LOOP_FREQ);
  accelFilterZ.init(30.0f, LOOP_FREQ);

  calibrate2Seconds();
  ekf.init();
  trimRoll.reset(); trimPitch.reset();

  esp_task_wdt_config_t wdt_config = { .timeout_ms = 2000, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_init(&wdt_config) != ESP_OK) esp_task_wdt_reconfigure(&wdt_config);
  esp_task_wdt_add(NULL);

  loadMagCalibration();   // [HARDCODED] — no runtime calibration

  xTaskCreatePinnedToCore(ReceiverTask, "RX_Task", 4096, NULL, 2, NULL, 0);
}

unsigned long loopTimer = 0;
unsigned long lastMagPollTime = 0;
float lastBodyMx = 0, lastBodyMy = 0, lastBodyMz = 0;
uint16_t imuFailCount = 0;
bool prevMagLocked = false;
uint32_t prevLoopStartUs = 0;
uint32_t maxLoopGapUs = 0;
uint32_t overrunCount = 0;
uint32_t totalLoops = 0;

void loop() {
  uint32_t nowUs = micros();
  if (nowUs - loopTimer < 2500) return;

  #if DBG_ENABLED
  if (millis() - dbg_lastPrintMs >= DBG_PERIOD_MS) {
    dbg_lastPrintMs = millis();
    dbg_printAll();
  }
  #endif

  uint32_t loopGapUs = 2500;
  if (prevLoopStartUs != 0) {
    uint32_t gap = nowUs - prevLoopStartUs;
    loopGapUs = gap;
    if (gap > maxLoopGapUs) maxLoopGapUs = gap;
    if (gap > 2600) overrunCount++;
  }
  prevLoopStartUs = nowUs;
  loopTimer = nowUs;
  esp_task_wdt_reset();

  if (++totalLoops % 4000 == 0) {
    Serial.printf("[TIMING] max_gap=%u us, overruns=%u/%u\n",
                  maxLoopGapUs, overrunCount, totalLoops);
    maxLoopGapUs = 0; overrunCount = 0;
  }

  int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
  if (!readIMU(rawAx, rawAy, rawAz, rawGx, rawGy, rawGz)) {
    if (++imuFailCount > 20) {
      isArmed = false;
      writeMotors(1000, 1000, 1000, 1000);
      Serial.println("IMU FAILURE - EMERGENCY STOP!");
    }
    return;
  }
  imuFailCount = 0;

  #if DBG_ENABLED
  dbg_accRaw[0] = rawAx; dbg_accRaw[1] = rawAy; dbg_accRaw[2] = rawAz;
  dbg_gyrRaw[0] = rawGx; dbg_gyrRaw[1] = rawGy; dbg_gyrRaw[2] = rawGz;
  #endif

  float gxc = gyroFilterX.apply((rawGx - gyroOffsetX) / 65.5f) * 0.0174533f;
  float gyc = gyroFilterY.apply((rawGy - gyroOffsetY) / 65.5f) * 0.0174533f;
  float gzc = gyroFilterZ.apply((rawGz - gyroOffsetZ) / 65.5f) * 0.0174533f;
  float axc = accelFilterX.apply((rawAx - accelOffsetX) / 4096.0f) * GRAVITY;
  float ayc = accelFilterY.apply((rawAy - accelOffsetY) / 4096.0f) * GRAVITY;
  float azc = accelFilterZ.apply((rawAz - accelOffsetZ) / 4096.0f) * GRAVITY;

  float gx_rad  = C_CB[0][0]*gxc + C_CB[0][1]*gyc + C_CB[0][2]*gzc;
  float gy_rad  = C_CB[1][0]*gxc + C_CB[1][1]*gyc + C_CB[1][2]*gzc;
  float gz_rad  = C_CB[2][0]*gxc + C_CB[2][1]*gyc + C_CB[2][2]*gzc;
  float ax_ms2  = C_CB[0][0]*axc + C_CB[0][1]*ayc + C_CB[0][2]*azc;
  float ay_ms2  = C_CB[1][0]*axc + C_CB[1][1]*ayc + C_CB[1][2]*azc;
  float az_ms2  = C_CB[2][0]*axc + C_CB[2][1]*ayc + C_CB[2][2]*azc;

  #if DBG_ENABLED
  dbg_accBody[0] = ax_ms2; dbg_accBody[1] = ay_ms2; dbg_accBody[2] = az_ms2;
  dbg_gyrBody[0] = gx_rad; dbg_gyrBody[1] = gy_rad; dbg_gyrBody[2] = gz_rad;
  #endif

  float dtS = constrain(loopGapUs * 1.0e-6f, 0.002f, 0.005f);
  ekf.setFlightAccelWeighting(flightAccelState);
  ekf.predict(gx_rad, gy_rad, gz_rad, dtS);
  ekf.updateAccel(-ax_ms2, -ay_ms2, -az_ms2);

  if (!ekf.isStateValid()) {
    Serial.println("EKF STATE INVALID (NaN/Inf) - RESET & DISARM!");
    ekf.init();
    trimRoll.reset(); trimPitch.reset(); flightAccelState = false;
    prevMagLocked = false; isArmed = false; disarmHoldStartTime = 0;
    digitalWrite(LED_PIN, LOW);
    memset(mpc.uRoll, 0, sizeof(mpc.uRoll));
    memset(mpc.uPitch, 0, sizeof(mpc.uPitch));
    memset(mpc.uYaw, 0, sizeof(mpc.uYaw));
    writeMotors(1000, 1000, 1000, 1000);
    return;
  }

  float q0 = ekf.x[0], q1 = ekf.x[1], q2 = ekf.x[2], q3 = ekf.x[3];
  float rollRad  = atan2f(2.0f * ((q0 * q1) + (q2 * q3)), 1.0f - 2.0f * ((q1 * q1) + (q2 * q2)));
  float pitchRad = asinf(constrain(2.0f * ((q0 * q2) - (q3 * q1)), -1.0f, 1.0f));
  float yawRad   = atan2f(2.0f * ((q0 * q3) + (q1 * q2)), 1.0f - 2.0f * ((q2 * q2) + (q3 * q3)));
  float angleYawDeg = yawRad * 57.2958f;

  float rateRollRad  = gx_rad - ekf.x[4];
  float ratePitchRad = gy_rad - ekf.x[5];
  float rateYawRad   = gz_rad - ekf.x[6];

  #if DBG_ENABLED
  dbg_rollDeg = rollRad * 57.2958f;
  dbg_pitchDeg = pitchRad * 57.2958f;
  dbg_yawDeg = angleYawDeg;
  dbg_rates[0] = rateRollRad; dbg_rates[1] = ratePitchRad; dbg_rates[2] = rateYawRad;
  #endif

  if (millis() - lastMagPollTime >= 10) {
    lastMagPollTime = millis();
    if (readMagOnly(lastBodyMx, lastBodyMy, lastBodyMz)) {
      #if DBG_ENABLED
      dbg_magBody[0] = lastBodyMx; dbg_magBody[1] = lastBodyMy; dbg_magBody[2] = lastBodyMz;
      dbg_magValid = true;
      #endif
      float accelNorm = sqrtf((ax_ms2 * ax_ms2) + (ay_ms2 * ay_ms2) + (az_ms2 * az_ms2));
      bool canLockMag = (fabsf(accelNorm - GRAVITY) < 0.75f) &&
                        (fabsf(rateRollRad) < 0.04f) &&
                        (fabsf(ratePitchRad) < 0.04f) &&
                        (fabsf(rateYawRad) < 0.04f);
      float calMx = (lastBodyMx - magOffsetX) * magSoftX;
      float calMy = (lastBodyMy - magOffsetY) * magSoftY;
      float calMz = (lastBodyMz - magOffsetZ) * magSoftZ;
      ekf.updateMag(calMx, calMy, calMz, canLockMag);
      if (ekf.magRefLocked && !prevMagLocked) {
        float nq0 = ekf.x[0], nq1 = ekf.x[1], nq2 = ekf.x[2], nq3 = ekf.x[3];
        float freshYawRad = atan2f(2.0f*(nq0*nq3 + nq1*nq2), 1.0f - 2.0f*(nq2*nq2 + nq3*nq3));
        angleYawDeg = freshYawRad * 57.2958f;
        targetYawHeading = angleYawDeg;
      }
      prevMagLocked = ekf.magRefLocked;
    } else {
      #if DBG_ENABLED
      dbg_magValid = false;
      #endif
    }
  }

  int16_t rxThr, rxRol, rxPit, rxYaw;
  bool connected;
  portENTER_CRITICAL(&rxMux);
  rxThr = sharedRxData.throttle; rxRol = sharedRxData.roll;
  rxPit = sharedRxData.pitch;    rxYaw = sharedRxData.yaw;
  connected = isConnected;
  portEXIT_CRITICAL(&rxMux);

  rxThr = constrain(rxThr, 1000, 2000);
  rxRol = constrain(rxRol, 1000, 2000);
  rxPit = constrain(rxPit, 1000, 2000);
  rxYaw = constrain(rxYaw, 1000, 2000);

  #if DBG_ENABLED
  dbg_rx[0] = rxThr; dbg_rx[1] = rxRol; dbg_rx[2] = rxPit; dbg_rx[3] = rxYaw;
  dbg_connected = connected;
  #endif

  if (!connected) { isArmed = false; disarmHoldStartTime = 0; digitalWrite(LED_PIN, LOW); }

  bool readyToArm = (fabsf(rollRad) < 0.45f) && (fabsf(pitchRad) < 0.45f) &&
                    (fabsf(rateRollRad) < 0.1f) && (fabsf(ratePitchRad) < 0.1f) && (fabsf(rateYawRad) < 0.1f);

  if (!isArmed && connected && readyToArm) {
    if (rxThr <= 1030 && rxPit <= 1030 && abs(rxRol - 1500) < 40 && abs(rxYaw - 1500) < 40) {
      isArmed = true;
      disarmHoldStartTime = 0;
      targetYawHeading = angleYawDeg;
      digitalWrite(LED_PIN, HIGH);
      trimRoll.reset(); trimPitch.reset(); trimHoldUntilMs = millis() + TRIM_ARM_HOLDOFF_MS;
      Serial.println("SYSTEM ARMED!");
    }
  }

  if (isArmed && connected && rxThr <= 1030 && rxYaw <= 1100) {
    if (disarmHoldStartTime == 0) disarmHoldStartTime = millis();
    else if (millis() - disarmHoldStartTime >= 1000) {
      isArmed = false; disarmHoldStartTime = 0;
      ekf.magRefLocked = false; prevMagLocked = false;
      digitalWrite(LED_PIN, LOW);
      Serial.println("SYSTEM DISARMED!");
    }
  } else { disarmHoldStartTime = 0; }

  if (!isArmed || !connected) {
    trimRoll.reset(); trimPitch.reset(); flightAccelState = false;
    targetYawHeading = angleYawDeg;
    memset(mpc.uRoll, 0, sizeof(mpc.uRoll));
    memset(mpc.uPitch, 0, sizeof(mpc.uPitch));
    memset(mpc.uYaw, 0, sizeof(mpc.uYaw));
    writeMotorsStop();
    return;
  }

  if (rxThr <= STOP_THRESHOLD) {
    flightAccelState = false;
    targetYawHeading = angleYawDeg;
    memset(mpc.uRoll, 0, sizeof(mpc.uRoll));
    memset(mpc.uPitch, 0, sizeof(mpc.uPitch));
    memset(mpc.uYaw, 0, sizeof(mpc.uYaw));
    writeMotorsStop();
    return;
  }

  flightAccelState = true;

  float maxTiltRad = 30.0f * 0.0174533f;
  float targetRollRad  = applyExpo((rxRol - 1500) / 500.0f, 0.35f) * maxTiltRad;
  float targetPitchRad = applyExpo((rxPit - 1500) / 500.0f, 0.35f) * maxTiltRad;

  float normThr = constrain((rxThr - 1050) / 950.0f, 0.0f, 1.0f);
  float totalThrustN = (normThr * normThr) * (4.0f * mpc.maxThrustPerMotor);

  float yawErrRad = 0.0f;
  float targetYawRateRad = 0.0f;
  if (abs(rxYaw - 1500) < 25) {
    float yawErrDeg = targetYawHeading - angleYawDeg;
    if (yawErrDeg > 180.0f)  yawErrDeg -= 360.0f;
    if (yawErrDeg < -180.0f) yawErrDeg += 360.0f;
    yawErrRad = yawErrDeg * 0.0174533f;
  } else {
    targetYawRateRad = ((rxYaw - 1500) * 0.5f) * 0.0174533f;
    targetYawHeading = angleYawDeg;
  }

  #if DBG_ENABLED
  dbg_targetRollDeg = targetRollRad * 57.2958f;
  dbg_targetPitchDeg = targetPitchRad * 57.2958f;
  dbg_targetYawRate = targetYawRateRad * 57.2958f;
  dbg_yawErrDeg = yawErrRad * 57.2958f;
  dbg_errRollDeg = (targetRollRad - rollRad) * 57.2958f;
  dbg_errPitchDeg = (targetPitchRad - pitchRad) * 57.2958f;
  #endif

  float tauX, tauY, tauZ;
  mpc.solve3AxisMPC(rollRad, pitchRad, yawErrRad,
                    rateRollRad, ratePitchRad, rateYawRad,
                    targetRollRad, targetPitchRad, targetYawRateRad,
                    totalThrustN, MPC_PRED_DT, tauX, tauY, tauZ);

  {
    if (millis() < trimHoldUntilMs) { trimRoll.reset(); trimPitch.reset(); }
    else {
      trimRoll.update(targetRollRad - rollRad, rateRollRad, dtS);
      trimPitch.update(targetPitchRad - pitchRad, ratePitchRad, dtS);
    }
    float bXY, bZ, qA;
    mpc.computeAvailableTorqueBounds(totalThrustN, bXY, bZ, qA);
    tauX = constrain(tauX + trimRoll.I, -bXY, bXY);
    tauY = constrain(tauY + trimPitch.I, -bXY, bXY);
    #if DBG_ENABLED
    dbg_maxTauXY = bXY;
    dbg_maxTauZ = bZ;
    dbg_qAngle = qA;
    #endif
  }

  #if DBG_ENABLED
  dbg_tau[0] = tauX; dbg_tau[1] = tauY; dbg_tau[2] = tauZ;
  dbg_thrustN = totalThrustN;
  dbg_baseN = totalThrustN * 0.25f;
  #endif

  int motorPWM[4];
  mpc.allocateMotors(totalThrustN, tauX, tauY, tauZ, motorPWM);
  writeMotors(motorPWM[0], motorPWM[1], motorPWM[2], motorPWM[3]);
}