/*
 * TEST - FORWARD / BACKWARD STRAIGHT MOVEMENT (WITH WHEEL SYNC PID)
 * Smorphi Single Robot - ESP32
 *
 * TO USE:  Copy this file to src/main.cpp, build & upload.
 *          Robot waits START_DELAY_MS then runs the sequence once.
 *
 * SEQUENCE (auto, runs once after boot):
 *   Forward 30cm → pause → Backward 30cm
 *
 * TUNING:
 *   DIST_PER_TICK_MM  - increase if undershoots, decrease if overshoots
 *   SPEED_NORMAL / SPEED_SLOW  - raise if motors stall, lower if overshoots
 *   Kp_sync / Ki_sync / Kd_sync  - raise Kp if still curves, lower if oscillates
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ── Test sequence settings ─────────────────────────────────────────────
#define TEST_DISTANCE_CM 30.0f
#define PAUSE_MS         2000
#define START_DELAY_MS   3000

// ── Straight movement speeds (0–100 %) ────────────────────────────────
#define SPEED_NORMAL    50
#define SPEED_SLOW      25
#define SLOW_ZONE_PCT   10
#define SM_SPEED_RATIO  0.011f

// ── Wheel sync PID direction ───────────────────────────────────────────
// SYNC_DIR = 1: slows right side when it runs faster (fixes right curve)
// SYNC_DIR = -1: if the above makes it worse, flip this
#define SYNC_DIR     1
#define SYNC_DIR_BWD -1

// ── Encoder pin definitions ────────────────────────────────────────────
#define ENC_A_M1  5    // Front Right (FR)
#define ENC_B_M1  4
#define ENC_A_M2  19   // Front Left  (FL)
#define ENC_B_M2  18
#define ENC_A_M3  25   // Rear Left   (RL)
#define ENC_B_M3  23
#define ENC_A_M4  26   // Rear Right  (RR)
#define ENC_B_M4  27

#define DIR_M1  1
#define DIR_M2  1
#define DIR_M3  1
#define DIR_M4  1

// ── Distance calibration ──────────────────────────────────────────────
#define TICKS_PER_REV     274
#define DIST_PER_TICK_MM  0.6879f
#define STRAFE_EFFICIENCY 0.75f

// ── PID gains — Wheel sync FORWARD ───────────────────────────────────
float Kp_sync = 0.08f;   // raise if curves right, lower if oscillates left-right
float Ki_sync = 0.010f;
float Kd_sync = 0.008f;
float MAX_W_SYNC = 0.4f;

// ── PID gains — Wheel sync BACKWARD ──────────────────────────────────
float Kp_sync_bwd = 0.06f;
float Ki_sync_bwd = 0.006f;
float Kd_sync_bwd = 0.008f;
float MAX_W_SYNC_BWD = 0.4f;

// ── Encoder counters ───────────────────────────────────────────────────
volatile long tickM1 = 0, tickM2 = 0, tickM3 = 0, tickM4 = 0;

void IRAM_ATTR isrM1() { tickM1 += digitalRead(ENC_B_M1) ? DIR_M1 : -DIR_M1; }
void IRAM_ATTR isrM2() { tickM2 += digitalRead(ENC_B_M2) ? DIR_M2 : -DIR_M2; }
void IRAM_ATTR isrM3() { tickM3 += digitalRead(ENC_B_M3) ? DIR_M3 : -DIR_M3; }
void IRAM_ATTR isrM4() { tickM4 += digitalRead(ENC_B_M4) ? DIR_M4 : -DIR_M4; }

Smorphi_single robot;

void encoderBegin() {
    pinMode(ENC_B_M1, INPUT_PULLUP); pinMode(ENC_A_M1, INPUT_PULLUP);
    pinMode(ENC_B_M2, INPUT_PULLUP); pinMode(ENC_A_M2, INPUT_PULLUP);
    pinMode(ENC_B_M3, INPUT_PULLUP); pinMode(ENC_A_M3, INPUT_PULLUP);
    pinMode(ENC_B_M4, INPUT_PULLUP); pinMode(ENC_A_M4, INPUT_PULLUP);
    attachInterrupt(ENC_A_M1, isrM1, RISING);
    attachInterrupt(ENC_A_M2, isrM2, RISING);
    attachInterrupt(ENC_A_M3, isrM3, RISING);
    attachInterrupt(ENC_A_M4, isrM4, RISING);
}

void clearTicks() {
    noInterrupts();
    tickM1 = tickM2 = tickM3 = tickM4 = 0;
    interrupts();
}

void readTicks(long &t1, long &t2, long &t3, long &t4) {
    noInterrupts();
    t1 = tickM1; t2 = tickM2; t3 = tickM3; t4 = tickM4;
    interrupts();
}

// ── Shared PID struct ──────────────────────────────────────────────────
struct PID {
    float kp, ki, kd;
    float integral, lastErr;
    unsigned long lastMs;

    void init(float p, float i, float d) {
        kp = p; ki = i; kd = d;
        integral = 0; lastErr = 0; lastMs = millis();
    }
    void reset() { integral = 0; lastErr = 0; lastMs = millis(); }

    float compute(float error, float clamp = 500.0f) {
        unsigned long now = millis();
        float dt = (now - lastMs) / 1000.0f;
        if (dt < 0.001f) return kp * error;
        lastMs = now;
        integral += error * dt;
        integral = constrain(integral, -clamp, clamp);
        float deriv = (error - lastErr) / dt;
        lastErr = error;
        return kp * error + ki * integral + kd * deriv;
    }
} syncPID, syncPID_bwd;

inline void drive(float vx, float vy, float w) {
    robot.sm_velocity_handler(vx, vy, w);
    robot.sm_pwm_handler(0);
    robot.MotorDirection();
}

// ── FORWARD / BACKWARD ─────────────────────────────────────────────────
void moveForwardBackward(float targetCm, bool forward) {
    float sign    = forward ? 1.0f : -1.0f;
    float vNormal = sign * SPEED_NORMAL * SM_SPEED_RATIO;
    float vSlow   = sign * SPEED_SLOW   * SM_SPEED_RATIO;

    long targetTicks = (long)((targetCm * 10.0f) / DIST_PER_TICK_MM);
    long slowTicks   = targetTicks * SLOW_ZONE_PCT / 100L;

    PID  &pid    = forward ? syncPID    : syncPID_bwd;
    int   syncDir = forward ? SYNC_DIR  : SYNC_DIR_BWD;
    float maxW    = forward ? MAX_W_SYNC : MAX_W_SYNC_BWD;

    clearTicks();
    pid.reset();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 300));
    bool  slowing = false;
    float vx      = vNormal;

    while (millis() - startMs < TIMEOUT) {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);

        long avg       = (abs(t1) + abs(t2) + abs(t3) + abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0) break;

        if (!slowing && remaining <= slowTicks) {
            slowing = true;
            vx = vSlow;
        }

        long  rightAvg = (abs(t1) + abs(t4)) / 2L;
        long  leftAvg  = (abs(t2) + abs(t3)) / 2L;
        float driftErr = (float)(rightAvg - leftAvg);
        float w_corr   = syncDir * pid.compute(driftErr);
        w_corr = constrain(w_corr, -maxW, maxW);

        drive(vx, 0.0f, w_corr);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}

// ── SETUP: runs the sequence once ─────────────────────────────────────
void setup() {
    robot.BeginSmorphi_single();
    encoderBegin();

    syncPID.init(Kp_sync, Ki_sync, Kd_sync);
    syncPID_bwd.init(Kp_sync_bwd, Ki_sync_bwd, Kd_sync_bwd);

    delay(START_DELAY_MS);

    moveForwardBackward(TEST_DISTANCE_CM, true);    // Forward
    delay(PAUSE_MS);

    moveForwardBackward(TEST_DISTANCE_CM, false);   // Backward
    delay(PAUSE_MS);
}

void loop() {}
