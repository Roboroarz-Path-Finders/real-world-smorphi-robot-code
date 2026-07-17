/*
 * TEST - 90° / 180° ROTATION WITH PID
 * Smorphi Single Robot - ESP32
 *
 * TO USE:  Copy this file to src/main.cpp, build & upload.
 *          Robot waits START_DELAY_MS then runs the sequence once.
 *
 * SEQUENCE (auto, runs once after boot):
 *   Left 90° → pause → Right 90° → pause → Left 180° → pause → Right 180°
 *
 * HOW IT WORKS:
 *   PID input  = remaining ticks to target
 *   PID output = angular velocity w for drive(0, 0, w)
 *   Clamped between ROT_W_MIN and ROT_W_MAX so motors never stall or overshoot.
 *   Naturally fast when far from target, slow when close — smooth deceleration.
 *
 * TUNING:
 *   TICKS_90   - increase if under-rotates, decrease if over-rotates
 *   Kp_rot     - main speed scaler (0.015 → w≈3.0 at 200 ticks, w≈1.5 at 100 ticks)
 *   Ki_rot     - removes residual angle error that Kp alone can't fix
 *   Kd_rot     - dampens oscillation / overshoot near target
 *   ROT_W_MAX  - cap to prevent over-speeding at start
 *   ROT_W_MIN  - floor to prevent motor stall near target (~40 PWM minimum)
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ── Test sequence settings ─────────────────────────────────────────────
#define PAUSE_MS       2000
#define START_DELAY_MS 3000

// ── Rotation calibration ──────────────────────────────────────────────
int TICKS_90 = 220;   // fine-tune: +5 if under-rotates, -5 if over-rotates

// ── Rotation PID gains ────────────────────────────────────────────────
// Kp_rot: at 200 ticks error → w = 0.015×200 = 3.0 (fast)
//         at 100 ticks error → w = 0.015×100 = 1.5 (slow)
//         at  50 ticks error → w clamped to ROT_W_MIN (very slow)
float Kp_rot = 0.015f;
float Ki_rot = 0.001f;  // raise if robot stops just short of target
float Kd_rot = 0.003f;  // raise if robot oscillates past target

// ── Rotation speed limits ─────────────────────────────────────────────
#define ROT_W_MAX      3.0f   // max angular velocity (~80% PWM) — cap at start
#define ROT_W_MIN      1.2f   // min angular velocity (~44% PWM) — above stall
#define ROT_STOP_THRESH  5    // stop within ±5 ticks of target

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

long avgAbsTicks() {
    noInterrupts();
    long v = (abs(tickM1) + abs(tickM2) + abs(tickM3) + abs(tickM4)) / 4L;
    interrupts();
    return v;
}

// ── PID struct ────────────────────────────────────────────────────────
struct PID {
    float kp, ki, kd;
    float integral, lastErr;
    unsigned long lastMs;

    void init(float p, float i, float d) {
        kp=p; ki=i; kd=d;
        integral=0; lastErr=0; lastMs=millis();
    }
    void reset() { integral=0; lastErr=0; lastMs=millis(); }

    float compute(float error, float clamp=500.0f) {
        unsigned long now = millis();
        float dt = (now - lastMs) / 1000.0f;
        if (dt < 0.001f) return kp * error;
        lastMs = now;
        integral += error * dt;
        integral = constrain(integral, -clamp, clamp);
        float deriv = (error - lastErr) / dt;
        lastErr = error;
        return kp*error + ki*integral + kd*deriv;
    }
} rotPID;

inline void drive(float vx, float vy, float w) {
    robot.sm_velocity_handler(vx, vy, w);
    robot.sm_pwm_handler(0);
    robot.MotorDirection();
}

// ── PID ROTATION ──────────────────────────────────────────────────────
// PID computes w from remaining ticks — fast at start, slow near target.
// Positive w = left pivot, negative w = right pivot.
void rotate(int targetTicks, bool pivotLeft) {
    clearTicks();
    rotPID.reset();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = 8000UL;

    while (millis() - startMs < TIMEOUT) {
        long remaining = targetTicks - avgAbsTicks();
        if (remaining <= ROT_STOP_THRESH) break;

        float pidOut = rotPID.compute((float)remaining);
        float w = constrain(fabsf(pidOut), ROT_W_MIN, ROT_W_MAX);
        w = pivotLeft ? w : -w;

        drive(0.0f, 0.0f, w);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}

// ── SETUP: runs the sequence once ─────────────────────────────────────
void setup() {
    robot.BeginSmorphi_single();
    encoderBegin();

    rotPID.init(Kp_rot, Ki_rot, Kd_rot);

    delay(START_DELAY_MS);

    rotate(TICKS_90,     true);    // Left  90°
    delay(PAUSE_MS);

    rotate(TICKS_90,     false);   // Right 90°
    delay(PAUSE_MS);

    rotate(TICKS_90 * 2, true);    // Left  180°
    delay(PAUSE_MS);

    rotate(TICKS_90 * 2, false);   // Right 180°
    delay(PAUSE_MS);
}

void loop() {}
