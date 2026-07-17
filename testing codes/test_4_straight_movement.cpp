/*
 * TEST COMBINED - STRAIGHT MOVEMENT (WITH WHEEL SYNC PID) + ROTATION
 * Smorphi Single Robot - ESP32
 *
 * TO USE:  Copy this file to src/main.cpp, build & upload.
 *          Robot waits START_DELAY_MS then runs the full sequence once.
 *
 * SEQUENCE (auto, runs once after boot):
 *   Forward 30cm  → Backward 30cm  → Strafe Left 30cm  → Strafe Right 30cm
 *   Left 90°      → Right 90°      → Left 180°          → Right 180°
 *
 * WHEEL SYNC PID:
 *   During straight moves, a PID monitors left vs right wheel encoder counts
 *   (front vs rear for strafe) and adjusts the angular (w) component to keep
 *   all motors in step — preventing drift without a gyro.
 *
 *   If sync PID makes drift WORSE, change SYNC_DIR below from 1 to -1.
 *
 * STRAIGHT TUNING:
 *   DIST_PER_TICK_MM  - increase if undershoots, decrease if overshoots
 *   STRAFE_EFFICIENCY - increase if strafe undershoots, decrease if overshoots
 *   SPEED_NORMAL / SPEED_SLOW  - raise if motors stall, lower if overshoots
 *   Kp_sync / Ki_sync / Kd_sync - sync PID gains (start small)
 *
 * ROTATION TUNING:
 *   TICKS_90       - increase if under-rotates, decrease if over-rotates
 *   Kp_rot / Ki_rot / Kd_rot   - rotation PID gains
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ── Test sequence settings ─────────────────────────────────────────────
#define TEST_DISTANCE_CM 30.0f
#define PAUSE_MS 2000
#define START_DELAY_MS 3000

// ── Straight movement speeds (0–100 %) ────────────────────────────────
#define SPEED_NORMAL 50
#define SPEED_SLOW 25
#define SLOW_ZONE_PCT 10

// Speed % → m/s for sm_velocity_handler (matches library's mapPosRanges)
// velocity_m_s = speed_percent * sm_max_linear_speed / 100 = speed_percent * 0.011
#define SM_SPEED_RATIO 0.011f

// ── Wheel sync PID direction ───────────────────────────────────────────
// Robot curves RIGHT → right side (M1+M4) is faster.
// Try SYNC_DIR = 1 first. If curve gets WORSE switch to -1.
// If curve improves but not fully gone, also increase Kp_sync.
#define SYNC_DIR 1

// ── Rotation speed settings ───────────────────────────────────────────
// Uses drive(0, 0, w) with linear PWM mapping for adequate wheel torque.
//   ROT_W_FAST=3.0 → wheel speed 0.283 m/s → ~80% PWM
//   ROT_W_SLOW=1.5 → wheel speed 0.141 m/s → ~49% PWM
// Positive w = left pivot, negative w = right pivot.
#define ROT_W_FAST 3.0f   // fast phase (~80% PWM)
#define ROT_W_SLOW 1.5f   // slow phase (~50 PWM) — less inertia = less overshoot on stop
#define ROT_SLOW_PCT 35   // enter slow zone at last 35% — longer at low speed before stop
#define ROT_STOP_THRESH 5 // stop within ±5 ticks of target

// ── Encoder pin definitions ────────────────────────────────────────────
#define ENC_A_M1 5 // Front Right (FR)
#define ENC_B_M1 4
#define ENC_A_M2 19 // Front Left  (FL)
#define ENC_B_M2 18
#define ENC_A_M3 25 // Rear Left   (RL)
#define ENC_B_M3 23
#define ENC_A_M4 26 // Rear Right  (RR)
#define ENC_B_M4 27

// ── Direction polarity (flip to -1 if a motor ticks the wrong way) ─────
#define DIR_M1 1
#define DIR_M2 1
#define DIR_M3 1
#define DIR_M4 1

// ── Distance calibration ──────────────────────────────────────────────
#define TICKS_PER_REV 274
#define DIST_PER_TICK_MM 0.6879f
#define STRAFE_EFFICIENCY 0.75f

// ── Rotation calibration ──────────────────────────────────────────────
int TICKS_90 = 220; // ticks for 90° — fine-tune ±5 if off
                    // Fine-tune: +10 if under-rotates, -10 if over-rotates

// ── PID gains — Wheel sync FORWARD (do not change — already tuned) ────
float Kp_sync = 0.08f;
float Ki_sync = 0.010f;
float Kd_sync = 0.008f;
float MAX_W_SYNC = 0.4f;

// ── PID gains — Wheel sync BACKWARD (tune these independently) ────────
// SYNC_DIR_BWD = -1 because during backward (vx < 0), positive w increases
// the right-side wheel speed magnitude → makes the curve worse, not better.
// Flipping to -1 reverses the correction so it actually slows the right side.
// If backward curves MORE with -1, change back to 1 and raise Kp_sync_bwd.
#define SYNC_DIR_BWD -1
float Kp_sync_bwd = 0.06f;  // start low, raise until straight (try 0.02→0.06)
float Ki_sync_bwd = 0.006f; // raise if small residual curve remains
float Kd_sync_bwd = 0.008f; // raise if oscillates left-right
float MAX_W_SYNC_BWD = 0.4f;

// ── Encoder counters ───────────────────────────────────────────────────
volatile long tickM1 = 0, tickM2 = 0, tickM3 = 0, tickM4 = 0;

void IRAM_ATTR isrM1() { tickM1 += digitalRead(ENC_B_M1) ? DIR_M1 : -DIR_M1; }
void IRAM_ATTR isrM2() { tickM2 += digitalRead(ENC_B_M2) ? DIR_M2 : -DIR_M2; }
void IRAM_ATTR isrM3() { tickM3 += digitalRead(ENC_B_M3) ? DIR_M3 : -DIR_M3; }
void IRAM_ATTR isrM4() { tickM4 += digitalRead(ENC_B_M4) ? DIR_M4 : -DIR_M4; }

Smorphi_single robot;

void encoderBegin()
{
    pinMode(ENC_B_M1, INPUT_PULLUP);
    pinMode(ENC_A_M1, INPUT_PULLUP);
    pinMode(ENC_B_M2, INPUT_PULLUP);
    pinMode(ENC_A_M2, INPUT_PULLUP);
    pinMode(ENC_B_M3, INPUT_PULLUP);
    pinMode(ENC_A_M3, INPUT_PULLUP);
    pinMode(ENC_B_M4, INPUT_PULLUP);
    pinMode(ENC_A_M4, INPUT_PULLUP);
    attachInterrupt(ENC_A_M1, isrM1, RISING);
    attachInterrupt(ENC_A_M2, isrM2, RISING);
    attachInterrupt(ENC_A_M3, isrM3, RISING);
    attachInterrupt(ENC_A_M4, isrM4, RISING);
}

void clearTicks()
{
    noInterrupts();
    tickM1 = tickM2 = tickM3 = tickM4 = 0;
    interrupts();
}

void readTicks(long &t1, long &t2, long &t3, long &t4)
{
    noInterrupts();
    t1 = tickM1;
    t2 = tickM2;
    t3 = tickM3;
    t4 = tickM4;
    interrupts();
}

long avgAbsTicks()
{
    noInterrupts();
    long v = (abs(tickM1) + abs(tickM2) + abs(tickM3) + abs(tickM4)) / 4L;
    interrupts();
    return v;
}

// ── Shared PID struct ──────────────────────────────────────────────────
struct PID
{
    float kp, ki, kd;
    float integral, lastErr;
    unsigned long lastMs;

    void init(float p, float i, float d)
    {
        kp = p;
        ki = i;
        kd = d;
        integral = 0;
        lastErr = 0;
        lastMs = millis();
    }
    void reset()
    {
        integral = 0;
        lastErr = 0;
        lastMs = millis();
    }

    // Pass error directly (setpoint - input computed by caller)
    float compute(float error, float clamp = 500.0f)
    {
        unsigned long now = millis();
        float dt = (now - lastMs) / 1000.0f;
        if (dt < 0.001f)
            return kp * error;
        lastMs = now;
        integral += error * dt;
        integral = constrain(integral, -clamp, clamp);
        float deriv = (error - lastErr) / dt;
        lastErr = error;
        return kp * error + ki * integral + kd * deriv;
    }
} syncPID, syncPID_bwd;

// ── Drive motors via velocity handler (like MoveForward does internally)─
// Must call all three: sm_velocity_handler → sm_pwm_handler → MotorDirection
inline void drive(float vx, float vy, float w)
{
    robot.sm_velocity_handler(vx, vy, w);
    robot.sm_pwm_handler(0);
    robot.MotorDirection();
}

// ── FORWARD / BACKWARD ─────────────────────────────────────────────────
void moveForwardBackward(float targetCm, bool forward)
{
    float sign = forward ? 1.0f : -1.0f;
    float vNormal = sign * SPEED_NORMAL * SM_SPEED_RATIO; // m/s
    float vSlow = sign * SPEED_SLOW * SM_SPEED_RATIO;

    long targetTicks = (long)((targetCm * 10.0f) / DIST_PER_TICK_MM);
    long slowTicks = targetTicks * SLOW_ZONE_PCT / 100L;

    // Select PID instance and sync direction based on movement direction
    PID &pid = forward ? syncPID : syncPID_bwd;
    int syncDir = forward ? SYNC_DIR : SYNC_DIR_BWD;
    float maxW = forward ? MAX_W_SYNC : MAX_W_SYNC_BWD;

    clearTicks();
    pid.reset();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 300));
    bool slowing = false;
    float vx = vNormal;

    while (millis() - startMs < TIMEOUT)
    {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);

        long avg = (abs(t1) + abs(t2) + abs(t3) + abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0)
            break;

        if (!slowing && remaining <= slowTicks)
        {
            slowing = true;
            vx = vSlow;
        }

        // Sync PID: balance right side (FR+RR = M1+M4) vs left (FL+RL = M2+M3)
        long rightAvg = (abs(t1) + abs(t4)) / 2L;
        long leftAvg = (abs(t2) + abs(t3)) / 2L;
        float driftErr = (float)(rightAvg - leftAvg); // + when right is faster
        float w_corr = syncDir * pid.compute(driftErr);
        w_corr = constrain(w_corr, -maxW, maxW);

        drive(vx, 0.0f, w_corr);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}

// ── LEFT / RIGHT STRAFE ────────────────────────────────────────────────
void moveStrafe(float targetCm, bool leftStrafe)
{
    // MoveLeft uses mapPosRanges(Speed) → vy positive
    // MoveRight uses mapNegRanges(Speed) → vy negative
    float sign = leftStrafe ? 1.0f : -1.0f;
    float vyNormal = sign * SPEED_NORMAL * SM_SPEED_RATIO;
    float vySlow = sign * SPEED_SLOW * SM_SPEED_RATIO;

    long targetTicks = (long)((targetCm * 10.0f) / (DIST_PER_TICK_MM * STRAFE_EFFICIENCY));
    long slowTicks = targetTicks * SLOW_ZONE_PCT / 100L;

    clearTicks();
    syncPID.reset();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 400));
    bool slowing = false;
    float vy = vyNormal;

    while (millis() - startMs < TIMEOUT)
    {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);

        long avg = (abs(t1) + abs(t2) + abs(t3) + abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0)
            break;

        if (!slowing && remaining <= slowTicks)
        {
            slowing = true;
            vy = vySlow;
        }

        // Sync PID: balance front (FR+FL = M1+M2) vs rear (RL+RR = M3+M4)
        long frontAvg = (abs(t1) + abs(t2)) / 2L;
        long rearAvg = (abs(t3) + abs(t4)) / 2L;
        float driftErr = (float)(frontAvg - rearAvg); // + when front is faster
        float w_corr = SYNC_DIR * syncPID.compute(driftErr);
        w_corr = constrain(w_corr, -MAX_W_SYNC, MAX_W_SYNC);

        drive(0.0f, vy, w_corr);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}

// ── 2-SPEED ROTATION ──────────────────────────────────────────────────
// drive() called every 10ms — if any motor stalls it gets re-commanded
// immediately on the next iteration instead of staying stopped.
// Positive w = left pivot, negative w = right pivot.
void rotate(int targetTicks, bool pivotLeft)
{
    long slowTicks = (long)(targetTicks * ROT_SLOW_PCT / 100L);
    float wFast = pivotLeft ? ROT_W_FAST : -ROT_W_FAST;
    float wSlow = pivotLeft ? ROT_W_SLOW : -ROT_W_SLOW;

    clearTicks();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = 8000UL;

    while (millis() - startMs < TIMEOUT)
    {
        long remaining = targetTicks - avgAbsTicks();
        if (remaining <= ROT_STOP_THRESH)
            break;

        float w = (remaining <= slowTicks) ? wSlow : wFast;
        drive(0.0f, 0.0f, w);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}

// ── SETUP: runs the full sequence once ────────────────────────────────
void setup()
{
    robot.BeginSmorphi_single();
    encoderBegin();

    syncPID.init(Kp_sync, Ki_sync, Kd_sync);
    syncPID_bwd.init(Kp_sync_bwd, Ki_sync_bwd, Kd_sync_bwd);

    delay(START_DELAY_MS);

    // ── Straight movements ────────────────────────────────────────────
    moveForwardBackward(TEST_DISTANCE_CM, true); // Forward
    delay(PAUSE_MS);
    moveForwardBackward(TEST_DISTANCE_CM, true); // Forward
    delay(PAUSE_MS);
    moveForwardBackward(TEST_DISTANCE_CM, true); // Forward
    delay(PAUSE_MS);
    moveForwardBackward(TEST_DISTANCE_CM, true); // Forward
    delay(PAUSE_MS);
    moveForwardBackward(TEST_DISTANCE_CM, true); // Forward
    delay(PAUSE_MS);
    // moveForwardBackward(TEST_DISTANCE_CM, false);   // Backward
    // delay(PAUSE_MS);

    // moveStrafe(TEST_DISTANCE_CM, true);             // Strafe Left
    // delay(PAUSE_MS);

    // moveStrafe(TEST_DISTANCE_CM, false);            // Strafe Right
    // delay(PAUSE_MS);
    // moveForwardBackward(TEST_DISTANCE_CM, true);    // Forward
    // delay(PAUSE_MS);
    // // ── Rotations ─────────────────────────────────────────────────────
    rotate(TICKS_90, true); // Left  90°
    delay(PAUSE_MS);

    rotate(TICKS_90, false); // Right 90°
    delay(PAUSE_MS);

    // rotate(TICKS_90 * 2, true);                     // Left  180°
    // delay(PAUSE_MS);

    // rotate(TICKS_90 * 2, false);                    // Right 180°
    // delay(PAUSE_MS);
}

void loop()
{
    // sequence complete — robot stays stopped
}
