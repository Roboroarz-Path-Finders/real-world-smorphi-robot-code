/*
 * TEST 3 - EXACT 90-DEGREE ROTATION WITH PID
 * Smorphi Single Robot - ESP32
 *
 * TO USE:  Copy this file to src/main.cpp, build & upload.
 *          Robot waits START_DELAY_MS then runs the sequence once.
 *
 * SEQUENCE (auto, runs once after boot):
 *   Left 90° → pause → Right 90° → pause → Left 180° → pause → Right 180°
 *
 * CALIBRATION CONSTANTS TO TUNE:
 *   TICKS_90   - increase if robot under-rotates, decrease if over-rotates
 *   Kp/Ki/Kd   - PID gains; start P-only (Ki=0, Kd=0), add others if needed
 *   SPEED_MAX  - lower if overshooting, raise if stalling
 *
 * THEORY:
 *   TICKS_PER_REV = 274 (measured actual; theoretical 45×13=585)
 *   DIST_PER_TICK = 2π × 30mm / 274 = 0.688 mm/tick
 *   TURNING_RADIUS = √(l_x² + l_y²) = √(59.25² + 35²) = 68.82 mm
 *   ARC_FOR_90DEG = π/2 × 68.82 = 108.1 mm
 *   TICKS_FOR_90DEG = 108.1 / 0.688 ≈ 157 ticks
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ── Test sequence settings ─────────────────────────────────────────────
#define PAUSE_MS        2000    // pause between rotations (ms)
#define START_DELAY_MS  3000    // wait after boot before moving

// ── Encoder pin definitions ──────────────────────────────────────────
#define ENC_A_M1   5
#define ENC_B_M1   4
#define ENC_A_M2  19
#define ENC_B_M2  18
#define ENC_A_M3  25
#define ENC_B_M3  23
#define ENC_A_M4  26
#define ENC_B_M4  27

// ── Direction polarity (flip to -1 if ticks go wrong way) ────────────
#define DIR_M1  1
#define DIR_M2  1
#define DIR_M3  1
#define DIR_M4  1

// ── Wheel / robot geometry constants ─────────────────────────────────
#define TICKS_PER_REV   274         // Measured actual (theoretical 45×13=585)
#define DIST_PER_TICK   0.6879f     // 2π×30mm / 274

// ── Rotation calibration ──────────────────────────────────────────────
// Adjust until robot turns exactly 90°. See THEORY in header above.
int TICKS_90 = 157;

// ── PID gains (tune these) ────────────────────────────────────────────
float Kp = 0.25f;   // Proportional — main driver
float Ki = 0.08f;   // Integral     — removes steady-state error
float Kd = 0.015f;  // Derivative   — dampens oscillation

// ── Speed limits ──────────────────────────────────────────────────────
#define SPEED_MAX   75    // max speed % to avoid overshoot
#define SPEED_MIN   18    // min speed % to keep motors turning
#define STOP_THRESH  5    // stop within this many ticks of target

// ── Encoder tick counters ─────────────────────────────────────────────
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
    long t = (abs(tickM1) + abs(tickM2) + abs(tickM3) + abs(tickM4)) / 4L;
    interrupts();
    return t;
}

// ── Simple PID state ──────────────────────────────────────────────────
struct PIDState {
    float integral;
    float lastError;
    unsigned long lastTime;

    void reset() { integral = 0; lastError = 0; lastTime = millis(); }

    float compute(float setpoint, float input) {
        unsigned long now = millis();
        float dt = (now - lastTime) / 1000.0f;
        if (dt <= 0.001f) return 0;
        lastTime = now;

        float error = setpoint - input;
        integral += error * dt;
        integral = constrain(integral, -200.0f, 200.0f);
        float derivative = (error - lastError) / dt;
        lastError = error;

        return Kp * error + Ki * integral + Kd * derivative;
    }
} pid;

// ── Execute one rotation ──────────────────────────────────────────────
void rotate(int targetTicks, bool pivotLeft) {
    clearTicks();
    pid.reset();

    unsigned long startMs = millis();
    const unsigned long TIMEOUT_MS = 5000;
    int stuckCount = 0;
    long lastTickCheck = 0;

    while (true) {
        long current = avgAbsTicks();
        float error  = targetTicks - current;

        if (fabsf(error) <= STOP_THRESH) {
            robot.stopSmorphi_single();
            break;
        }

        float pidOut  = pid.compute((float)targetTicks, (float)current);
        bool reversed = pidOut < 0;
        int spd = (int)constrain(fabsf(pidOut), SPEED_MIN, SPEED_MAX);

        if (!reversed) {
            if (pivotLeft) robot.CenterPivotLeft(spd);
            else           robot.CenterPivotRight(spd);
        } else {
            if (pivotLeft) robot.CenterPivotRight(spd);
            else           robot.CenterPivotLeft(spd);
        }

        // Stuck detection
        if (millis() - startMs > 500) {
            if (abs(current - lastTickCheck) < 3) {
                if (++stuckCount > 5) { robot.stopSmorphi_single(); break; }
            } else {
                stuckCount = 0;
            }
        }
        lastTickCheck = current;

        if (millis() - startMs > TIMEOUT_MS) {
            robot.stopSmorphi_single();
            break;
        }

        delay(20);
    }

    delay(300);
}

// ── SETUP: runs the full test sequence once ────────────────────────────
void setup() {
    robot.BeginSmorphi_single();
    encoderBegin();

    delay(START_DELAY_MS);

    rotate(TICKS_90,     true);   // Left  90°
    delay(PAUSE_MS);

    rotate(TICKS_90,     false);  // Right 90°
    delay(PAUSE_MS);

    rotate(TICKS_90 * 2, true);   // Left  180°
    delay(PAUSE_MS);

    rotate(TICKS_90 * 2, false);  // Right 180°
    delay(PAUSE_MS);
}

void loop() {
    // sequence complete — robot stays stopped
}
