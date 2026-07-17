/*
 * TEST COMBINED - STRAIGHT MOVEMENT (4-WHEEL SYNC PID) + ROTATION
 * Smorphi Single Robot - ESP32
 *
 * ── WHEEL SYNCHRONISATION ────────────────────────────────────────────────────
 *
 *  moveForward / moveBackward — one PID each:
 *    Drives w to balance right side (M1+M4) vs left side (M2+M3).
 *    vy is always zero — any non-zero vy on a mecanum robot causes sideways
 *    (diagonal) movement, which is exactly the wrong result here.
 *
 *  rotate — one PID:
 *    w IS the rotation command; using it for sync would change the target angle.
 *    Drives vx instead to shift speed between the two sides during a pivot:
 *      left pivot,  right leads → vx < 0 slows right and speeds left.
 *      right pivot, right leads → vx > 0 (pivotMult flips sign automatically).
 *
 * ── INDEPENDENCE ──────────────────────────────────────────────────────────────
 *   Every function declares its own tuning constants locally (const inside the
 *   function body) and stack-allocates its own PID objects.  Changing any number
 *   in one function has ZERO effect on any other function.
 *
 * ── LOOP SEQUENCE (repeating) ─────────────────────────────────────────────────
 *   Forward 25 cm → wait 1 s → Forward 25 cm → wait 1 s → Left 90° → wait 1 s
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ═══════════════════════════════════════════════════════════════════════════════
//  HARDWARE — shared infrastructure only (pins, calibration, robot object).
//  PID gains and speeds live INSIDE each function — never here.
// ═══════════════════════════════════════════════════════════════════════════════

#define START_DELAY_MS 3000

// speed_pct * SM_SPEED_RATIO = m/s sent to sm_velocity_handler
#define SM_SPEED_RATIO 0.011f

// ── Encoder pins ───────────────────────────────────────────────────────────────
#define ENC_A_M1  5    // M1 = Front Right (FR)
#define ENC_B_M1  4
#define ENC_A_M2  19   // M2 = Front Left  (FL)
#define ENC_B_M2  18
#define ENC_A_M3  25   // M3 = Rear Left   (RL)
#define ENC_B_M3  23
#define ENC_A_M4  26   // M4 = Rear Right  (RR)
#define ENC_B_M4  27

// flip to -1 for any motor that counts backwards
#define DIR_M1  1
#define DIR_M2  1
#define DIR_M3  1
#define DIR_M4  1

// ── Distance / rotation calibration ───────────────────────────────────────────
#define TICKS_PER_REV     274
#define DIST_PER_TICK_MM  0.6879f   // increase if undershoots, decrease if overshoots
#define STRAFE_EFFICIENCY 0.75f     // increase if strafe undershoots

// ── Encoder counters ───────────────────────────────────────────────────────────
volatile long tickM1 = 0, tickM2 = 0, tickM3 = 0, tickM4 = 0;

void IRAM_ATTR isrM1() { tickM1 += digitalRead(ENC_B_M1) ? DIR_M1 : -DIR_M1; }
void IRAM_ATTR isrM2() { tickM2 += digitalRead(ENC_B_M2) ? DIR_M2 : -DIR_M2; }
void IRAM_ATTR isrM3() { tickM3 += digitalRead(ENC_B_M3) ? DIR_M3 : -DIR_M3; }
void IRAM_ATTR isrM4() { tickM4 += digitalRead(ENC_B_M4) ? DIR_M4 : -DIR_M4; }

Smorphi_single robot;

void encoderBegin()
{
    pinMode(ENC_B_M1, INPUT_PULLUP); pinMode(ENC_A_M1, INPUT_PULLUP);
    pinMode(ENC_B_M2, INPUT_PULLUP); pinMode(ENC_A_M2, INPUT_PULLUP);
    pinMode(ENC_B_M3, INPUT_PULLUP); pinMode(ENC_A_M3, INPUT_PULLUP);
    pinMode(ENC_B_M4, INPUT_PULLUP); pinMode(ENC_A_M4, INPUT_PULLUP);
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
    t1 = tickM1; t2 = tickM2; t3 = tickM3; t4 = tickM4;
    interrupts();
}

long avgAbsTicks()
{
    noInterrupts();
    long v = (abs(tickM1) + abs(tickM2) + abs(tickM3) + abs(tickM4)) / 4L;
    interrupts();
    return v;
}

// ── PID struct — no global instances; each function creates its own on the stack ─
struct PID
{
    float kp, ki, kd;
    float integral, lastErr;
    unsigned long lastMs;

    void init(float p, float i, float d)
    {
        kp = p; ki = i; kd = d;
        integral = 0; lastErr = 0; lastMs = millis();
    }

    float compute(float error, float clamp = 500.0f)
    {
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
};

// library requires all three calls every iteration
inline void drive(float vx, float vy, float w)
{
    robot.sm_velocity_handler(vx, vy, w);
    robot.sm_pwm_handler(0);
    robot.MotorDirection();
}


// ═══════════════════════════════════════════════════════════════════════════════
//  moveForward  —  self-contained; modifying anything here cannot affect any
//                  other function.
//
//  SYNC: one PID drives w to balance right side (M1+M4) vs left side (M2+M3).
//  vy is always 0 — any non-zero vy during forward motion causes the mecanum
//  robot to strafe sideways, which is what made it go diagonally.
//
//  TUNING:
//    FWD_SPEED_NORMAL   — cruise speed (0-100%).  Raise if motors stall.
//    FWD_SPEED_SLOW     — deceleration speed.
//    FWD_SLOW_ZONE_PCT  — last N% of ticks where slow speed activates.
//                         Raise (e.g. 20→30) if it overshoots the target.
//    FWD_SYNC_DIR_LR    — 1 or -1.  Flip if left-right drift gets WORSE.
//    FWD_Kp / Ki / Kd   — PID gains.  Raise Kp if residual drift remains;
//                         raise Ki for slow steady-state curve; raise Kd
//                         if it oscillates left-right.
//    FWD_MAX_W          — correction clamp for w.  Keep ≤ 0.5.
// ═══════════════════════════════════════════════════════════════════════════════
void moveForward(float targetCm)
{
    // ── Speed ──────────────────────────────────────────────────────────────
    const int FWD_SPEED_NORMAL  = 50;
    const int FWD_SPEED_SLOW    = 25;
    const int FWD_SLOW_ZONE_PCT = 20;

    // ── Left-Right sync via w ───────────────────────────────────────────────
    // Error = rightAvg - leftAvg  (M1+M4 vs M2+M3).  Positive → right faster.
    //
    // FWD_SYNC_DIR_LR = 1: the robot's natural drift is RIGHT.  SYNC_DIR=1
    // applies a correction that pushes LEFT to counteract it.
    //   curves right → Kp too low:  raise by 0.01 steps (try 0.07, 0.08…)
    //   curves left  → Kp too high: lower by 0.01 steps (try 0.05, 0.04…)
    const int   FWD_SYNC_DIR_LR  =  1;
    const float FWD_Kp           =  0.06f;
    const float FWD_Ki           =  0.005f;
    const float FWD_Kd           =  0.006f;
    const float FWD_MAX_W        =  0.4f;

    // ── Motion ─────────────────────────────────────────────────────────────
    float vNormal     = FWD_SPEED_NORMAL * SM_SPEED_RATIO;
    float vSlow       = FWD_SPEED_SLOW   * SM_SPEED_RATIO;
    long  targetTicks = (long)((targetCm * 10.0f) / DIST_PER_TICK_MM);
    long  slowTicks   = targetTicks * FWD_SLOW_ZONE_PCT / 100L;

    PID pid;
    pid.init(FWD_Kp, FWD_Ki, FWD_Kd);
    clearTicks();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 300));
    float vx = vNormal;
    bool  slowing = false;

    while (millis() - startMs < TIMEOUT)
    {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);

        long avg       = (abs(t1) + abs(t2) + abs(t3) + abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0) break;
        if (!slowing && remaining <= slowTicks) { slowing = true; vx = vSlow; }

        // Left-right sync (w only — vy must stay 0 to prevent diagonal drift)
        long  rightAvg = (abs(t1) + abs(t4)) / 2L;   // M1+M4  (FR+RR)
        long  leftAvg  = (abs(t2) + abs(t3)) / 2L;   // M2+M3  (FL+RL)
        float w_corr   = FWD_SYNC_DIR_LR * pid.compute((float)(rightAvg - leftAvg));
        w_corr = constrain(w_corr, -FWD_MAX_W, FWD_MAX_W);

        drive(vx, 0.0f, w_corr);
        delay(10);
    }

    // Explicitly zero all velocity before cutting power so the library's
    // internal state is cleared — stopSmorphi_single alone only cuts power
    // and the robot coasts.  The 600 ms gives enough time to fully stop.
    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    delay(600);
}


// ═══════════════════════════════════════════════════════════════════════════════
//  moveBackward  —  self-contained; modifying anything here cannot affect any
//                   other function.
//
//  SYNC: same single-PID-via-w approach as moveForward.
//  vy is always 0 — any non-zero vy causes diagonal movement.
//
//  BWD_SYNC_DIR_LR = -1 because when vx < 0 the w sign effect reverses:
//    positive w during backward INCREASES right-side backward speed instead
//    of decreasing it, so the correction sign must be negated vs forward.
//    Flip to +1 if left-right drift gets WORSE.
// ═══════════════════════════════════════════════════════════════════════════════
void moveBackward(float targetCm)
{
    // ── Speed ──────────────────────────────────────────────────────────────
    const int BWD_SPEED_NORMAL  = 50;
    const int BWD_SPEED_SLOW    = 25;
    const int BWD_SLOW_ZONE_PCT = 20;

    // ── Left-Right sync via w ───────────────────────────────────────────────
    // BWD_SYNC_DIR_LR = -1: during backward (vx < 0), positive w increases
    // the right-side backward speed magnitude, opposite of forward — so flip.
    const int   BWD_SYNC_DIR_LR  = -1;
    const float BWD_Kp           =  0.06f;
    const float BWD_Ki           =  0.006f;
    const float BWD_Kd           =  0.008f;
    const float BWD_MAX_W        =  0.4f;

    // ── Motion ─────────────────────────────────────────────────────────────
    float vNormal     = -BWD_SPEED_NORMAL * SM_SPEED_RATIO;   // negative = reverse
    float vSlow       = -BWD_SPEED_SLOW   * SM_SPEED_RATIO;
    long  targetTicks = (long)((targetCm * 10.0f) / DIST_PER_TICK_MM);
    long  slowTicks   = targetTicks * BWD_SLOW_ZONE_PCT / 100L;

    PID pid;
    pid.init(BWD_Kp, BWD_Ki, BWD_Kd);
    clearTicks();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 300));
    float vx = vNormal;
    bool  slowing = false;

    while (millis() - startMs < TIMEOUT)
    {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);

        long avg       = (abs(t1) + abs(t2) + abs(t3) + abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0) break;
        if (!slowing && remaining <= slowTicks) { slowing = true; vx = vSlow; }

        // Left-right sync (w only — vy must stay 0 to prevent diagonal drift)
        long  rightAvg = (abs(t1) + abs(t4)) / 2L;   // M1+M4  (FR+RR)
        long  leftAvg  = (abs(t2) + abs(t3)) / 2L;   // M2+M3  (FL+RL)
        float w_corr   = BWD_SYNC_DIR_LR * pid.compute((float)(rightAvg - leftAvg));
        w_corr = constrain(w_corr, -BWD_MAX_W, BWD_MAX_W);

        drive(vx, 0.0f, w_corr);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}


// ═══════════════════════════════════════════════════════════════════════════════
//  moveStrafe  —  self-contained; modifying anything here cannot affect any
//                 other function.
// ═══════════════════════════════════════════════════════════════════════════════
void moveStrafe(float targetCm, bool leftStrafe)
{
    // ── Speed ──────────────────────────────────────────────────────────────
    const int STR_SPEED_NORMAL  = 50;
    const int STR_SPEED_SLOW    = 25;
    const int STR_SLOW_ZONE_PCT = 20;

    // ── PID — Front-Rear sync via w ────────────────────────────────────────
    // During strafe, w shifts front vs rear speed. Flip STR_SYNC_DIR_FR if worse.
    const int   STR_SYNC_DIR_FR  =  1;
    const float STR_Kp_FR        =  0.08f;
    const float STR_Ki_FR        =  0.010f;
    const float STR_Kd_FR        =  0.008f;
    const float STR_MAX_W        =  0.4f;

    // ── Motion ─────────────────────────────────────────────────────────────
    float sign       = leftStrafe ? 1.0f : -1.0f;
    float vyNormal   = sign * STR_SPEED_NORMAL * SM_SPEED_RATIO;
    float vySlow     = sign * STR_SPEED_SLOW   * SM_SPEED_RATIO;
    long  targetTicks = (long)((targetCm * 10.0f) / (DIST_PER_TICK_MM * STRAFE_EFFICIENCY));
    long  slowTicks   = targetTicks * STR_SLOW_ZONE_PCT / 100L;

    PID pid_fr;
    pid_fr.init(STR_Kp_FR, STR_Ki_FR, STR_Kd_FR);
    clearTicks();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 400));
    float vy = vyNormal;
    bool  slowing = false;

    while (millis() - startMs < TIMEOUT)
    {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);

        long avg       = (abs(t1) + abs(t2) + abs(t3) + abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0) break;
        if (!slowing && remaining <= slowTicks) { slowing = true; vy = vySlow; }

        // PID — front (M1+M2) vs rear (M3+M4)
        long  frontAvg = (abs(t1) + abs(t2)) / 2L;
        long  rearAvg  = (abs(t3) + abs(t4)) / 2L;
        float w_corr   = STR_SYNC_DIR_FR * pid_fr.compute((float)(frontAvg - rearAvg));
        w_corr = constrain(w_corr, -STR_MAX_W, STR_MAX_W);

        drive(0.0f, vy, w_corr);
        delay(10);
    }

    robot.stopSmorphi_single();
    delay(300);
}


// ═══════════════════════════════════════════════════════════════════════════════
//  rotate  —  self-contained; modifying anything here cannot affect any other
//             function.
//
//  Uses drive(0, 0, ±w) — sm_velocity_handler computes FL/RL → BACKWARD and
//  FR/RR → FORWARD for left, giving true 4-wheel in-place rotation.
//  Single constant speed throughout — no slow-down phase.
//
//  TUNING:
//    ROT_TICKS_90    — encoder ticks for a 90° turn.  Raise if it under-
//                      rotates, lower if it over-rotates.  75° with old 220
//                      → scaled to 265 (220 × 90/75).
//    ROT_W           — rotation speed (w parameter to drive).
//                      w=6.0 → ~141 PWM.  Lower if it overshoots; raise if
//                      wheels stall.
//    ROT_STOP_THRESH — accept as done within ±N ticks of target.
// ═══════════════════════════════════════════════════════════════════════════════
void rotate(int degrees, bool pivotLeft)
{
    // ── Calibration ────────────────────────────────────────────────────────
    const int   ROT_TICKS_90    = 217;   // +10 if under-rotates, -10 if over-rotates
    const float ROT_W           =  6.0f; // lower if overshoots, raise if stalls
    const int   ROT_STOP_THRESH =   5;   // stop within ±N ticks of target

    // ── Motion ─────────────────────────────────────────────────────────────
    int  targetTicks = ROT_TICKS_90 * degrees / 90;
    float w = pivotLeft ? ROT_W : -ROT_W;

    clearTicks();

    unsigned long startMs = millis();
    const unsigned long TIMEOUT = 8000UL;

    while (millis() - startMs < TIMEOUT)
    {
        if (targetTicks - avgAbsTicks() <= ROT_STOP_THRESH) break;
        drive(0.0f, 0.0f, w);   // FL+RL backward, FR+RR forward — all 4 wheels
        delay(10);
    }

    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    delay(300);
}


// ═══════════════════════════════════════════════════════════════════════════════
//  Setup & Loop
// ═══════════════════════════════════════════════════════════════════════════════

void setup()
{
    robot.BeginSmorphi_single();
    encoderBegin();
    delay(START_DELAY_MS);
}

void loop()
{
    moveForward(30.0f);
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    rotate(90, false);   // right 90°
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    rotate(90, true);   // left 90°
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    rotate(90, false);   // right 90°
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    moveForward(30.0f);
    delay(1000);

    rotate(90, true);   // left 90°
    delay(1000);
}
 