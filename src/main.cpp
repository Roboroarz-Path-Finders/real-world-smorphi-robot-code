/*
 * MAZE NAVIGATION — Smorphi Single (ESP32)
 *
 * Algorithm : left-hand wall following
 * Grid      : 6 × 6 cells, each 30 cm × 30 cm
 * Start     : cell (2, 0), heading North (toward positive Y)
 * Stop      : robot steps out of the grid (exit found), returns to (0,0)
 *             facing North, or MAX_STEPS safety limit is hit.
 *
 * Wall detection (robot centred in cell):
 *   wall present  ≈  8 cm  →  WALL_THRESHOLD_CM = 20 cm  →  hasWall = true
 *   open passage  ≈ 38–46 cm  (far wall of the next cell) →  hasWall = false
 *   timeout (-1)  > 103 cm                               →  hasWall = false
 *
 * Left-hand rule at each cell:
 *   1. Left open   → turn left,   step forward
 *   2. Front open  →              step forward
 *   3. Right open  → turn right,  step forward
 *   4. Dead end    → turn around, step forward
 *
 * ── Competition additions ────────────────────────────────────────────────
 *  HuskyLens  : on front-wall detection, backs up to 12 cm and scans for
 *               AprilTags (3 trained IDs) and Colors (2 trained IDs),
 *               then returns to 8 cm.  Vision is non-fatal: if the lens
 *               fails to connect, navigation continues unaffected.
 *  LEDs       : RED = GPIO 22, GREEN = GPIO 0.  Mission actions implemented
 *               in scanWall() and onCellArrival() — see below.
 *  Path log   : every visited cell is recorded (pathHistory[]).
 *  Detection  : every tag / color found is stored (wallDetections[]).
 *               Both logs are printed to Serial on stop.
 *               findDetectionAt(x,y) lets future task code look up a cell.
 *
 * ── PIN ASSIGNMENT NOTES ──────────────────────────────────────────────────
 *  HuskyLens uses a JST connector fixed to J5 (GPIO 16 RX, GPIO 17 TX).
 *  This creates a conflict with FRONT_TRIG which was on GPIO 17.
 *
 *  Free exposed output-capable pins on the board: GPIO 21, GPIO 22 (J8),
 *  and GPIO 0 (J2).  All others are taken by encoders or other sensors.
 *
 *  Resolution:
 *    FRONT_TRIG  → GPIO 21 (J8 breakout)  — move that one wire
 *    LED_A       → GPIO 22 (J8 breakout)
 *    LED_B       → GPIO  0 (J2 breakout)
 *
 *  GPIO 0 is the ESP32 boot-strapping pin.  Wire LED_B active-HIGH
 *  (anode → GPIO 0 → resistor → VCC is wrong; do: GPIO 0 → resistor →
 *  LED anode → LED cathode → GND).  GPIO 0 floats HIGH at boot so the
 *  LED turns on briefly; setup() immediately drives it LOW to turn it off.
 *  It never pulls LOW at boot, so normal boot mode is preserved.
 */

#include <Arduino.h>
#include <smorphi_single.h>
#include "HUSKYLENS.h"

// ═══════════════════════════════════════════════════════════════════════════
//  ULTRASONIC SENSORS
//  FRONT_TRIG moved to GPIO 21 (J8) — HuskyLens JST is fixed on GPIO 17.
// ═══════════════════════════════════════════════════════════════════════════
static const int FRONT_TRIG  = 21;   // J8 breakout — move TRIG wire here
static const int FRONT_ECHO  =  2;
static const int LEFT_TRIG   = 12;
static const int LEFT_ECHO   = 13;
static const int RIGHT_TRIG  = 14;
static const int RIGHT_ECHO  = 15;

static const unsigned long ECHO_TIMEOUT_US   = 6000UL;  // ≈103 cm max range
static const float         WALL_THRESHOLD_CM = 20.0f;   // < 20 cm → wall

float readDistanceCm(int trig, int echo)
{
    // Re-assert OUTPUT every call: the ESP32 I2C driver reclaims GPIO 21 (SDA)
    // after each motor command, so we must re-take it before each TRIG pulse.
    // Redundant but harmless for GPIO 12 / 14 (left / right TRIG).
    pinMode(trig, OUTPUT);
    digitalWrite(trig, LOW);
    delayMicroseconds(5);
    digitalWrite(trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig, LOW);
    unsigned long dur = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
    if (dur == 0) return -1.0f;
    return (dur * 0.0343f) / 2.0f;
}

inline bool hasWall(float d) { return d > 0.0f && d < WALL_THRESHOLD_CM; }

void setupUltrasonicPins()
{
    pinMode(FRONT_TRIG, OUTPUT); pinMode(FRONT_ECHO, INPUT);
    pinMode(LEFT_TRIG,  OUTPUT); pinMode(LEFT_ECHO,  INPUT);
    pinMode(RIGHT_TRIG, OUTPUT); pinMode(RIGHT_ECHO, INPUT);
    digitalWrite(FRONT_TRIG, LOW);
    digitalWrite(LEFT_TRIG,  LOW);
    digitalWrite(RIGHT_TRIG, LOW);
}

// ═══════════════════════════════════════════════════════════════════════════
//  HUSKYLENS — AprilTag (3 IDs) + Color (2 IDs) detection
//
//  Wiring : ESP32 GPIO 16 (RX2) ← HuskyLens TX
//           ESP32 GPIO 17 (TX2) → HuskyLens RX
//  HuskyLens setting: Protocol Type = Serial 9600
//
//  The init has a 4-second timeout; if the lens is absent or mis-wired the
//  robot continues navigating with huskyOk=false (vision calls are no-ops).
// ═══════════════════════════════════════════════════════════════════════════
static const int           HUSKY_RX_PIN        = 16;  // J5 — JST fixed
static const int           HUSKY_TX_PIN        = 17;  // J5 — JST fixed
static const uint32_t      HUSKY_BAUD          = 9600;
static const unsigned long HUSKY_SETTLE_MS     = 80UL;   // mode-switch settle
static const unsigned long HUSKY_INIT_TIMEOUT  = 4000UL;

HUSKYLENS      huskylens;
HardwareSerial huskySerial(2);
static bool    huskyOk = false;

// Holds the result of one wall-scan (both modes tried).
struct Detection
{
    bool    hasTag;
    uint8_t tagId;    // valid when hasTag = true
    bool    hasColor;
    uint8_t colorId;  // valid when hasColor = true
};

bool initHuskyLens()
{
    huskySerial.begin(HUSKY_BAUD, SERIAL_8N1, HUSKY_RX_PIN, HUSKY_TX_PIN);
    Serial.println("[husky] connecting...");
    unsigned long t0 = millis();
    while (millis() - t0 < HUSKY_INIT_TIMEOUT)
    {
        if (huskylens.begin(huskySerial))
        {
            huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
            Serial.println("[husky] ready");
            return true;
        }
        Serial.println("[husky] not responding, retrying...");
        delay(500);
    }
    Serial.println("[husky] WARNING: not found — vision disabled for this run");
    return false;
}

// ═══════════════════════════════════════════════════════════════════════════
//  LEDs
//  RED  = GPIO 22 (J8 breakout)
//  GREEN = GPIO 0 (J2 breakout — floats HIGH at boot, driven LOW in setup)
//  blinkLed() is blocking; only call between drive commands.
// ═══════════════════════════════════════════════════════════════════════════
static const int LED_RED_PIN   = 22;
static const int LED_GREEN_PIN =  0;

void ledSetup()
{
    pinMode(LED_RED_PIN,   OUTPUT);
    pinMode(LED_GREEN_PIN, OUTPUT);
    digitalWrite(LED_RED_PIN,   LOW);
    digitalWrite(LED_GREEN_PIN, LOW);
}

// Blocking blink — e.g. blinkLed(LED_GREEN_PIN, 3, 200, 200) → 3 × 200 ms flashes.
void blinkLed(int pin, int count, int onMs, int offMs)
{
    for (int i = 0; i < count; i++)
    {
        digitalWrite(pin, HIGH); delay(onMs);
        digitalWrite(pin, LOW);
        if (i < count - 1) delay(offMs);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  ROBOT & ENCODERS
// ═══════════════════════════════════════════════════════════════════════════
#define SM_SPEED_RATIO   0.011f

#define ENC_A_M1  5    // M1 = Front Right (FR)
#define ENC_B_M1  4
#define ENC_A_M2  19   // M2 = Front Left  (FL)
#define ENC_B_M2  18
#define ENC_A_M3  25   // M3 = Rear Left   (RL)
#define ENC_B_M3  23
#define ENC_A_M4  26   // M4 = Rear Right  (RR)
#define ENC_B_M4  27

#define DIR_M1  1
#define DIR_M2  1
#define DIR_M3  1
#define DIR_M4  1

#define DIST_PER_TICK_MM  0.6879f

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
    noInterrupts(); tickM1 = tickM2 = tickM3 = tickM4 = 0; interrupts();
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

// ═══════════════════════════════════════════════════════════════════════════
//  PID & DRIVE
// ═══════════════════════════════════════════════════════════════════════════
struct PID
{
    float kp, ki, kd, integral, lastErr;
    unsigned long lastMs;

    void init(float p, float i, float d)
    { kp=p; ki=i; kd=d; integral=0; lastErr=0; lastMs=millis(); }

    float compute(float err, float clamp=500.0f)
    {
        unsigned long now = millis();
        float dt = (now - lastMs) / 1000.0f;
        if (dt < 0.001f) return kp * err;
        lastMs = now;
        integral = constrain(integral + err * dt, -clamp, clamp);
        float deriv = (err - lastErr) / dt;
        lastErr = err;
        return kp * err + ki * integral + kd * deriv;
    }
};

inline void drive(float vx, float vy, float w)
{
    robot.sm_velocity_handler(vx, vy, w);
    robot.sm_pwm_handler(0);
    robot.MotorDirection();
}

// ═══════════════════════════════════════════════════════════════════════════
//  MOVEMENT — tuned values from prior calibration session
// ═══════════════════════════════════════════════════════════════════════════
void moveForward(float targetCm)
{
    const int   FWD_SPEED_NORMAL  = 50;
    const int   FWD_SPEED_SLOW    = 25;
    const int   FWD_SLOW_ZONE_PCT = 20;
    const int   FWD_RAMP_TICKS    = 25;   // slow-start ticks to avoid jerk
    const int   FWD_SYNC_DIR_LR   =  1;
    const float FWD_Kp            =  0.06f;
    const float FWD_Ki            =  0.005f;
    const float FWD_Kd            =  0.006f;
    const float FWD_MAX_W         =  0.4f;

    float vNormal     = FWD_SPEED_NORMAL * SM_SPEED_RATIO;
    float vSlow       = FWD_SPEED_SLOW   * SM_SPEED_RATIO;
    long  targetTicks = (long)((targetCm * 10.0f) / DIST_PER_TICK_MM);
    long  slowTicks   = targetTicks * FWD_SLOW_ZONE_PCT / 100L;

    PID pid;
    pid.init(FWD_Kp, FWD_Ki, FWD_Kd);
    clearTicks();

    unsigned long startMs = millis();
    unsigned long TIMEOUT = max(5000UL, (unsigned long)(targetCm * 300));
    float vx      = vSlow;
    bool  ramping = true;
    bool  slowing = false;

    while (millis() - startMs < TIMEOUT)
    {
        long t1, t2, t3, t4;
        readTicks(t1, t2, t3, t4);
        long avg       = (abs(t1)+abs(t2)+abs(t3)+abs(t4)) / 4L;
        long remaining = targetTicks - avg;
        if (remaining <= 0) break;
        if (ramping  && avg >= FWD_RAMP_TICKS)  { ramping = false; vx = vNormal; }
        if (!slowing && remaining <= slowTicks)  { slowing = true;  vx = vSlow;  }

        long  rightAvg = (abs(t1)+abs(t4)) / 2L;
        long  leftAvg  = (abs(t2)+abs(t3)) / 2L;
        float w_corr   = constrain(
            FWD_SYNC_DIR_LR * pid.compute((float)(rightAvg - leftAvg)),
            -FWD_MAX_W, FWD_MAX_W);
        drive(vx, 0.0f, w_corr);
        delay(10);
    }
    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    delay(600);
}

void rotate(int degrees, bool pivotLeft)
{
    const int   ROT_TICKS_90    = 217;
    const float ROT_W           =  6.0f;
    const int   ROT_STOP_THRESH =   5;

    int   targetTicks = ROT_TICKS_90 * degrees / 90;
    float w           = pivotLeft ? ROT_W : -ROT_W;
    clearTicks();

    unsigned long startMs = millis();
    while (millis() - startMs < 8000UL)
    {
        if (targetTicks - (int)avgAbsTicks() <= ROT_STOP_THRESH) break;
        drive(0.0f, 0.0f, w);
        delay(10);
    }
    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    delay(300);
}

// ═══════════════════════════════════════════════════════════════════════════
//  CENTERING HELPERS
// ═══════════════════════════════════════════════════════════════════════════

// ── Encoder-based tiny move: positive cm = forward, negative = backward ───
void moveSmall(float cm)
{
    if (fabsf(cm) < 0.3f) return;
    const float SPEED = 20.0f * SM_SPEED_RATIO;
    float vx  = (cm > 0.0f) ? SPEED : -SPEED;
    long  tgt = (long)(fabsf(cm) * 10.0f / DIST_PER_TICK_MM);
    clearTicks();
    unsigned long t0 = millis();
    while (millis() - t0 < 3000UL)
    {
        if ((long)avgAbsTicks() >= tgt) break;
        drive(vx, 0.0f, 0.0f);
        delay(10);
    }
    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    delay(300);
}

// ── Nudge until front sensor reads ~8 cm; up to 5 iterations ─────────────
static const float CENTER_TARGET_CM = 8.0f;
static const float CENTER_TOL_CM    = 1.5f;

void adjustToFrontWall()
{
    for (int i = 0; i < 5; i++)
    {
        float d = readDistanceCm(FRONT_TRIG, FRONT_ECHO);
        if (d <= 0.0f) return;
        float err = d - CENTER_TARGET_CM;
        if (fabsf(err) <= CENTER_TOL_CM) return;
        moveSmall(constrain(err, -5.0f, 5.0f));
        delay(100);
    }
}

// ── Strafe to centre between two lateral walls using PID ──────────────────
// Called only when !wallF && wallL && wallR.
// error = leftDist - rightDist:  +ve → too far right → strafe left.
// STRAFE_DIR: flip to -1 if the robot strafes the wrong way.
void centreInCorridor()
{
    const float CORR_Kp         =  0.04f;
    const float CORR_Ki         =  0.002f;
    const float CORR_Kd         =  0.003f;
    const float CORR_MAX_VY     =  0.22f;
    const float CORR_TOL_CM     =  1.5f;
    const int   STRAFE_DIR      =  1;       // flip to -1 if strafe inverted
    const unsigned long TIMEOUT =  2000UL;

    PID pid;
    pid.init(CORR_Kp, CORR_Ki, CORR_Kd);

    Serial.println("  [corridor] strafing to centre");

    unsigned long t0 = millis();
    while (millis() - t0 < TIMEOUT)
    {
        float ld = readDistanceCm(LEFT_TRIG,  LEFT_ECHO);  delay(20);
        float rd = readDistanceCm(RIGHT_TRIG, RIGHT_ECHO);

        if (ld <= 0.0f || rd <= 0.0f) break;

        float err = ld - rd;
        if (fabsf(err) <= CORR_TOL_CM) break;

        float vy = constrain(
            STRAFE_DIR * pid.compute(err),
            -CORR_MAX_VY, CORR_MAX_VY);
        drive(0.0f, vy, 0.0f);
        delay(20);
    }
    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    delay(200);
}

// ═══════════════════════════════════════════════════════════════════════════
//  NAVIGATION STATE
//  heading: 0=North(+Y)  1=East(+X)  2=South(-Y)  3=West(-X)
// ═══════════════════════════════════════════════════════════════════════════
static const int GRID_SIZE = 6;
static const int MAX_STEPS = 300;

static const int DX[4] = {  0,  1,  0, -1 };
static const int DY[4] = {  1,  0, -1,  0 };

static int  heading   = 0;
static int  posX      = 2;
static int  posY      = 0;
static int  stepCount = 0;
static bool started   = false;

// ── Mission state ─────────────────────────────────────────────────────────
static uint8_t casualtyTagId     = 0;     // AR tag ID from primary zone (1,2)
static bool    primaryZoneDone   = false; // true once (1,2) scan complete
static bool    hiddenInfernoDone = false; // true once hidden red square found
static bool    phase1Done        = false; // true once (1,2) reached — Phase 2 begins
static bool    phase2Done        = false; // true once all tasks found — Phase 3 begins

// ═══════════════════════════════════════════════════════════════════════════
//  PATH & DETECTION LOG
//
//  pathHistory[]    — every cell entered, in order (includes start).
//  wallDetections[] — sparse: only cells where a tag or color was found.
//
//  printPathSummary() is called automatically from stopForever().
//  findDetectionAt(x, y) lets competition task code locate any detection.
// ═══════════════════════════════════════════════════════════════════════════
struct PathStep
{
    int8_t x, y, heading;
};

struct WallDetection
{
    int8_t  x, y;
    uint8_t tagId;    // 0 = none
    uint8_t colorId;  // 0 = none
};

static PathStep     pathHistory[MAX_STEPS + 10];
static int          pathLength = 0;

static WallDetection wallDetections[30];
static int           wallDetectionCount = 0;

void recordStep(int x, int y, int h)
{
    if (pathLength < (int)(sizeof(pathHistory) / sizeof(pathHistory[0])))
        pathHistory[pathLength++] = { (int8_t)x, (int8_t)y, (int8_t)h };
}

void recordDetection(int x, int y, uint8_t tagId, uint8_t colorId)
{
    if (tagId == 0 && colorId == 0) return;   // nothing detected — skip
    if (wallDetectionCount < (int)(sizeof(wallDetections) / sizeof(wallDetections[0])))
        wallDetections[wallDetectionCount++] = { (int8_t)x, (int8_t)y, tagId, colorId };
    Serial.printf("  [log] detection at (%d,%d): tag=%d  color=%d\n",
                  x, y, tagId, colorId);
}

// Returns the most-recent detection record for cell (x, y), or nullptr.
const WallDetection* findDetectionAt(int x, int y)
{
    for (int i = wallDetectionCount - 1; i >= 0; --i)
        if (wallDetections[i].x == (int8_t)x && wallDetections[i].y == (int8_t)y)
            return &wallDetections[i];
    return nullptr;
}

void printPathSummary()
{
    Serial.printf("\n=== PATH HISTORY (%d cells) ===\n", pathLength);
    for (int i = 0; i < pathLength; i++)
        Serial.printf("  [%3d] (%d,%d) %c\n",
                      i, pathHistory[i].x, pathHistory[i].y,
                      "NESW"[pathHistory[i].heading]);

    Serial.printf("\n=== WALL DETECTIONS (%d) ===\n", wallDetectionCount);
    for (int i = 0; i < wallDetectionCount; i++)
        Serial.printf("  (%d,%d)  tag=%d  color=%d\n",
                      wallDetections[i].x, wallDetections[i].y,
                      wallDetections[i].tagId, wallDetections[i].colorId);
    Serial.println();
}

// ═══════════════════════════════════════════════════════════════════════════
//  WALL SCAN — HuskyLens scan triggered on every front-wall detection.
//
//  Sequence: back up 4 cm → color scan → tag scan → return 4 cm.
//
//  Mission actions (per task brief):
//
//  PRIMARY DISASTER ZONE (1,2) — first visit only:
//    Color detected  → RED LED on 2 s (red square confirmed)
//    Tag detected    → GREEN LED on 2 s; store tag ID as casualtyTagId
//
//  MID-LEVEL FIRES (any cell, scattered):
//    Tag ID == 7     → real fire → blink GREEN LED 3 × 200 ms
//    Tag ID == 6/8   → mirage   → NO LED (penalty for reacting)
//
//  HIDDEN INFERNO (first red-color find outside primary zone):
//    Color detected  → blink RED LED 3 × 200 ms; set hiddenInfernoDone
//
//  huskyOk=false → no-op; returns empty Detection (navigation unaffected).
// ═══════════════════════════════════════════════════════════════════════════
static const float SCAN_BACK_CM = 7.0f;   // 8 cm → 12 cm for wider FOV

Detection scanWall()
{
    Detection det = { false, 0, false, 0 };
    if (!huskyOk) return det;

    bool atPrimary = (posX == 1 && posY == 2 && !primaryZoneDone);

    // Step back to 12 cm from wall
    moveSmall(-SCAN_BACK_CM);
    delay(100);

    // ── Color scan ────────────────────────────────────────────────────────
    if (huskylens.writeAlgorithm(ALGORITHM_COLOR_RECOGNITION))
    {
        delay(HUSKY_SETTLE_MS);
        if (huskylens.request() && huskylens.isLearned() && huskylens.available())
        {
            HUSKYLENSResult r = huskylens.read();
            det.hasColor = true;
            det.colorId  = (uint8_t)r.ID;

            if (atPrimary)
            {
                // Red square at primary disaster zone → RED LED 2 s
                Serial.printf("  [scan] PRIMARY ZONE red color id=%d at (1,2)\n", det.colorId);
                digitalWrite(LED_RED_PIN, HIGH);
                delay(2000);
                digitalWrite(LED_RED_PIN, LOW);
            }
            else if (!hiddenInfernoDone)
            {
                // First red square found outside primary zone → hidden inferno
                hiddenInfernoDone = true;
                Serial.printf("  [scan] HIDDEN INFERNO color id=%d at (%d,%d)\n",
                              det.colorId, posX, posY);
                blinkLed(LED_RED_PIN, 3, 200, 200);
            }
            else
            {
                Serial.printf("  [scan] color id=%d at (%d,%d)\n", det.colorId, posX, posY);
            }
        }
        else { Serial.println("  [scan] no color"); }
    }

    // ── AR tag scan ───────────────────────────────────────────────────────
    if (huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION))
    {
        delay(HUSKY_SETTLE_MS);
        if (huskylens.request() && huskylens.isLearned() && huskylens.available())
        {
            HUSKYLENSResult r = huskylens.read();
            det.hasTag = true;
            det.tagId  = (uint8_t)r.ID;

            if (atPrimary)
            {
                // Primary disaster zone tag → store casualty count, GREEN LED 2 s
                casualtyTagId   = det.tagId;
                primaryZoneDone = true;
                Serial.printf("  [scan] PRIMARY ZONE tag id=%d → casualty count stored\n", det.tagId);
                digitalWrite(LED_GREEN_PIN, HIGH);
                delay(2000);
                digitalWrite(LED_GREEN_PIN, LOW);
            }
            else if (det.tagId == 7)
            {
                // Real mid-level fire → blink GREEN LED
                Serial.printf("  [scan] REAL FIRE tag id=7 at (%d,%d) — extinguished\n",
                              posX, posY);
                blinkLed(LED_GREEN_PIN, 3, 200, 200);
            }
            else if (det.tagId == 6 || det.tagId == 8)
            {
                // Mirage fire — NO LED reaction (penalty if we blink)
                Serial.printf("  [scan] MIRAGE tag id=%d at (%d,%d) — ignored\n",
                              det.tagId, posX, posY);
            }
            else
            {
                Serial.printf("  [scan] tag id=%d at (%d,%d)\n", det.tagId, posX, posY);
            }
        }
        else { Serial.println("  [scan] no tag"); }
    }

    // Return to 8 cm
    moveSmall(SCAN_BACK_CM);
    delay(100);

    // Restore default mode for next scan
    huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);

    return det;
}

// ═══════════════════════════════════════════════════════════════════════════
//  NAVIGATION HELPERS
// ═══════════════════════════════════════════════════════════════════════════
void stopForever(const char *reason)
{
    Serial.printf("=== STOPPED: %s ===\n", reason);
    Serial.printf("    Final position: (%d,%d) heading %c  steps=%d\n",
                  posX, posY, "NESW"[heading], stepCount);
    drive(0.0f, 0.0f, 0.0f);
    robot.stopSmorphi_single();
    printPathSummary();
    while (true) delay(1000);
}

void turnLeft()   { rotate( 90, true);  heading = (heading + 3) % 4; delay(200); }
void turnRight()  { rotate( 90, false); heading = (heading + 1) % 4; delay(200); }
void turnAround() { rotate(180, true);  heading = (heading + 2) % 4; delay(200); }

// ── Centre robot in cell before a turn when there is a front wall ─────────
void centreInCell(bool wallL, bool wallR)
{
    Serial.println("  [centre] front wall: adjusting");
    adjustToFrontWall();

    if (wallL)
    {
        Serial.println("  [centre] lateral: left wall");
        turnLeft();
        adjustToFrontWall();
        turnRight();
    }
    else if (!wallL && wallR)
    {
        Serial.println("  [centre] lateral: no left wall, using right wall");
        turnRight();
        adjustToFrontWall();
        turnLeft();
    }
    else
    {
        Serial.println("  [centre] no lateral walls, front alignment only");
    }
}

// ── Mission actions triggered on cell arrival ─────────────────────────────
// Called from stepForward() after posX/posY are updated.
//
//  (1,2) PRIMARY DISASTER ZONE — scan all 4 wall faces:
//    The AR tag + red square can be on any wall of this cell, so the robot
//    rotates a full 360° (in 90° steps), running a HuskyLens scan each time.
//    It stops rotating as soon as primaryZoneDone is set by scanWall().
//    Heading is restored to the pre-scan direction before returning.
//
//  (5,0) FIELD HOSPITAL — only after primaryZoneDone:
//    Blink GREEN LED exactly casualtyTagId times (one blink per casualty),
//    then stop the robot permanently.
void onCellArrival(int x, int y)
{
    // ── Primary disaster zone: scan only walls confirmed by ultrasonic ───────
    if (x == 1 && y == 2 && !primaryZoneDone && huskyOk)
    {
        Serial.println("  [mission] PRIMARY ZONE (1,2) — reading sensors");
        bool wF = hasWall(readDistanceCm(FRONT_TRIG, FRONT_ECHO));
        bool wL = hasWall(readDistanceCm(LEFT_TRIG,  LEFT_ECHO));
        bool wR = hasWall(readDistanceCm(RIGHT_TRIG, RIGHT_ECHO));
        Serial.printf("  [mission] walls: F=%d L=%d R=%d\n", wF, wL, wR);

        // Front wall — no rotation needed
        if (wF && !primaryZoneDone)
        {
            Serial.println("  [mission] scanning front wall");
            Detection det = scanWall();
            recordDetection(x, y, det.tagId, det.colorId);
        }

        // Left wall — turn left, scan, restore
        if (wL && !primaryZoneDone)
        {
            Serial.println("  [mission] scanning left wall");
            turnLeft();
            Detection det = scanWall();
            recordDetection(x, y, det.tagId, det.colorId);
            turnRight();
        }

        // Right wall — turn right, scan, restore
        if (wR && !primaryZoneDone)
        {
            Serial.println("  [mission] scanning right wall");
            turnRight();
            Detection det = scanWall();
            recordDetection(x, y, det.tagId, det.colorId);
            turnLeft();
        }

        if (!primaryZoneDone)
            Serial.println("  [mission] WARNING: primary zone tag not found on any detected wall");
    }

    // ── Field hospital: blink casualty count and stop ─────────────────────
    // Wait for BOTH primaryZoneDone AND hiddenInfernoDone before stopping.
    // This keeps the robot exploring in Phase 2 until it has found the
    // hidden inferno (and scanned mid-level fire tags along the way).
    // If (5,0) is visited before all tasks are complete, the robot passes
    // through and continues the left-hand exploration.
    if (x == 5 && y == 0 && primaryZoneDone && hiddenInfernoDone)
    {
        Serial.println("=== FIELD HOSPITAL (5,0) — all tasks complete ===");
        Serial.printf("    Blinking green LED %d time(s) — casualty count\n", casualtyTagId);
        delay(500);
        blinkLed(LED_GREEN_PIN, casualtyTagId, 500, 500);
        stopForever("MISSION COMPLETE");
    }
}

// ── Move one cell forward; record the arrival; check for exit ────────────
void stepForward()
{
    int nx = posX + DX[heading];
    int ny = posY + DY[heading];

    if (nx < 0 || nx >= GRID_SIZE || ny < 0 || ny >= GRID_SIZE)
    {
        moveForward(15.0f);   // drive halfway out so it's clearly through
        posX = nx; posY = ny;
        stopForever("EXIT FOUND");
    }

    moveForward(30.0f);
    posX = nx;
    posY = ny;
    ++stepCount;
    recordStep(posX, posY, heading);
    Serial.printf("[%3d] (%d,%d) %c\n", stepCount, posX, posY, "NESW"[heading]);
    onCellArrival(posX, posY);
}

// ── Read all three sensors and classify as wall / open ───────────────────
void readWalls(bool &wallF, bool &wallL, bool &wallR)
{
    float fd = readDistanceCm(FRONT_TRIG, FRONT_ECHO); delay(30);
    float ld = readDistanceCm(LEFT_TRIG,  LEFT_ECHO);  delay(30);
    float rd = readDistanceCm(RIGHT_TRIG, RIGHT_ECHO);

    wallF = hasWall(fd);
    wallL = hasWall(ld);
    wallR = hasWall(rd);

    Serial.printf("  F=%4.1f(%c) L=%4.1f(%c) R=%4.1f(%c)\n",
                  fd, wallF ? 'W' : '.',
                  ld, wallL ? 'W' : '.',
                  rd, wallR ? 'W' : '.');
}

// ═══════════════════════════════════════════════════════════════════════════
//  PHASE 1 HELPERS — goal-directed navigation to (1,2)
//
//  The maze layout is unknown, so true A* is not possible without a map.
//  Instead: at each step prefer the absolute heading that reduces Manhattan
//  distance to (1,2) most.  If that direction is blocked, fall back to one
//  left-hand-rule step to get around the obstacle.
// ═══════════════════════════════════════════════════════════════════════════

// Absolute heading (0=N,1=E,2=S,3=W) that best reduces Manhattan distance
// from (sx,sy) to (tx,ty).  Ties broken by preferring Y axis first.
int preferredHeading(int sx, int sy, int tx, int ty)
{
    int dx = tx - sx;
    int dy = ty - sy;
    if (abs(dy) >= abs(dx))
        return (dy >= 0) ? 0 : 2;   // North or South
    else
        return (dx >= 0) ? 1 : 3;   // East or West
}

// True if absolute heading 'dir' is blocked given sensor readings that are
// relative to the current robot heading.  No rear sensor — back = open.
bool wallInAbsDir(int dir, bool wallF, bool wallL, bool wallR)
{
    int rel = (dir - heading + 4) % 4;   // 0=front, 1=right, 2=back, 3=left
    switch (rel)
    {
        case 0:  return wallF;
        case 1:  return wallR;
        case 3:  return wallL;
        default: return false;            // rear — no sensor, assume open
    }
}

// Rotate to face an absolute heading via the shortest path.
void turnToAbsHeading(int target)
{
    int diff = (target - heading + 4) % 4;
    if      (diff == 1) turnRight();
    else if (diff == 2) turnAround();
    else if (diff == 3) turnLeft();
    // diff == 0 → already facing target, nothing to do
}

// ═══════════════════════════════════════════════════════════════════════════
//  SETUP & LOOP
// ═══════════════════════════════════════════════════════════════════════════
void setup()
{
    Serial.begin(115200);
    robot.BeginSmorphi_single();
    robot.sm_getShape();       // prime the I2C cache NOW — before GPIO 21 is taken as OUTPUT by setupUltrasonicPins()
    encoderBegin();
    setupUltrasonicPins();
    ledSetup();
    huskyOk = initHuskyLens();   // non-blocking timeout — safe if lens absent

    recordStep(2, 0, 0);         // log the starting cell

    delay(3000);   // placement window before first move
    Serial.println("=== MAZE NAVIGATION START ===");
    Serial.printf("    Grid %d×%d, cell 30 cm, start (2,0) heading North\n",
                  GRID_SIZE, GRID_SIZE);
    Serial.printf("    HuskyLens: %s\n", huskyOk ? "online" : "OFFLINE");
}

void loop()
{
    if (stepCount >= MAX_STEPS)
        stopForever("step limit reached");

    // Detect Phase 2 → Phase 3 transition: all tasks found, now go finish
    if (phase1Done && !phase2Done && primaryZoneDone && hiddenInfernoDone)
    {
        phase2Done = true;
        Serial.println("=== ALL TASKS COMPLETE — Phase 3: navigating to (5,0) ===");
    }

    started = true;

    bool wallF, wallL, wallR;
    readWalls(wallF, wallL, wallR);

    // ═════════════════════════════════════════════════════════════════════
    //  PHASE 1 — navigate directly to the primary disaster zone (1,2)
    //
    //  Prefer the heading that reduces Manhattan distance to (1,2).
    //  Fall back to left-hand rule for one step when blocked.
    //  No wall scanning — just reach (1,2) fast.
    // ═════════════════════════════════════════════════════════════════════
    if (!phase1Done)
    {
        if (posX == 1 && posY == 2)
        {
            Serial.println("=== PRIMARY ZONE (1,2) REACHED — Phase 2 begins ===");
            phase1Done = true;
            return;
        }

        int  pref        = preferredHeading(posX, posY, 1, 2);
        bool prefBlocked = wallInAbsDir(pref, wallF, wallL, wallR);

        if (!prefBlocked)
        {
            turnToAbsHeading(pref);
            stepForward();
        }
        else
        {
            if      (!wallL) { turnLeft();   stepForward(); }
            else if (!wallF) {               stepForward(); }
            else if (!wallR) { turnRight();  stepForward(); }
            else             { turnAround(); stepForward(); }
        }
        return;
    }

    // ═════════════════════════════════════════════════════════════════════
    //  PHASE 2 — left-hand maze exploration
    //
    //  Scans every front wall for mid-level fire tags and hidden inferno.
    //  Continues until both primaryZoneDone and hiddenInfernoDone are set,
    //  at which point phase2Done becomes true (checked above) and Phase 3
    //  takes over on the next loop() iteration.
    // ═════════════════════════════════════════════════════════════════════
    if (!phase2Done)
    {
        if (wallF)
        {
            centreInCell(wallL, wallR);
            Detection det = scanWall();
            recordDetection(posX, posY, det.tagId, det.colorId);
        }

        if (!wallF && wallL && wallR)
            centreInCorridor();

        if      (!wallL) { turnLeft();   stepForward(); }
        else if (!wallF) {               stepForward(); }
        else if (!wallR) { turnRight();  stepForward(); }
        else             { turnAround(); stepForward(); }
        return;
    }

    // ═════════════════════════════════════════════════════════════════════
    //  PHASE 3 — navigate directly to the field hospital (5,0)
    //
    //  Same goal-directed approach as Phase 1: prefer the heading that
    //  reduces Manhattan distance to (5,0); fall back to left-hand rule
    //  for one step when blocked.
    //  onCellArrival(5,0) fires when we step in and calls stopForever().
    // ═════════════════════════════════════════════════════════════════════
    {
        int  pref        = preferredHeading(posX, posY, 5, 0);
        bool prefBlocked = wallInAbsDir(pref, wallF, wallL, wallR);

        if (!prefBlocked)
        {
            turnToAbsHeading(pref);
            stepForward();
        }
        else
        {
            if      (!wallL) { turnLeft();   stepForward(); }
            else if (!wallF) {               stepForward(); }
            else if (!wallR) { turnRight();  stepForward(); }
            else             { turnAround(); stepForward(); }
        }
    }
}