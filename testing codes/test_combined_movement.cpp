/*
 * MAZE NAVIGATION — Smorphi Single (ESP32)
 *
 * Algorithm : left-hand wall following
 * Grid      : 6 × 6 cells, each 30 cm × 30 cm
 * Start     : cell (0, 0), heading North (toward positive Y)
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
 *  LEDs       : pin 21 (A) and pin 22 (B).  blinkLed() is provided;
 *               fill in the competition patterns when the task is revealed.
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
//  Pins 21 and 22 are unused in the current wiring; adjust if needed.
//  blinkLed() is blocking — call it from detection handlers only.
//  Fill in the competition patterns in loop() once the task is revealed.
// ═══════════════════════════════════════════════════════════════════════════
static const int LED_A_PIN = 22;   // J8 breakout
static const int LED_B_PIN =  0;   // J2 breakout (GPIO 0 — wire active-HIGH so it never pulls LOW at boot)

void ledSetup()
{
    pinMode(LED_A_PIN, OUTPUT);
    pinMode(LED_B_PIN, OUTPUT);
    digitalWrite(LED_A_PIN, LOW);
    digitalWrite(LED_B_PIN, LOW);
}

// Blocking blink.  Example: blinkLed(LED_A_PIN, 3, 200, 200) → 3 × 200 ms flashes.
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
static int  posX      = 0;
static int  posY      = 0;
static int  stepCount = 0;
static bool started   = false;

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
//  Sequence:
//    1. After centreInCell() robot is at 8 cm from the wall.
//    2. Back up SCAN_BACK_CM (4 cm) → now 12 cm — wider FOV.
//    3. Try AprilTag recognition.
//    4. Try Color recognition.
//    5. Return forward SCAN_BACK_CM → 8 cm.
//    6. Restore TAG mode as default.
//
//  If huskyOk=false (lens absent) this is a no-op and returns an empty
//  Detection, so nothing in the navigation path is affected.
// ═══════════════════════════════════════════════════════════════════════════
static const float SCAN_BACK_CM = 4.0f;   // 8 cm → 12 cm for wider FOV

Detection scanWall()
{
    Detection det = { false, 0, false, 0 };
    if (!huskyOk) return det;

    // Step back to 12 cm from wall
    moveSmall(-SCAN_BACK_CM);
    delay(100);

    // ── AprilTag scan ─────────────────────────────────────────────────────
    if (huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION))
    {
        delay(HUSKY_SETTLE_MS);
        if (huskylens.request() && huskylens.isLearned() && huskylens.available())
        {
            HUSKYLENSResult r = huskylens.read();
            det.hasTag = true;
            det.tagId  = (uint8_t)r.ID;
            Serial.printf("  [scan] AprilTag id=%d  at cell (%d,%d)\n",
                          det.tagId, posX, posY);
        }
        else
        {
            Serial.println("  [scan] no tag");
        }
    }

    // ── Color scan ────────────────────────────────────────────────────────
    if (huskylens.writeAlgorithm(ALGORITHM_COLOR_RECOGNITION))
    {
        delay(HUSKY_SETTLE_MS);
        if (huskylens.request() && huskylens.isLearned() && huskylens.available())
        {
            HUSKYLENSResult r = huskylens.read();
            det.hasColor = true;
            det.colorId  = (uint8_t)r.ID;
            Serial.printf("  [scan] Color id=%d  at cell (%d,%d)\n",
                          det.colorId, posX, posY);
        }
        else
        {
            Serial.println("  [scan] no color");
        }
    }

    // Return to 8 cm
    moveSmall(SCAN_BACK_CM);
    delay(100);

    // Restore default mode for next use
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
//  SETUP & LOOP
// ═══════════════════════════════════════════════════════════════════════════
void setup()
{
    Serial.begin(115200);
    robot.BeginSmorphi_single();
    encoderBegin();
    setupUltrasonicPins();
    ledSetup();
    huskyOk = initHuskyLens();   // non-blocking timeout — safe if lens absent

    recordStep(0, 0, 0);         // log the starting cell

    delay(3000);   // placement window before first move
    Serial.println("=== MAZE NAVIGATION START ===");
    Serial.printf("    Grid %d×%d, cell 30 cm, start (0,0) heading North\n",
                  GRID_SIZE, GRID_SIZE);
    Serial.printf("    HuskyLens: %s\n", huskyOk ? "online" : "OFFLINE");
}

void loop()
{
    // ── Termination checks ────────────────────────────────────────────────
    if (stepCount >= MAX_STEPS)
        stopForever("step limit reached");

    if (started && posX == 0 && posY == 0 && heading == 0)
        stopForever("returned to start");

    started = true;

    // ── Read walls ────────────────────────────────────────────────────────
    bool wallF, wallL, wallR;
    readWalls(wallF, wallL, wallR);

    // ── Front-wall: centre then scan ─────────────────────────────────────
    if (wallF)
    {
        centreInCell(wallL, wallR);              // align to 8 cm from wall

        Detection det = scanWall();              // back to 12 cm, scan, return
        recordDetection(posX, posY, det.tagId, det.colorId);

        // ── LED patterns — add here once the competition task is revealed ─
        // Example: if (det.hasTag)   blinkLed(LED_A_PIN, det.tagId,   200, 200);
        //          if (det.hasColor) blinkLed(LED_B_PIN, det.colorId, 200, 200);
    }

    // ── Corridor centering: strafe to equal distance from both walls ──────
    if (!wallF && wallL && wallR)
        centreInCorridor();

    // ── Left-hand rule ────────────────────────────────────────────────────
    if      (!wallL) { turnLeft();   stepForward(); }
    else if (!wallF) {               stepForward(); }
    else if (!wallR) { turnRight();  stepForward(); }
    else             { turnAround(); stepForward(); }
}
