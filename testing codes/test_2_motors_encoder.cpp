/*
 * TEST 2 - MOTOR MOVEMENTS WITH ENCODER FEEDBACK
 * Smorphi Single Robot - ESP32
 *
 * PURPOSE: Verify each movement direction works correctly and encoders
 *          confirm the expected tick pattern for each direction.
 *
 * TO USE:  Copy this file to src/main.cpp, then build & upload.
 *
 * EXPECTED ENCODER PATTERN:
 *   Forward  → M1+  M2+  M3+  M4+   (all positive)
 *   Backward → M1-  M2-  M3-  M4-   (all negative)
 *   Left     → M1-  M2+  M3-  M4+   (FR/RL back, FL/RR fwd)
 *   Right    → M1+  M2-  M3+  M4-   (FR/RL fwd, FL/RR back)
 *   PivotL   → M1-  M2+  M3+  M4-   (right back, left fwd)
 *   PivotR   → M1+  M2-  M3-  M4+   (right fwd, left back)
 *
 * SERIAL COMMANDS (115200 baud):
 *   1 = Run auto-sequence (all 6 directions, 2s each)
 *   F/B/L/R/P/Q = Individual move (3 seconds then stop + report)
 *   C = Clear encoder counts
 *
 * NOTE: If signs don't match expected, adjust DIR_Mx polarity defines.
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ── Encoder pin definitions ──────────────────────────────────────────
#define ENC_A_M1   5   // Front Right  (FR)
#define ENC_B_M1   4
#define ENC_A_M2  19   // Front Left   (FL)
#define ENC_B_M2  18
#define ENC_A_M3  25   // Rear Left    (RL)
#define ENC_B_M3  23
#define ENC_A_M4  26   // Rear Right   (RR)
#define ENC_B_M4  27

// ── Direction polarity (flip to -1 if ticks go wrong way) ────────────
#define DIR_M1  1
#define DIR_M2  1
#define DIR_M3  1
#define DIR_M4  1

// ── Wheel geometry ────────────────────────────────────────────────────
#define TICKS_PER_REV     274       // Measured actual (theoretical 45×13=585)
#define DIST_PER_TICK_MM  0.6879f   // 2π×30mm / 274

// ── Test parameters ───────────────────────────────────────────────────
#define TEST_SPEED   50     // 0-100 % speed for each movement
#define TEST_TIME_MS 2000   // ms to run each direction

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

void readTicks(long &t1, long &t2, long &t3, long &t4) {
    noInterrupts();
    t1 = tickM1; t2 = tickM2; t3 = tickM3; t4 = tickM4;
    interrupts();
}

// ── Print report after a movement test ───────────────────────────────
void printReport(const char* moveName,
                 const char* expectedPattern,
                 long t1, long t2, long t3, long t4)
{
    Serial.println(F("══════════════════════════════════════════════════"));
    Serial.printf("MOVEMENT: %s\n", moveName);
    Serial.printf("Expected: %s\n", expectedPattern);
    Serial.println(F("--------------------------------------------------"));
    Serial.printf("  M1 FR: %+6ld ticks  | %+7.1f mm  | %s\n",
        t1, t1*DIST_PER_TICK_MM, t1>0?"FWD":t1<0?"REV":"STOP");
    Serial.printf("  M2 FL: %+6ld ticks  | %+7.1f mm  | %s\n",
        t2, t2*DIST_PER_TICK_MM, t2>0?"FWD":t2<0?"REV":"STOP");
    Serial.printf("  M3 RL: %+6ld ticks  | %+7.1f mm  | %s\n",
        t3, t3*DIST_PER_TICK_MM, t3>0?"FWD":t3<0?"REV":"STOP");
    Serial.printf("  M4 RR: %+6ld ticks  | %+7.1f mm  | %s\n",
        t4, t4*DIST_PER_TICK_MM, t4>0?"FWD":t4<0?"REV":"STOP");

    long avgAbs = (abs(t1)+abs(t2)+abs(t3)+abs(t4))/4;
    float distMm = avgAbs * DIST_PER_TICK_MM;
    float rps = (float)avgAbs / TICKS_PER_REV / (TEST_TIME_MS/1000.0f);
    float speedMms = rps * 2.0f * 3.14159f * 30.0f;
    Serial.printf("  Avg abs: %ld ticks | %.1f mm | %.2f RPS | %.1f mm/s\n",
        avgAbs, distMm, rps, speedMms);

    // Simple pass/fail: check signs match expected
    // (Just directional - actual magnitudes may vary)
    Serial.println(F("══════════════════════════════════════════════════\n"));
}

// ── Run one movement direction and report ─────────────────────────────
void runTest(const char* name, const char* expected, int motorCmd) {
    Serial.printf("\n>> Starting: %s (%d ms at speed %d%%)\n", name, TEST_TIME_MS, TEST_SPEED);
    delay(500);
    clearTicks();

    switch (motorCmd) {
        case 1: robot.MoveForward(TEST_SPEED);      break;
        case 2: robot.MoveBackward(TEST_SPEED);     break;
        case 3: robot.MoveLeft(TEST_SPEED);         break;
        case 4: robot.MoveRight(TEST_SPEED);        break;
        case 5: robot.CenterPivotLeft(TEST_SPEED);  break;
        case 6: robot.CenterPivotRight(TEST_SPEED); break;
    }

    delay(TEST_TIME_MS);
    robot.stopSmorphi_single();
    delay(200);

    long t1, t2, t3, t4;
    readTicks(t1, t2, t3, t4);
    printReport(name, expected, t1, t2, t3, t4);
}

// ── Full auto sequence ────────────────────────────────────────────────
void runAutoSequence() {
    Serial.println(F("\n========== AUTO TEST SEQUENCE START ==========\n"));
    runTest("FORWARD",     "M1+ M2+ M3+ M4+", 1);  delay(1000);
    runTest("BACKWARD",    "M1- M2- M3- M4-", 2);  delay(1000);
    runTest("STRAFE LEFT", "M1- M2+ M3- M4+", 3);  delay(1000);
    runTest("STRAFE RIGHT","M1+ M2- M3+ M4-", 4);  delay(1000);
    runTest("PIVOT LEFT",  "M1- M2+ M3+ M4-", 5);  delay(1000);
    runTest("PIVOT RIGHT", "M1+ M2- M3- M4+", 6);  delay(1000);
    Serial.println(F("========== AUTO TEST SEQUENCE DONE ===========\n"));
}

void setup() {
    Serial.begin(115200);
    delay(1500);

    robot.BeginSmorphi_single();
    encoderBegin();

    Serial.println(F("=============================================="));
    Serial.println(F(" SMORPHI SINGLE - TEST 2: MOTORS + ENCODERS "));
    Serial.println(F("=============================================="));
    Serial.printf("Speed: %d%%  |  Duration: %d ms/direction\n", TEST_SPEED, TEST_TIME_MS);
    Serial.println(F("1=Auto  F=Fwd  B=Back  L=Left  R=Right  P=PivL  Q=PivR  C=Clear\n"));
}

void loop() {
    if (!Serial.available()) return;

    char cmd = Serial.read();
    switch (cmd) {
        case '1':            runAutoSequence();                               break;
        case 'F': case 'f':  runTest("FORWARD",     "M1+ M2+ M3+ M4+", 1); break;
        case 'B': case 'b':  runTest("BACKWARD",    "M1- M2- M3- M4-", 2); break;
        case 'L': case 'l':  runTest("STRAFE LEFT", "M1- M2+ M3- M4+", 3); break;
        case 'R': case 'r':  runTest("STRAFE RIGHT","M1+ M2- M3+ M4-", 4); break;
        case 'P': case 'p':  runTest("PIVOT LEFT",  "M1- M2+ M3+ M4-", 5); break;
        case 'Q': case 'q':  runTest("PIVOT RIGHT", "M1+ M2- M3- M4+", 6); break;
        case 'C': case 'c':
            clearTicks();
            Serial.println(F(">> Ticks cleared!"));
            break;
    }
}
