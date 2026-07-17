/*
 * TEST 1 - ENCODER READING TEST
 * Smorphi Single Robot - ESP32
 *
 * PURPOSE: Verify all 4 motor encoders read correctly.
 *          Spin wheels by hand or use motor commands via Serial.
 *
 * TO USE:  Copy this file to src/main.cpp, then build & upload.
 *
 * SERIAL COMMANDS (115200 baud):
 *   F = Forward 50%      B = Backward 50%
 *   L = Strafe Left 50%  R = Strafe Right 50%
 *   P = Pivot Left 50%   Q = Pivot Right 50%
 *   S = Stop             C = Clear tick counts
 *
 * WIRING (Encoder pins on ESP32):
 *   M1 FR  →  A=5,  B=4
 *   M2 FL  →  A=19, B=18
 *   M3 RL  →  A=25, B=23
 *   M4 RR  →  A=26, B=27
 *
 * NOTE: If a motor ticks negatively during forward movement,
 *       flip the direction polarity define for that motor below.
 */

#include <Arduino.h>
#include <smorphi_single.h>

// ── Encoder pin definitions ──────────────────────────────────────────
#define ENC_A_M1  5   // Front Right  (FR)
#define ENC_B_M1  4
#define ENC_A_M2  19   // Front Left   (FL)
#define ENC_B_M2  18
#define ENC_A_M3  25   // Rear Left    (RL)
#define ENC_B_M3  23
#define ENC_A_M4  26   // Rear Right   (RR)
#define ENC_B_M4  27

// ── Direction polarity (set to -1 if ticks go wrong way) ─────────────
#define DIR_M1  1
#define DIR_M2  1
#define DIR_M3  1
#define DIR_M4  1

// ── Wheel geometry ───────────────────────────────────────────────────
#define GEAR_RATIO    45
#define ENCODER_CPR   13
#define TICKS_PER_REV 274                           // Measured actual (theoretical 45×13=585)
#define WHEEL_RADIUS_MM 30.0f
#define DIST_PER_TICK_MM (2.0f * 3.14159f * WHEEL_RADIUS_MM / TICKS_PER_REV)  // ~0.688 mm

// ── Volatile encoder counters ─────────────────────────────────────────
volatile long tickM1 = 0;
volatile long tickM2 = 0;
volatile long tickM3 = 0;
volatile long tickM4 = 0;

// B-channel HIGH on rising A = forward; invert DIR_Mx constant if wrong
void IRAM_ATTR isrM1() { tickM1 += digitalRead(ENC_B_M1) ? DIR_M1 : -DIR_M1; }
void IRAM_ATTR isrM2() { tickM2 += digitalRead(ENC_B_M2) ? DIR_M2 : -DIR_M2; }
void IRAM_ATTR isrM3() { tickM3 += digitalRead(ENC_B_M3) ? DIR_M3 : -DIR_M3; }
void IRAM_ATTR isrM4() { tickM4 += digitalRead(ENC_B_M4) ? DIR_M4 : -DIR_M4; }

Smorphi_single robot;

// ── Encoder init ──────────────────────────────────────────────────────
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

// ── Speed snapshot for velocity calculation ───────────────────────────
long prevM1, prevM2, prevM3, prevM4;
unsigned long prevTime;

void printEncoderData() {
    // Take snapshot
    noInterrupts();
    long t1 = tickM1, t2 = tickM2, t3 = tickM3, t4 = tickM4;
    interrupts();

    unsigned long now = millis();
    float dt = (now - prevTime) / 1000.0f;
    float rpsM1 = (dt > 0) ? (float)(t1 - prevM1) / (TICKS_PER_REV * dt) : 0;
    float rpsM2 = (dt > 0) ? (float)(t2 - prevM2) / (TICKS_PER_REV * dt) : 0;
    float rpsM3 = (dt > 0) ? (float)(t3 - prevM3) / (TICKS_PER_REV * dt) : 0;
    float rpsM4 = (dt > 0) ? (float)(t4 - prevM4) / (TICKS_PER_REV * dt) : 0;

    prevM1 = t1; prevM2 = t2; prevM3 = t3; prevM4 = t4;
    prevTime = now;

    Serial.println(F("----------------------------------------------"));
    Serial.printf("Motor | Ticks  | Distance(mm) | RPS    | Dir\n");
    Serial.printf("  M1  | %6ld | %12.1f | %6.2f | %s\n", t1, t1*DIST_PER_TICK_MM, fabsf(rpsM1), t1>=0?"FWD":"REV");
    Serial.printf("  M2  | %6ld | %12.1f | %6.2f | %s\n", t2, t2*DIST_PER_TICK_MM, fabsf(rpsM2), t2>=0?"FWD":"REV");
    Serial.printf("  M3  | %6ld | %12.1f | %6.2f | %s\n", t3, t3*DIST_PER_TICK_MM, fabsf(rpsM3), t3>=0?"FWD":"REV");
    Serial.printf("  M4  | %6ld | %12.1f | %6.2f | %s\n", t4, t4*DIST_PER_TICK_MM, fabsf(rpsM4), t4>=0?"FWD":"REV");

    long avgAbs = (abs(t1)+abs(t2)+abs(t3)+abs(t4))/4;
    Serial.printf("  Avg | %6ld | %12.1f mm\n", avgAbs, avgAbs * DIST_PER_TICK_MM);
    Serial.println(F("----------------------------------------------"));
}

void processCommand(char cmd) {
    switch (cmd) {
        case 'F': case 'f': robot.MoveForward(50);      Serial.println(">> Forward"); break;
        case 'B': case 'b': robot.MoveBackward(50);     Serial.println(">> Backward"); break;
        case 'L': case 'l': robot.MoveLeft(50);         Serial.println(">> Strafe Left"); break;
        case 'R': case 'r': robot.MoveRight(50);        Serial.println(">> Strafe Right"); break;
        case 'P': case 'p': robot.CenterPivotLeft(50);  Serial.println(">> Pivot Left"); break;
        case 'Q': case 'q': robot.CenterPivotRight(50); Serial.println(">> Pivot Right"); break;
        case 'S': case 's': robot.stopSmorphi_single(); Serial.println(">> Stop"); break;
        case 'C': case 'c': clearTicks();               Serial.println(">> Ticks cleared!"); break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(1500);

    robot.BeginSmorphi_single();
    encoderBegin();

    prevTime = millis();
    prevM1 = prevM2 = prevM3 = prevM4 = 0;

    Serial.println(F("============================================"));
    Serial.println(F("   SMORPHI SINGLE  -  TEST 1: ENCODERS    "));
    Serial.println(F("============================================"));
    Serial.printf("Ticks/rev: %d  |  mm/tick: %.4f\n", TICKS_PER_REV, DIST_PER_TICK_MM);
    Serial.println(F("Spin wheels by hand OR use serial commands."));
    Serial.println(F("F/B/L/R/P/Q=move  S=stop  C=clear\n"));
}

unsigned long lastPrint = 0;

void loop() {
    while (Serial.available()) {
        processCommand((char)Serial.read());
    }

    if (millis() - lastPrint >= 500) {
        printEncoderData();
        lastPrint = millis();
    }
}
