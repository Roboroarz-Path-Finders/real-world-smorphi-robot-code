# Roboroarz 2025 - Real World Smorphi Robot Challenge

This repository contains the physical robot codebase for the Roboroarz 2025 real-world challenge. The implementation targets a Smorphi Single robot running on ESP32 with PlatformIO, ultrasonic sensing, encoder-based motion control, HuskyLens vision, and mission LEDs.

## Robot Photos

| Robot build | Wiring view |
| --- | --- |
| ![Robot photo 1](docs/images/robot-01.jpeg) | ![Robot photo 2](docs/images/robot-02.jpeg) |
| ![Robot photo 3](docs/images/robot-03.jpeg) | ![Robot photo 4](docs/images/robot-04.jpeg) |

## Operation FireRescue

The final real-world task brief describes a rescue mission in a city-grid maze after a major fire. The robot must navigate hazardous terrain, identify disaster zones, detect real fires, ignore false targets, and report casualty data at the field hospital. The original task brief is included at [docs/delegate.pdf](docs/delegate.pdf).

### Mission Flow

1. Deployment starts at coordinate `(2, 0)`.
2. The robot navigates the maze using all three ultrasonic sensors.
3. At the primary disaster zone `(1, 2)`, the robot identifies the red square and reads the AR tag inside it using HuskyLens.
4. The primary AR tag ID represents the casualty count and must be stored for the final phase.
5. During exploration, the robot scans mid-level fire tags. Tag ID `7` is the valid fire target; IDs `6` and `8` are mirage fires and must be ignored.
6. The robot searches for a hidden red-square inferno zone and indicates successful identification with the red LED.
7. After completing the required detections, the robot navigates to the field hospital at `(5, 0)`.
8. At the hospital, the robot blinks the green LED exactly the number of times stored from the primary casualty AR tag.

## Implemented Behavior

- Left-hand and goal-directed maze navigation over a 6 x 6 grid.
- Encoder-based forward movement and rotation control.
- Triple ultrasonic wall detection for front, left, and right sides.
- HuskyLens tag recognition and color recognition.
- Red and green mission LED signaling.
- Primary disaster-zone handling at `(1, 2)`.
- Mirage-fire filtering for AR tag IDs `6` and `8`.
- Valid mid-level fire response for AR tag ID `7`.
- Hidden inferno detection using trained color targets.
- Final field-hospital LED blink sequence at `(5, 0)`.
- Serial logging for path history and detections.

## Hardware Notes

- Board: ESP32 development board.
- Framework: Arduino through PlatformIO.
- Robot base: Smorphi Single.
- Vision: HuskyLens AI Vision Sensor.
- Distance sensing: front, left, and right ultrasonic sensors.
- Feedback: red LED on GPIO 22 and green LED on GPIO 0.
- HuskyLens serial wiring uses GPIO 16 RX and GPIO 17 TX.
- Front ultrasonic trigger is moved to GPIO 21 because GPIO 17 is used by HuskyLens.

## Repository Structure

```text
src/
  main.cpp                  Main competition firmware
lib/
  smorphi_single/           Smorphi Single support library
  Smorphi_mini/, Smorphi2/  Supporting robot libraries and references
  Pixy2/                    Vision library reference code
testing codes/              Movement, encoder, and rotation tests
platformio.ini              PlatformIO build configuration
docs/
  delegate.pdf              Real-world challenge brief
  images/                   Robot photos used in this README
```

## Build and Upload

Install PlatformIO, connect the ESP32, then run:

```bash
pio run
pio run --target upload
pio device monitor
```

The monitor runs at `115200` baud.

## Scoring Priorities From the Brief

- Reach `(1, 2)` and read the primary AR tag.
- Correctly identify valid fire tags while ignoring mirage tags.
- Locate the hidden red-square inferno zone.
- Return to `(5, 0)` and blink the casualty count.
- Keep wiring neat and LEDs visible from above.
- Avoid hard wall scraping and use smooth motion.
- Prefer the shortest available path to the hospital after the fire-attacked zone.
