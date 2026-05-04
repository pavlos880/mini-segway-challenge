# Mini-Segway Challenge

EPFL bachelor project (ME-314), spring 2024. Joint work with Adrien Cadet and Paul Briot, supervised by Christophe Salzmann, Vaibhav Gupta, and Mert Eyuboglu.

A two-wheeled self-balancing robot that follows pre-defined trajectories autonomously, controlled over WiFi. The team finished **2nd in the year-end competition**, half a second behind first place (with a one-second penalty applied).

## What's in here

A single Arduino sketch, `mini_segway.ino`, written for an ESP32 (Adafruit HUZZAH32 Feather). The code does five things at once:

- reads pitch from a BNO08x IMU at 250 Hz (quaternion → Euler)
- runs an inner PID loop on pitch with leaky integration and anti-windup, driving two DC motors via a Cytron MDD3A controller
- runs an outer PI loop on position and yaw, using two encoder counts to estimate `pos = (l + r)/2` and `yaw = (l − r)/B`
- exposes a small web server (`AsyncWebServer`) so all gains can be tuned live from a browser
- follows up to six pre-set waypoint trajectories autonomously (line stars, polygons, the competition track) — each one is selected with a single button press

## Hardware

| Component | Part |
|---|---|
| MCU | Adafruit HUZZAH32 ESP32 Feather |
| IMU | Adafruit BNO08x (I²C) |
| Motors | 2× Maxon A-max 16 (2 W, with planetary gearhead 157:1) |
| Encoders | 2× Maxon MR encoder, 32 counts/rev, 2 channels |
| Driver | Cytron MDD3A dual-channel DC motor driver |
| Power | 3S LiPo (11.1 V, 450 mAh) |

Pin assignments are at the top of the sketch.

## Libraries

- `Adafruit_BNO08x`
- `WiFi`, `AsyncTCP`, `ESPAsyncWebServer`
- `ESP32Encoder` ([madhephaestus/ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder))

## Configuration

Before flashing, set your own WiFi credentials in the sketch:

```cpp
const char* ssid     = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";
```

Once flashed, the ESP32 prints its IP address on the serial monitor — open it in a browser to access the live PID-tuning dashboard.

## Trajectory selection

Six trajectories are hard-coded as `(x, y)` waypoint lists at the top of the sketch. The web UI exposes one button per trajectory; pressing one resets the integrators and starts the sequential turn-then-translate controller toward the first waypoint.

## Notes

- The pitch bias `pitch_bias` is set to zero by default. In practice, the centre of mass is slightly off the wheel axis, and the bias should be tuned per assembled robot — too small and the robot drifts; too large and it tips when starting.
- The outer PI loop uses a `cntr` counter that runs the position and yaw updates at a fraction of the inner-loop rate, so the inner pitch PID stays fast.
- The motors used in the competition were the original Maxon A-max units; faster motors were ordered late in the semester but didn't arrive in time. The team added removable side supports to compensate for the limited control authority during forward motion.

## Report

The full project report — mechanical design, electronics, derivation of the path-planning logic — is on the [project page](https://pavloskotronaros.github.io/projects/mini-segway.html) of my portfolio.
