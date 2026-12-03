# lidar-inventory-sensor

Arduino sketch that estimates how many cigarette packs are in a tray using a VL53L0X time-of-flight distance sensor.

The sketch assumes the sensor sits at about 12.1 inches (307 mm) and measures distance to cardstock attached to a pusher. The tray is described as about 12 inches (305 mm) long, with packs about 0.8 inches (20 mm) thick.

On startup it waits for a serial connection, initializes the VL53L0X, and calibrates an empty-tray baseline from 15 range samples (outliers trimmed). If fewer than 5 valid samples are collected, it falls back to a baseline of 294 mm. Live readings are smoothed with an exponential moving average (alpha 0.2) and a 5-sample median filter, then mapped to a pack count using a 12-entry threshold table of deltas from baseline. Hysteresis requires several consistent readings before the reported count changes. Pack count is printed over serial (115200 baud) when it changes, or at least every 5 seconds, along with filtered distance and delta. The loop samples about four times per second.

This repository contains the later local copy of the sketch (`cig_test_final`). No Python source for this project was found on the machine that held the code.

## Hardware

- VL53L0X time-of-flight sensor on I2C
- A microcontroller that can run a standard Arduino sketch with the Wire library
- The sketch does not name a specific board or pinout beyond the Adafruit VL53L0X default I2C setup

## Dependencies

- [Adafruit VL53L0X](https://github.com/adafruit/Adafruit_VL53L0X) library
- Arduino `Wire` library (bundled with the Arduino IDE)

Install the Adafruit VL53L0X library from the Arduino Library Manager before compiling. That library is not vendored in this repo.

## How to run

1. Open `cig_test_final/cig_test_final.ino` in the Arduino IDE.
2. Install the Adafruit VL53L0X library.
3. Select your board and serial port, then upload the sketch.
4. Open the Serial Monitor at 115200 baud.
5. Start with the tray empty so baseline calibration can run, then add packs.
