# SHG
ESP32 firmware and Wokwi simulation code for the Sense-Health Glove graduation project
## Hardware & Sensors
* **Microcontroller:** ESP32
* **Gesture Recognition:** 3× Flex sensors (8 binary combinations, `000`–`111`)
* **Vital Signs:** MAX30102 (Heart Rate & SpO₂) and DS18B20 (Skin temperature)
* **Fall Detection:** MPU6050 (Accelerometer & Gyroscope)
* **Feedback & Power:** DFPlayer Mini + speaker, vibration motor, 3.7 V 1500 mAh LiPo battery (TP4056 + MT3608)

## Repository Contents
* `diagram.json` — Wokwi circuit wiring diagram
* `libraries.txt` — Required Arduino/ESP32 libraries
* `sketch.ino` — ESP32 firmware and Wokwi simulation logic
* `wokwi-project.txt` — Wokwi project metadata and link reference

## How to Run (Wokwi)
1. Upload the files in this repository into a new ESP32 project on [Wokwi](https://wokwi.com).
2. Start the simulation and open the Serial Monitor.

## Note on GP1 vs. GP2
This repository contains the *GP1 simulation code*. Physical hardware integration, sensor calibration, and five-volunteer validation testing will be completed in *GP2*.
