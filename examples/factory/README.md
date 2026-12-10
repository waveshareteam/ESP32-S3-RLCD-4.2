# Factory Firmware

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

The factory demo checks the clock, temperature and humidity, battery level, TF card, Wi-Fi, Bluetooth LE, and audio.

## Hardware Required

- ESP32-S3-RLCD-4.2 development board
- TF card (optional)
- Speaker (optional)

## How to Run

Build the project with ESP-IDF v5.5.5, or [flash the prebuilt factory firmware](../../firmware/).

```bash
idf.py set-target esp32s3 build flash monitor
```

## Expected Result

The display shows the clock, temperature, humidity and battery level, the TF card result (`passed`, `failed` or `No Card`) and the number of Wi-Fi access points and Bluetooth LE devices found.

The audio test shows separate MIC1 and MIC2 level meters during the three-second recording. Once the recording is complete, it can be played back through a connected speaker.

## Troubleshooting

None yet.
