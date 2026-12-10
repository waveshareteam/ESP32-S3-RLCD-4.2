# Firmware

[English](README.md) | [简体中文](README_ZH.md)

The factory firmware restores the out-of-box demo on the ESP32-S3-RLCD-4.2. Flash this merged image at `0x0`. The date in the filename identifies the build.

| File | Purpose |
| --- | --- |
| [ESP32-S3-RLCD-4.2_FactoryOnly_20261208.bin](ESP32-S3-RLCD-4.2_FactoryOnly_20261208.bin) | Factory firmware with separate MIC1 and MIC2 recording level meters |

Replace `PORT` with the board’s serial port. The erase command clears all data on the flash.

```bash
python -m pip install --upgrade esptool
python -m esptool --chip esp32s3 --port PORT erase-flash
python -m esptool --chip esp32s3 --port PORT write-flash 0x0 ESP32-S3-RLCD-4.2_FactoryOnly_20261208.bin
```
