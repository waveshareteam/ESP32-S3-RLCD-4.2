# 出厂固件

[English](README.md) | [简体中文](README_ZH.md)

## 功能

开箱演示提供时钟、温湿度、电量、TF 卡、Wi-Fi、低功耗蓝牙和音频测试。

## 硬件需求

- ESP32-S3-RLCD-4.2 开发板
- TF 卡（可选）
- 扬声器（可选）

## 怎么运行

使用 ESP-IDF v5.5.5 编译工程，也可以[烧录预编译的出厂固件](../../firmware/README_ZH.md)。

```bash
idf.py set-target esp32s3 build flash monitor
```

## 预期现象

屏幕显示时钟、温湿度、电量、TF 卡检测结果（`passed`、`failed` 或 `No Card`），以及扫描到的 Wi-Fi 热点和低功耗蓝牙设备数量。

音频测试在三秒录音期间分别显示 MIC1 和 MIC2 的电平。录音完成后，可以通过外接扬声器回放。

## 常见问题

暂无。
