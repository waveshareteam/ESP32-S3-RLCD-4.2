# 固件

[English](README.md) | [简体中文](README_ZH.md)

此固件用于恢复 ESP32-S3-RLCD-4.2 的开箱演示。请从 `0x0` 烧录合并镜像，文件名中的日期为构建日期。

| 文件 | 用途 |
| --- | --- |
| [ESP32-S3-RLCD-4.2_FactoryOnly_20261208.bin](ESP32-S3-RLCD-4.2_FactoryOnly_20261208.bin) | 出厂固件，录音时分别显示 MIC1 和 MIC2 电平 |

将 `PORT` 替换为开发板的串口。擦除命令会清空 Flash 中的所有数据。

```bash
python -m pip install --upgrade esptool
python -m esptool --chip esp32s3 --port PORT erase-flash
python -m esptool --chip esp32s3 --port PORT write-flash 0x0 ESP32-S3-RLCD-4.2_FactoryOnly_20261208.bin
```
