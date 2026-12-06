# 配置文件用途说明

[项目首页](../README.md) · [项目介绍与核心主逻辑](../PROJECT_INTRODUCTION.md) · [脚本与工具使用手册](../SCRIPTS_GUIDE.md) · [44 字节串口通信手册](../SERIAL_IMU_GUIDE.md)

| 配置文件 | 用途与说明 |
|---|---|
| `standard3.yaml` / `standard4.yaml` | 实车算法与硬件配置模板（运行 `./scripts/bootstrap.sh` 会自动生成不入库的 `standard3.local.yaml`） |
| `standard3_high_rate.yaml` | 高频调参示例配置 |
| `demo.yaml` | 内置 `assets/demo/demo` 录像离线回放与 `self_check.sh` 自检专用配置 |
| `calibration.yaml` | C++ 标定板采集与内参/手眼解算配置示例 |
| `camera.yaml` / `usbcamera.yaml` | 工业相机与可选通用 USB 相机独立测试配置 |

实车串口路径、相机参数与实测标定矩阵请保存在已忽略的 `configs/*.local.yaml` 中，切勿直接将私人硬件标识提交到公共模板。
