# 相机配置与调试

在线实机入口通过 `io::Camera` 选择 `hikrobot` 或 `mindvision`。模型输入尺寸、实际采集尺寸与标定分辨率必须匹配；仅改变 YAML 的相机名称不能把工业相机入口变成通用 USB 相机入口。

## 工业相机

配置示例在 `configs/camera.yaml`：

```yaml
camera_name: hikrobot
exposure_ms: 3
gain: 10.0
vid_pid: "2bdf:0001"
```

VID:PID 表示设备型号，不是唯一序列号；连接多台相同型号时，需核对驱动实际选择。迈德威视配置使用 `camera_name: mindvision`，并填写设备对应的曝光、gamma 与 VID:PID。参数范围以设备 SDK 为准。

在工作区构建好硬件工具后，在仓库根目录执行：

```bash
./build/camera_test --config-path=configs/camera.yaml --display
./build/camera_detect_test --config-path=configs/standard3.local.yaml --display
```

检测程序还需要完整模型、阈值与标定配置。实际参数保存在 `*.local.yaml`，公开示例不能替代本机测量。

驱动源码位于 `io/hikrobot/` 和 `io/mindvision/`。CMake 按处理器架构链接项目中的 SDK 库；设备权限、SDK 系统组件和实际图像采集必须在目标机验证。打开失败时先检查设备是否存在、是否被其他进程占用、USB 权限、SDK 库加载和供电带宽，再检查算法。

## 通用 USB 相机

`io::USBCamera` 是独立的 V4L/OpenCV 后端，用于测试或可选多相机感知。示例参数在 `configs/usbcamera.yaml`：

```bash
./build/usbcamera_test --name=video0 --display configs/usbcamera.yaml
```

当前后端保留使用 sharpness=2/3 区分左右相机的设备约定，只有对应分支设置图像尺寸和曝光。它还固定设置 `CAP_PROP_AUTO_EXPOSURE=1`；具体设备对此值的解释需要实测。这个工具不代表通用 USB 相机已经接入正式实机运行器。

`usbcamera_detect_test` 需要完整 YOLO 配置：复制算法 YAML 后加入 `usbcamera.yaml` 的字段，并校验目标设备支持的分辨率、帧率、曝光、gamma 和增益范围。不能沿用另一台设备的范围或某次日志中的编号。

## 时间、标定与图像质量

相机返回的图像时间戳由驱动在主机端记录，不能直接称为硬件曝光时间。Gimbal 姿态与图像按同一 `steady_clock` 配对；曝光与主机收帧差异由延迟建模和停稳采集控制。详见 [标定指南](CALIBRATION_GUIDE.md) 与 [开发与运行指南](DEVELOPMENT_GUIDE.md)。

先在静止场景核对分辨率、曝光与装甲可见性，再检查 PnP、重投影和世界坐标。运动模糊可通过缩短曝光并调整照明改善；增益过高会增加噪点。应分别记录相机采集、模型推理和控制频率。


## 可选多相机方位观测

全向感知只产生观测，控制统一交给 Planner。启用该模块时，在完整算法配置中提供 `omni_cameras`，以相机后端的 `device_name` 为键。每个相机填写实测的 `yaw_offset_deg`、`fov_h_deg` 和 `fov_v_deg`；未知相机名会报错，不再套用其他相机的安装角。以下仅表示字段格式：

```yaml
omni_cameras:
  left: {yaw_offset_deg: 60, fov_h_deg: 40, fov_v_deg: 30}
  right: {yaw_offset_deg: -60, fov_h_deg: 40, fov_v_deg: 30}
```

归一化图像中心 `(0.5, 0.5)` 对应安装偏航角；图像向右使相对 yaw 减小，向下使 pitch 增大。该近似视场映射不能替代主相机的 PnP 和手眼标定。
