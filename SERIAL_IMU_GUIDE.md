# Gimbal 44 字节通信

[项目首页](README.md) · [开发与运行指南](DEVELOPMENT_GUIDE.md)

保留的串口入口统一为 `io::Gimbal`，由 `gimbal_protocol` 选择 `uart44` 或 `quaternion44`。两者都以 `SP` 开头、`0D` 结尾，共 44 字节；字段布局不同，必须匹配控制板固件。当前实现不校验 RX 的 CRC 保留字段，TX 将该字段置零。

## UART44 欧拉角格式

```yaml
gimbal_protocol: uart44
imu_timeout_ms: 3000
imu_wait_ms: 100
imu_max_age_ms: 200
uart_mode: auto_aim
uart_bullet_speed: 22
serial_imu:
  protocol: uart44
  port: /dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER
  baudrate: 921600
  angle_unit: degrees
  velocity_unit: degrees
  rpy_signs: [1, 1, 1]
  rpy_bias_deg: [0, 0, 0]
  inverse: false
  tx:
    protocol: sp44
    angle_unit: degrees
```

| 字节偏移 | RX | TX |
|---|---|---|
| 0..1 | `53 50` | `53 50` |
| 2 | 保留，不提供运行模式 | 0 不控制 / 1 控制 / 2 控制并开火 |
| 3..18 | 保留，不能当作四元数 | 零 |
| 19..22 | pitch float32 | pitch float32 |
| 23..26 | roll float32 | 零 |
| 27..30 | yaw float32 | yaw float32 |
| 31..34 | pitch 角速度 float32 | pitch 角速度 float32 |
| 35..38 | yaw 角速度 float32 | yaw 角速度 float32 |
| 39..40 | 保留 | 零 |
| 41..42 | CRC 保留 | 零 |
| 43 | `0D` | `0D` |

浮点数为小端。RX 的 ZYX 欧拉角转换成完整四元数；算法内部单位为弧度。RX 角度、角速度和 TX 单位分别配置，不能只改其中一项。RX 模式和弹速由 `uart_mode`、`uart_bullet_speed` 提供，不是固件反馈。

该格式没有加速度字段。Plan 的 yaw/pitch 加速度不会传输，也不会占用保留区。帧长、标记和 RPY 偏移固定；若配置显式填写，必须匹配表格。

## Quaternion44 格式

```yaml
gimbal_protocol: quaternion44
com_port: /dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER
gimbal_baudrate: 921600
```

RX 是 `SP + mode + q[wxyz] + yaw + yaw_vel + pitch + pitch_vel + bullet_speed + bullet_count + CRC保留 + 0D`。TX 是 `SP + mode + yaw/yaw_vel/yaw_acc/pitch/pitch_vel/pitch_acc + 14字节保留 + CRC保留 + 0D`。角度使用弧度，具体 packed 结构和大小断言见 `io/gimbal/gimbal.hpp`。

未填写 `gimbal_protocol` 时默认此格式。包含 `use_can` 的配置会被拒绝，避免旧配置静默连接到不同协议。

## 时间与验证

接收线程处理分包、噪声、错误尾字节和数值检查。`q(image_time)` 使用接收时间进行姿态插值，等待有上限；`latest_pose()` 返回不消耗历史的完整姿态和原始接收时间。`imu_timeout_ms` 限制启动等待，`imu_wait_ms` 限制插值等待，`imu_max_age_ms` 限制姿态年龄。

在 `sp_vision_25` 目录下运行 `./build/gimbal_test configs/standard3.local.yaml --read-only` 可只读检查姿态。`gimbal_protocol_test` 和 `gimbal_latency` 使用 PTY，验证精确字节、分包、坏尾、无应答、超时与单位换算，不连接真实控制板。实际控制板仍需逐轴核对方向、单位、零位、固件布局和指令执行情况。

部署 profile 支持独立的 `rx_angle_unit`、`rx_velocity_unit`、`tx_angle_unit`。使用 `deploy.py serial` 可直接做不启动相机、不发送命令的接收检查，配置生成由 `runtime_config.py` 统一处理。
