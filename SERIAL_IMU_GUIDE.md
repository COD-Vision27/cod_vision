# 云台 44 字节串口通信与联调手册（SERIAL_IMU_GUIDE）

[项目首页](README.md) · [项目介绍与核心主逻辑](PROJECT_INTRODUCTION.md) · [脚本与工具使用手册](SCRIPTS_GUIDE.md) · [配置文件说明](configs/README.md)

本仓库唯一保留的云台通信入口为 `io::Gimbal`（源码见 [io/gimbal/gimbal.hpp](io/gimbal/gimbal.hpp)、[io/gimbal/gimbal.cpp](io/gimbal/gimbal.cpp)），通过 YAML 顶层字段 `gimbal_protocol` 选择两种定长 **44 字节**串口协议之一：

- **`uart44`（SP 欧拉角格式，当前实车默认）**：收发均为 44 字节，按电控 `MiniPC_Transmit_Info` 欧拉角顺序传输角度与角速度，不传加速度。
- **`quaternion44`（SP 四元数格式，默认回退）**：收发均为 44 字节，上行携带四元数 `q[4]`、弹速与发弹计数，下行携带角度、角速度与角加速度。

> [!IMPORTANT]
> - 两种协议均以 **`0x53 0x50`（ASCII `"SP"`）** 为帧头、**`0x0D`** 为帧尾，总长严格 **44 字节**（`static_assert(sizeof(...) == 44)`），所有浮点数为 **IEEE 754 `float32` 小端序**。
> - 当前实现 **不校验 RX 的 CRC16 保留字段**，**TX 固定将 CRC16 字段填 `0`**。
> - 旧版 CAN 配置键 `use_can` 已移除，若 YAML 中残留 `use_can` 会在启动时立即报错拒绝，防止静默误连。

---

## 一、物理层与端口绑定规范

| 参数 | 默认值 / 规范 | 说明 |
|---|---|---|
| **波特率** | `921600 bps`（8N1，无流控） | `uart44` 读 `serial_imu.baudrate`，`quaternion44` 读 `gimbal_baudrate`，缺省均为 `921600` |
| **设备路径** | `/dev/serial/by-id/<唯一设备ID>` | 强烈建议用 `by-id` 路径写入已忽略的 `configs/standard3.local.yaml`，避免 USB 重插导致 `/dev/ttyACM0` 与 `/dev/ttyACM1` 漂移 |
| **用户权限** | `dialout` 用户组 | 首次部署可运行 `./scripts/bootstrap.sh --setup-udev` 或 `sudo usermod -aG dialout $USER`（重新登录后生效） |
| **读超时** | `100 ms`（代码内置） | `serial::Timeout::simpleTimeout(100)`，避免帧间隙误判断连 |

查看当前接入的串口唯一路径：
```bash
ls -la /dev/serial/by-id/ /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

---

## 二、`uart44` 协议详解（SP 欧拉角 44 字节，实车默认）

### 2.1 典型 YAML 配置

```yaml
gimbal_protocol: uart44
imu_timeout_ms: 3000    # 启动等待首帧有效 44B 数据上限（超时抛异常）
imu_wait_ms: 100        # Gimbal::q(t) 姿态插值等待未来样本总上限
imu_max_age_ms: 200     # 拒绝过期姿态的最大年龄上限

# UART44 上行帧不含模式与弹速字段，由配置文件静态提供默认值
uart_mode: auto_aim     # 可选：idle / auto_aim / small_buff / big_buff
uart_bullet_speed: 22   # m/s，有效范围 [0, 100]

serial_imu:
  port: /dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER
  baudrate: 921600
  protocol: uart44
  frame_size: 44
  frame_stride: 44
  header: [0x53, 0x50]
  tail: [0x0d]
  rpy_offsets: [23, 19, 27]  # roll / pitch / yaw 字节偏移；忽略 3..18 保留区
  float_endian: little
  angle_unit: degrees        # RX 角度单位：degrees 或 radians
  velocity_unit: degrees     # RX 角速度单位：degrees 或 radians（内部转 rad/s）
  rpy_signs: [1, 1, 1]       # [roll, pitch, yaw] 极性修正（+1 或 -1）
  rpy_bias_deg: [0, 0, 0]    # [roll, pitch, yaw] 零偏补偿（度）
  inverse: false             # 是否对合成后的四元数取共轭求逆
  max_abs_angle_deg: 36000   # 合理性限幅，过滤异常野值
  tx:
    protocol: sp44
    header: [0x53, 0x50]
    tail: [0x0d]
    angle_unit: degrees      # TX 角度与角速度单位：degrees 或 radians（与 RX 独立配置）
```

### 2.2 逐字节偏移对照表（共 44 字节）

| 字节偏移 | 长度 | 类型 | RX（电控 → 视觉，[SerialIMUProtocol](io/serial_imu_protocol.hpp)） | TX（视觉 → 电控，[SerialCommandProtocol](io/serial_command_protocol.hpp)） |
|---:|---:|---|---|---|
| `0..1` | 2 B | `uint8_t[2]` | 帧头 `0x53 0x50`（`'S'`, `'P'`） | 帧头 `0x53 0x50`（`'S'`, `'P'`） |
| `2` | 1 B | `uint8_t` | 保留（不解析运行模式） | 控制模式：`0` 不控制 / `1` 控制不开火 / `2` 控制并开火 |
| `3..18` | 16 B | `uint8_t[16]` | 保留零区（**严禁当作四元数读取**） | 全 `0x00` |
| `19..22` | 4 B | `float32` (LE) | `pitch`（按 `angle_unit` 解析） | `pitch` 目标角（按 `tx.angle_unit` 编码） |
| `23..26` | 4 B | `float32` (LE) | `roll`（按 `angle_unit` 解析） | `0.0f` |
| `27..30` | 4 B | `float32` (LE) | `yaw`（按 `angle_unit` 解析） | `yaw` 目标角（按 `tx.angle_unit` 编码） |
| `31..34` | 4 B | `float32` (LE) | `pitch_vel`（按 `velocity_unit` 转 `rad/s`） | `pitch_vel` 目标角速度（按 `tx.angle_unit` 编码） |
| `35..38` | 4 B | `float32` (LE) | `yaw_vel`（按 `velocity_unit` 转 `rad/s`） | `yaw_vel` 目标角速度（按 `tx.angle_unit` 编码） |
| `39..40` | 2 B | `uint16_t` | 保留 | `0x0000` |
| `41..42` | 2 B | `uint16_t` | `crc16` 保留（不校验） | `0x0000` |
| `43` | 1 B | `uint8_t` | 帧尾 `0x0D` | 帧尾 `0x0D` |

### 2.3 电控端 C 结构体参考（`uart44`）

```c
// 供 STM32 / C 板固件对照：小端序，强制 1 字节对齐，总长 44 字节
typedef struct __attribute__((packed)) {
  uint8_t head[2];      // [0..1]   固定 'S', 'P' (0x53, 0x50)
  uint8_t mode;         // [2]      RX: 保留(填0)；TX: 0=不控 1=控不开火 2=控且开火
  uint8_t reserved[16]; // [3..18]  保留零区
  float pitch;          // [19..22] 俯仰角
  float roll;           // [23..26] 横滚角（TX 恒为 0）
  float yaw;            // [27..30] 偏航角
  float pitch_vel;      // [31..34] 俯仰角速度
  float yaw_vel;        // [35..38] 偏航角速度
  uint16_t reserved2;   // [39..40] 保留(填0)
  uint16_t crc16;       // [41..42] 保留(填0)
  uint8_t tail;         // [43]     固定 0x0D
} SpUart44Frame_t;
```

> [!NOTE]
> - **单位独立配置**：RX 角度（`angle_unit`）、RX 角速度（`velocity_unit`）与 TX（`tx.angle_unit`）彼此独立配置；算法内部统一使用 **弧度（rad / rad/s）**。修改电控固件单位时，必须同步核对这三项配置。
> - **加速度说明**：`uart44` 格式不含加速度字段，`Planner` 计算出的 `yaw_acc` / `pitch_acc` 不会发送，也不会写入 `3..18` 保留区。
> - **欧拉角合成顺序**：RX 欧拉角按 `ZYX` 顺序（先 `yaw` 再 `pitch` 再 `roll`）合成单位四元数入队。

---

## 三、`quaternion44` 协议详解（SP 四元数 44 字节）

当配置文件未写 `gimbal_protocol` 时默认使用此协议。所有角度/角速度/角加速度均为 **弧度制（rad, rad/s, rad/s²）**。

### 3.1 典型 YAML 配置

```yaml
gimbal_protocol: quaternion44
com_port: /dev/serial/by-id/REPLACE_WITH_ACTUAL_CONTROLLER
gimbal_baudrate: 921600
imu_timeout_ms: 3000
imu_wait_ms: 100
imu_max_age_ms: 200
```

### 3.2 逐字节偏移对照表（对应 `GimbalToVision` / `VisionToGimbal`，共 44 字节）

| 字节偏移 | RX（`GimbalToVision`，电控 → 视觉） | 字节偏移 | TX（`VisionToGimbal`，视觉 → 电控） |
|---:|---|---:|---|
| `0..1` | 帧头 `'S'`, `'P'`（`0x53 0x50`） | `0..1` | 帧头 `'S'`, `'P'`（`0x53 0x50`） |
| `2` | `mode`：`0` 空闲 / `1` 自瞄 / `2` 小符 / `3` 大符 | `2` | `mode`：`0` 不控制 / `1` 控制不开火 / `2` 控制并开火 |
| `3..18` | `float q[4]`（**`w, x, y, z`** 顺序） | `3..6` | `float yaw`（rad） |
| `19..22` | `float yaw`（rad） | `7..10` | `float yaw_vel`（rad/s） |
| `23..26` | `float yaw_vel`（rad/s） | `11..14` | `float yaw_acc`（rad/s²） |
| `27..30` | `float pitch`（rad） | `15..18` | `float pitch`（rad） |
| `31..34` | `float pitch_vel`（rad/s） | `19..22` | `float pitch_vel`（rad/s） |
| `35..38` | `float bullet_speed`（m/s） | `23..26` | `float pitch_acc`（rad/s²） |
| `39..40` | `uint16_t bullet_count`（累计发弹数） | `27..40` | `uint8_t reserved[14]`（全 `0`） |
| `41..42` | `uint16_t crc16`（保留，不校验） | `41..42` | `uint16_t crc16`（固定 `0`） |
| `43` | 帧尾 `0x0D` | `43` | 帧尾 `0x0D` |

---

## 四、帧同步、姿态插值与无串口预览机制

1. **抗粘包 / 抗噪声帧同步**：
   - `Gimbal::read_thread()` 持续读取字节流，按 `0x53 0x50` 滑动寻头并检查第 43 字节是否为 `0x0D`；
   - 遇到坏尾字节或非有限浮点数（`NaN`/`Inf`/超限）时自动丢弃并累计 `rx_discarded_bytes` / `rx_bad_tails` 诊断计数，不阻塞主线程；
   - 连续读错或串口断开时自动关闭并尝试 `reconnect()`。
2. **双姿态查询接口**：
   - **`Gimbal::q(image_time)`**（视觉解算专用）：在容量 1000 的环形队列（`PopWhenFull = true`）中查找包夹图像时间戳 `t` 的相邻两帧 $(q_a, t_a)$ 与 $(q_b, t_b)$，执行球面线性插值 `q_a.slerp(k, q_b).normalized()`；等待超过 `imu_wait_ms` 或姿态陈旧度超过 `imu_max_age_ms` 时抛出明确超时异常。
   - **`Gimbal::latest_pose()`**（规划线程 / HUD 专用）：无锁消耗地返回最新一帧完整四元数及接收时间戳，不影响 `q(t)` 的历史插值队列。
3. **无串口离线干跑预览**：
   - `io::encode_vision_to_gimbal_frame(...)` 可在不打开物理串口的情况下，按当前 YAML 的 `gimbal_protocol` 与单位配置实时生成完全一致的 44 字节待发二进制帧（供 `main_logic_test` 干跑预览与离线自检使用）。

---

## 五、串口联调与验收命令速查

```bash
# 1. 软件离线协议自检（无需接入单片机，覆盖 uart44/quaternion44、噪声/坏尾、编码与缺口诊断）
./scripts/sp_run.sh gimbal_serial_test --self-test

# 2. CTest 串口三件套回归（PTY 虚拟串口验证逐字节帧格式、分包、超时与端到端延迟）
ctest --test-dir build -R "gimbal_protocol|gimbal_serial_selftest|gimbal_latency" --output-on-failure

# 3. 实机串口只读监控（默认绝不发送任何字节！实时打印欧拉角、接收帧率与 44B Hex 预览）
./scripts/sp_run.sh gimbal_serial_test configs/standard3.local.yaml

# 4. 实机门禁检查（串口 + 相机在线双自检）
./scripts/self_check.sh --live configs/standard3.local.yaml

# 5. 实机定点下发测试（强制 mode=1 禁开火，需显式指定 --send-angles，确认云台响应方向）
./scripts/sp_run.sh gimbal_serial_test configs/standard3.local.yaml --send-angles=5,0 --duration=3
```

---

## 六、常见串口问题排查

| 现象 / 报错信息 | 常见原因 | 排查与解决方法 |
|---|---|---|
| `No such file or directory` | USB-UART 未插紧、单片机未上电或 YAML 仍为占位路径 `REPLACE_WITH_ACTUAL_CONTROLLER` | 运行 `ls -la /dev/serial/by-id/` 确认设备节点，写入 `configs/standard3.local.yaml` |
| `Permission denied` | 当前用户不在 `dialout` 组 | 执行 `sudo usermod -aG dialout $USER` 后注销重新登录（或运行 `./scripts/bootstrap.sh --setup-udev`） |
| `Timed out waiting for a valid 44-byte SP frame` | 波特率不匹配、TX/RX 接反、帧头非 `53 50` 或帧尾非 `0D` | 核对固件波特率是否为 `921600`，用 `gimbal_serial_test` 观察 `rx_bytes`、`rx_bad_tails` 计数 |
| `IMU interpolation timeout` / `IMU data is stale` | 下位机发送频率过低（建议 `>= 200~500 Hz`）或串口中途掉线 | 检查下位机上行发送周期、USB 线缆接触及 `imu_wait_ms` / `imu_max_age_ms` |
| 云台跟随方向反向或歪斜 | `rpy_signs` 极性、`angle_unit`（度/弧度）或 `R_gimbal2imubody` 与电控不一致 | 运行只读 `gimbal_serial_test` 手动左右转 Yaw / 上下抬 Pitch，核对数值增减方向与幅度是否符合右手坐标系 |
