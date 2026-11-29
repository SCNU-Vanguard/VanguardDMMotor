# VanguardDMMotor

## 1. 模块作用 / Purpose

`VanguardDMMotor` 是面向达妙（Damiao）系列 CAN 电机（DM4310 / DM6006 / DM6220）的 XRobot 驱动模块，实现 `QDU-Robomaster/Motor` 抽象接口。相比仅固定量程的通用驱动，该模块允许在实例配置中分别指定 MIT 位置/速度/力矩/刚度/阻尼量程（默认 `±π / ±10 / ±10`），并在 CAN 接收回调中记录时间戳以提供显式在线超时检测与 >90 ℃ 过温失能保护。

`VanguardDMMotor` is an XRobot CAN driver module for Damiao (DM) motors (DM4310, DM6006, and DM6220) implementing the `QDU-Robomaster/Motor` interface. It supports per-instance configurable MIT scaling bounds (defaulting to `±π / ±10 / ±10`), ISR-timestamped lock-free snapshot feedback, explicit online timeout reporting (`NO_RESPONSE`), and over-temperature (>90 °C) disable enforcement.

## 2. 构造接口 / Constructor

```cpp
VanguardDMMotor(LibXR::CAN& can_bus,
                const Param& param = {.can_id = 1,
                                      .feedback_id = 0,
                                      .reverse = false,
                                      .p_max = 3.14159265f,
                                      .v_max = 10.0f,
                                      .t_max = 10.0f,
                                      .kp_max = 500.0f,
                                      .kd_max = 5.0f,
                                      .timeout_ms = 200})
```

### 依赖参数 / Dependencies

- `can_bus` (`LibXR::CAN&`)：BSP 通过 `XR_REGISTER(..., LibXR::CAN)` 注册的 CAN 总线实例。 / Bound CAN peripheral instance registered via `XR_REGISTER(..., LibXR::CAN)`.

### 配置参数 / Configuration Parameters (`Param`)

- `can_id` (`uint16_t`, 默认 `1`)：电机控制帧标准 CAN ID。 / Standard CAN ID for motor TX commands.
- `feedback_id` (`uint16_t`, 默认 `0`)：电机反馈帧标准 CAN ID；为 `0` 时自动取 `0x10 + can_id`。 / Standard CAN ID for RX feedback; defaults to `0x10 + can_id` when `0`.
- `reverse` (`bool`, 默认 `false`)：是否对位置、速度、力矩下发与反馈取反。 / Reverses signs of commanded and decoded position, velocity, and torque.
- `p_max` / `v_max` / `t_max` (`float`, 默认 `3.14159265f` / `10.0f` / `10.0f`)：与电调上位机一致的 MIT 满量程。 / MIT full-scale bounds matching the motor firmware configuration.
- `kp_max` / `kd_max` (`float`, 默认 `500.0f` / `5.0f`)：MIT 刚度与阻尼上限。 / Maximum MIT `kp` and `kd` limits.
- `timeout_ms` (`uint32_t`, 默认 `200`)：反馈离线超时判定阈值 (ms)。 / Offline feedback timeout threshold in milliseconds.

## 3. Topic

无 / None。

## 4. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/VanguardDMMotor
    id: motor_yaw
    args:
      - can_bus: can1
      - param:
          can_id: 1
          feedback_id: 0x11
          reverse: false
          p_max: 3.14159265f
          v_max: 10.0f
          t_max: 10.0f
          kp_max: 500.0f
          kd_max: 5.0f
          timeout_ms: 200
```

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/Motor@same-or-dev`、`LibXR`。
- **BSP 硬件要求 / BSP requirements**：配置为 1 Mbps 标准帧的 `LibXR::CAN` 外设（例如 MC02 的 `can1` / `can2`），需在 `Modules/sources.yaml` 中接入 `https://scnu-vanguard.github.io/vanguard-modules/index.yaml`。
