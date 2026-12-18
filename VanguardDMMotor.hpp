#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 达妙 DM 电机 CAN 驱动（支持自定义 MIT 量程与在线超时检测）/ Damiao DM motor CAN driver with configurable MIT ranges and online timeout tracking
depends:
- QDU-Robomaster/Motor@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "Motor.hpp"
#include "can.hpp"
#include "latest_snapshot.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "logger.hpp"
#include "timebase.hpp"

/**
 * @brief 达妙（DM）电机 CAN 驱动（支持 DM4310/DM6006/DM6220 自定义 MIT
 * 量程与在线超时跟踪）。 Damiao (DM) motor CAN driver supporting configurable MIT ranges
 * and online timeout tracking for DM4310/DM6006/DM6220 motors.
 *
 * @note 发送与状态更新均在调用线程非阻塞执行；反馈在 CAN 接收回调中写入无锁快照。
 *       Transmission and state decoding run non-blockingly in the caller thread,
 *       while CAN RX callbacks store frames into a lock-free snapshot.
 */
class VanguardDMMotor : public Motor
{
 public:
  /**
   * @brief 电机 CAN 与 MIT 量程配置参数。
   *        Motor CAN and MIT range configuration parameters.
   */
  struct Param
  {
    uint16_t can_id = 1;  ///< 控制命令标准 CAN ID Control command standard CAN ID
    uint16_t feedback_id =
        0;                 ///< 反馈帧标准 CAN ID；为 0 时使用 0x10 + can_id
                           ///< Feedback standard CAN ID; defaults to 0x10 + can_id when 0
    bool reverse = false;  ///< 是否对位置、速度、力矩取反
                           ///< Reverse sign of position, velocity, and torque
    float p_max =
        3.14159265f;  ///< MIT 位置满量程 (rad) MIT position full-scale bound (rad)
    float v_max =
        10.0f;  ///< MIT 速度满量程 (rad/s) MIT velocity full-scale bound (rad/s)
    float t_max = 10.0f;    ///< MIT 力矩满量程 (N·m) MIT torque full-scale bound (N·m)
    float kp_max = 500.0f;  ///< MIT 刚度上限 Maximum MIT proportional gain
    float kd_max = 5.0f;    ///< MIT 阻尼上限 Maximum MIT derivative gain
    uint32_t timeout_ms =
        200;  ///< 反馈离线超时阈值 (ms) Feedback offline timeout threshold (ms)
  };

  /**
   * @brief 构造 VanguardDMMotor 并注册反馈接收过滤器。
   *        Construct VanguardDMMotor and register the CAN feedback filter.
   *
   * @param can_bus 绑定的 CAN 总线外设引用。
   *                Bound CAN bus peripheral reference.
   * @param param 电机参数配置。
   *              Motor parameter configuration.
   */
  VanguardDMMotor(LibXR::CAN& can_bus, const Param& param = {.can_id = 1,
                                                             .feedback_id = 0,
                                                             .reverse = false,
                                                             .p_max = 3.14159265f,
                                                             .v_max = 10.0f,
                                                             .t_max = 10.0f,
                                                             .kp_max = 500.0f,
                                                             .kd_max = 5.0f,
                                                             .timeout_ms = 200})
      : param_(param),
        can_(std::addressof(can_bus)),
        feedback_id_(param.feedback_id != 0U
                         ? param.feedback_id
                         : static_cast<uint16_t>(0x10U + param.can_id))
  {
    auto rx_callback = LibXR::CAN::Callback::Create(
        [](bool in_isr, VanguardDMMotor* self, const LibXR::CAN::ClassicPack& pack)
        { RxCallback(in_isr, self, pack); }, this);
    can_->Register(rx_callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, feedback_id_, feedback_id_);
  }

  /**
   * @brief 禁止拷贝构造。
   *        Delete copy constructor.
   */
  VanguardDMMotor(const VanguardDMMotor&) = delete;

  /**
   * @brief 禁止拷贝赋值。
   *        Delete copy assignment operator.
   */
  VanguardDMMotor& operator=(const VanguardDMMotor&) = delete;

  /**
   * @brief 发送使能帧 (0xFC)；处于过温保护时拒绝使能并改发失能帧。
   *        Send the enable frame (0xFC); forces disable if over-temperature is active.
   */
  void Enable() override
  {
    if (IsOverTemp())
    {
      Disable();
      return;
    }
    static_cast<void>(SendSpecialCmd(0xFCU));
  }

  /**
   * @brief 发送失能帧 (0xFD)。
   *        Send the disable frame (0xFD).
   */
  void Disable() override { static_cast<void>(SendSpecialCmd(0xFDU)); }

  /**
   * @brief 松开电机并发送失能帧 (0xFD)。
   *        Relax the motor and send the disable frame (0xFD).
   */
  void Relax() override { Disable(); }

  /**
   * @brief 拉取最新反馈快照并判断在线超时状态。
   *        Pull the latest feedback snapshot and evaluate the online timeout state.
   *
   * @note 仅由持有该电机的单控制线程调用。
   *       Must be called only by the single owner control thread.
   *
   * @return 在线返回 ErrorCode::OK；未收到或超时返回 ErrorCode::NO_RESPONSE。
   *         ErrorCode::OK when fresh feedback is within timeout; otherwise
   *         ErrorCode::NO_RESPONSE.
   */
  LibXR::ErrorCode Update() override
  {
    TimedPack timed;
    if (feedback_frame_.LoadLatest(timed))
    {
      Decode(timed.pack);
      has_feedback_ = true;
      last_online_time_ = timed.rx_us;
      const auto now = LibXR::Timebase::GetMicroseconds();
      if ((now - last_online_time_).ToMillisecond() > param_.timeout_ms)
      {
        return LibXR::ErrorCode::NO_RESPONSE;
      }
      return LibXR::ErrorCode::OK;
    }

    if (!has_feedback_)
    {
      return LibXR::ErrorCode::NO_RESPONSE;
    }

    const auto now = LibXR::Timebase::GetMicroseconds();
    if ((now - last_online_time_).ToMillisecond() > param_.timeout_ms)
    {
      return LibXR::ErrorCode::NO_RESPONSE;
    }

    return LibXR::ErrorCode::OK;
  }

  /**
   * @brief 查询反馈是否在超时窗口内在线。
   *        Check whether motor feedback arrived within the timeout window.
   *
   * @param timeout_ms 自定义超时阈值 (ms)；为 0 时使用构造参数。
   *                   Custom timeout threshold in ms; uses param_.timeout_ms when 0.
   * @return true 表示在线，false 表示尚未收到反馈或已超时。
   *         true if online, false if no feedback has arrived or timed out.
   */
  bool IsOnline(uint32_t timeout_ms = 0U) const
  {
    if (!has_feedback_)
    {
      return false;
    }
    const uint32_t limit = (timeout_ms == 0U) ? param_.timeout_ms : timeout_ms;
    return (LibXR::Timebase::GetMicroseconds() - last_online_time_).ToMillisecond() <=
           limit;
  }

  /**
   * @brief 查询是否至少收到过一帧有效反馈。
   *        Check whether at least one valid feedback frame has arrived.
   *
   * @return true 表示已收到反馈，false 表示未收到。
   *         true if at least one feedback frame has arrived, false otherwise.
   */
  bool HasFeedback() const { return has_feedback_; }

  /**
   * @brief 查询是否触发过温保护 (>90℃)。
   *        Check whether over-temperature protection (>90 C) is active.
   *
   * @return true 表示触发过温保护，false 表示温度正常或尚未收到反馈。
   *         true if over-temperature (>90 C) is active, false otherwise.
   */
  bool IsOverTemp() const { return has_feedback_ && feedback_.temp > 90.0f; }

  /**
   * @brief 获取配置的控制 CAN ID。
   *        Get the configured control CAN ID.
   *
   * @return 控制命令标准 CAN ID。
   *         Configured standard control CAN ID.
   */
  uint16_t GetCanId() const { return param_.can_id; }

  /**
   * @brief 获取最近解码的电机反馈。
   *        Get the latest decoded motor feedback.
   *
   * @return 电机反馈结构体常引用。
   *         Const reference to the decoded motor feedback struct.
   */
  const Feedback& GetFeedback() override { return feedback_; }

  /**
   * @brief 按 Motor 接口下发位置速度、纯力矩或 MIT 指令。
   *        Dispatch position-speed, torque or MIT commands.
   *
   * @param cmd 电机控制指令。
   *            Motor control command.
   */
  void Control(const MotorCmd& cmd) override
  {
    switch (cmd.mode)
    {
      case ControlMode::MODE_POSITION:
        static_cast<void>(PositionControl(cmd.position, cmd.velocity));
        break;
      case ControlMode::MODE_TORQUE:
        static_cast<void>(MITControl(0.0f, 0.0f, 0.0f, 0.0f, cmd.torque));
        break;
      case ControlMode::MODE_MIT:
        static_cast<void>(
            MITControl(cmd.position, cmd.velocity, cmd.kp, cmd.kd, cmd.torque));
        break;
      default:
        break;
    }
  }

  /**
   * @brief 发送清错帧 (0xFB)；处于过温保护时拒绝清错并保持失能。
   *        Send clear-error frame (0xFB); keeps disabled when over-temperature.
   */
  void ClearError() override
  {
    if (IsOverTemp())
    {
      Disable();
      return;
    }
    static_cast<void>(SendSpecialCmd(0xFBU));
  }

  /**
   * @brief 发送保存零点帧 (0xFE)。
   *        Send save-zero-point frame (0xFE).
   */
  void SaveZeroPoint() override { static_cast<void>(SendSpecialCmd(0xFEU)); }

  /**
   * @brief 位置速度模式：目标位置 (rad) 和速度上限 (rad/s)。
   *        POS_VEL uses the configured full CAN ID (e.g. 0x102) and two LE floats.
   */
  LibXR::ErrorCode PositionControl(float pos, float speed_limit)
  {
    if (IsOverTemp())
    {
      Disable();
      return LibXR::ErrorCode::STATE_ERR;
    }
    if (!std::isfinite(pos) || !std::isfinite(speed_limit) || speed_limit < 0.0f ||
        !std::isfinite(param_.p_max) || param_.p_max <= 0.0f ||
        !std::isfinite(param_.v_max) || param_.v_max <= 0.0f)
    {
      return LibXR::ErrorCode::ARG_ERR;
    }

    pos = std::clamp(pos, -param_.p_max, param_.p_max);
    // Direction applies to the target only. The speed limit is a magnitude.
    const float payload[2] = {param_.reverse ? -pos : pos,
                              std::min(speed_limit, param_.v_max)};
    static_assert(sizeof(payload) == 8);
    LibXR::CAN::ClassicPack tx_pack{};
    tx_pack.id = param_.can_id;
    tx_pack.type = LibXR::CAN::Type::STANDARD;
    tx_pack.dlc = 8;
    std::memcpy(tx_pack.data, payload, sizeof(payload));
    return can_->AddMessage(tx_pack);
  }

  /**
   * @brief 打包并发送 MIT 控制帧；非法浮点输入或超温 (>90℃) 时拒绝发送。
   *        Pack and transmit an MIT control frame; rejects non-finite inputs or overtemp
   *        (>90 C).
   *
   * @param pos 目标位置 (rad)。
   *            Target position (rad).
   * @param vel 目标角速度 (rad/s)。
   *            Target angular velocity (rad/s).
   * @param kp 位置刚度系数。
   *           Position proportional gain.
   * @param kd 速度阻尼系数。
   *           Velocity derivative gain.
   * @param tor 前馈力矩 (N·m)。
   *            Feedforward torque (N·m).
   * @return 发送入队返回 ErrorCode::OK 或队列错误；非法参数返回 ARG_ERR；超温返回
   *         STATE_ERR。
   *         Queue ErrorCode on transmit; ARG_ERR on non-finite input; STATE_ERR on
   *         overtemp.
   */
  LibXR::ErrorCode MITControl(float pos, float vel, float kp, float kd, float tor)
  {
    if (!std::isfinite(pos) || !std::isfinite(vel) || !std::isfinite(kp) ||
        !std::isfinite(kd) || !std::isfinite(tor))
    {
      return LibXR::ErrorCode::ARG_ERR;
    }

    if (has_feedback_ && feedback_.temp > 90.0f)
    {
      Disable();
      XR_LOG_WARN("VanguardDMMotor %u overtemp (%.1f C), disabled",
                  static_cast<unsigned>(param_.can_id),
                  static_cast<double>(feedback_.temp));
      return LibXR::ErrorCode::STATE_ERR;
    }

    pos = std::clamp(pos, -param_.p_max, param_.p_max);
    vel = std::clamp(vel, -param_.v_max, param_.v_max);
    tor = std::clamp(tor, -param_.t_max, param_.t_max);
    kp = std::clamp(kp, 0.0f, param_.kp_max);
    kd = std::clamp(kd, 0.0f, param_.kd_max);

    const float send_pos = param_.reverse ? -pos : pos;
    const float send_vel = param_.reverse ? -vel : vel;
    const float send_tor = param_.reverse ? -tor : tor;

    const uint16_t pos_u = FloatToUint(send_pos, -param_.p_max, param_.p_max, 16);
    const uint16_t vel_u = FloatToUint(send_vel, -param_.v_max, param_.v_max, 12);
    const uint16_t tor_u = FloatToUint(send_tor, -param_.t_max, param_.t_max, 12);
    const uint16_t kp_u = FloatToUint(kp, 0.0f, param_.kp_max, 12);
    const uint16_t kd_u = FloatToUint(kd, 0.0f, param_.kd_max, 12);

    LibXR::CAN::ClassicPack tx_pack{};
    tx_pack.id = param_.can_id;
    tx_pack.type = LibXR::CAN::Type::STANDARD;
    tx_pack.dlc = 8;
    tx_pack.data[0] = static_cast<uint8_t>((pos_u >> 8) & 0xFF);
    tx_pack.data[1] = static_cast<uint8_t>(pos_u & 0xFF);
    tx_pack.data[2] = static_cast<uint8_t>((vel_u >> 4) & 0xFF);
    tx_pack.data[3] = static_cast<uint8_t>(((vel_u & 0xF) << 4) | ((kp_u >> 8) & 0xF));
    tx_pack.data[4] = static_cast<uint8_t>(kp_u & 0xFF);
    tx_pack.data[5] = static_cast<uint8_t>((kd_u >> 4) & 0xFF);
    tx_pack.data[6] = static_cast<uint8_t>(((kd_u & 0xF) << 4) | ((tor_u >> 8) & 0xF));
    tx_pack.data[7] = static_cast<uint8_t>(tor_u & 0xFF);
    return can_->AddMessage(tx_pack);
  }

  /**
   * @brief 监控周期空钩子（供静态装配调用）。
   *        Periodic monitor hook for static assembly.
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 携带接收时间戳的 CAN 快照载荷。
   *        CAN frame payload bundled with its receive timestamp.
   */
  struct TimedPack
  {
    LibXR::CAN::ClassicPack pack{};  ///< 接收到的经典 CAN 帧 Received classic CAN frame
    LibXR::MicrosecondTimestamp
        rx_us{};  ///< 接收时间戳（微秒） Receive timestamp in microseconds
  };

  /**
   * @brief 发送 8 字节特殊功能控制帧（前 7 字节填 0xFF，末字节为命令码），最多重试 3 次。
   *        Send an 8-byte special command frame (0xFF padding in bytes 0..6, command
   *        code in byte 7) with up to 3 attempts.
   *
   * @param cmd_byte 特殊命令字节（如 0xFC 使能、0xFD 失能、0xFB 清错、0xFE 零点）。
   *                 Special command byte (e.g., 0xFC enable, 0xFD disable, 0xFB clear
   *                 error, 0xFE save zero).
   * @return 发送入队返回 ErrorCode::OK，否则返回最后一次入队错误码。
   *         ErrorCode::OK if queued, otherwise the last queue error code.
   */
  LibXR::ErrorCode SendSpecialCmd(uint8_t cmd_byte)
  {
    LibXR::CAN::ClassicPack tx_pack{};
    tx_pack.id = param_.can_id;
    tx_pack.type = LibXR::CAN::Type::STANDARD;
    tx_pack.dlc = 8;
    std::memset(tx_pack.data, 0xFF, 7);
    tx_pack.data[7] = cmd_byte;
    LibXR::ErrorCode err = LibXR::ErrorCode::FAILED;
    for (uint8_t attempt = 0U; attempt < 3U; ++attempt)
    {
      err = can_->AddMessage(tx_pack);
      if (err == LibXR::ErrorCode::OK)
      {
        return LibXR::ErrorCode::OK;
      }
    }
    return err;
  }

  /**
   * @brief 将浮点物理量线性限幅并量化为指定位宽的无符号整数。
   *        Clamp and linearly quantize a float physical value into an unsigned integer of
   *        the given bit width.
   *
   * @param x 待量化物理量。
   *          Input physical value.
   * @param x_min 量程下限。
   *              Lower bound of range.
   * @param x_max 量程上限。
   *              Upper bound of range.
   * @param bits 量化位宽。
   *             Quantization bit width.
   * @return 量化后的无符号整数值；当量程跨度非正时返回 0。
   *         Quantized unsigned integer value; returns 0 if span <= 0.
   */
  static uint16_t FloatToUint(float x, float x_min, float x_max, int bits)
  {
    const float span = x_max - x_min;
    if (span <= 0.0f)
    {
      return 0U;
    }
    const float clamped = std::clamp(x, x_min, x_max);
    return static_cast<uint16_t>((clamped - x_min) * static_cast<float>((1 << bits) - 1) /
                                 span);
  }

  /**
   * @brief 将量化整数线性反量化为指定区间的浮点物理量。
   *        Linearly dequantize an integer value back into a float physical value.
   *
   * @param x_int 量化整数值。
   *              Quantized integer value.
   * @param x_min 量程下限。
   *              Lower bound of range.
   * @param x_max 量程上限。
   *              Upper bound of range.
   * @param bits 量化位宽。
   *             Quantization bit width.
   * @return 反量化后的物理量浮点值。
   *         Dequantized floating-point physical value.
   */
  static float UintToFloat(int x_int, float x_min, float x_max, int bits)
  {
    const float span = x_max - x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + x_min;
  }

  /**
   * @brief CAN 反馈帧接收回调：校验帧长后将帧与当前微秒时间戳写入无锁快照。
   *        CAN feedback RX callback: validates DLC and stores the frame with timestamp
   *        into the lock-free snapshot.
   *
   * @param in_isr 是否在中断上下文中执行。
   *               Whether invoked from an interrupt context.
   * @param self VanguardDMMotor 实例指针。
   *             VanguardDMMotor instance pointer.
   * @param pack 接收到的经典 CAN 数据帧。
   *             Received classic CAN frame.
   */
  static void RxCallback(bool in_isr, VanguardDMMotor* self,
                         const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);
    if (pack.dlc < 8U)
    {
      return;
    }
    self->feedback_frame_.Store(TimedPack{pack, LibXR::Timebase::GetMicroseconds()});
  }

  /**
   * @brief 解码 DM 电机 8 字节 CAN 反馈帧并更新内部 feedback_ 缓存。
   *        Decode an 8-byte DM motor CAN feedback frame and update feedback_.
   *
   * @param pack 待解码的经典 CAN 数据帧。
   *             Classic CAN frame to decode.
   */
  void Decode(const LibXR::CAN::ClassicPack& pack)
  {
    Motor::Feedback fb{};
    fb.error_id = pack.data[0] & 0x0F;
    fb.state = pack.data[0] >> 4;
    fb.position = UintToFloat(
        static_cast<int>((static_cast<uint16_t>(pack.data[1]) << 8) | pack.data[2]),
        -param_.p_max, param_.p_max, 16);
    fb.omega = UintToFloat(static_cast<int>((static_cast<uint16_t>(pack.data[3]) << 4) |
                                            (pack.data[4] >> 4)),
                           -param_.v_max, param_.v_max, 12);
    fb.velocity = fb.omega * 60.0f / static_cast<float>(LibXR::TWO_PI);
    fb.torque = UintToFloat(
        static_cast<int>((static_cast<uint16_t>(pack.data[4] & 0xF) << 8) | pack.data[5]),
        -param_.t_max, param_.t_max, 12);
    fb.temp =
        static_cast<float>(pack.data[6] > pack.data[7] ? pack.data[6] : pack.data[7]);

    if (param_.reverse)
    {
      fb.position = -fb.position;
      fb.velocity = -fb.velocity;
      fb.torque = -fb.torque;
      fb.omega = -fb.omega;
    }
    fb.abs_angle = fb.position;
    feedback_ = fb;
  }

  Param param_;                 ///< 电机配置参数 Motor configuration parameters
  LibXR::CAN* can_;             ///< 绑定的 CAN 总线指针 Pointer to the bound CAN bus
  uint16_t feedback_id_;        ///< 解析后的反馈 CAN ID Resolved feedback CAN ID
  Motor::Feedback feedback_{};  ///< 最近解码的电机反馈缓存 Latest decoded motor feedback
  bool has_feedback_ = false;   ///< 是否已收到至少一帧反馈 Whether any feedback arrived
  LibXR::MicrosecondTimestamp last_online_time_ =
      0;  ///< 最近一次有效反馈时间戳（微秒） Timestamp of latest valid feedback (us)
  LibXR::LatestSnapshot<TimedPack> feedback_frame_{
      TimedPack{}};  ///< 反馈帧无锁最新快照缓冲区 Lock-free latest-snapshot RX buffer
};
