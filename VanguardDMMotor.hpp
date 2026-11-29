#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 达妙 DM 电机 CAN 驱动（支持自定义 MIT 量程 ±π/10/10 与在线超时检测）/ Damiao DM motor CAN driver with configurable MIT ranges and online timeout tracking
depends:
- id: QDU-Robomaster/Motor
  ref: same-or-dev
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
 * @brief 达妙（DM）电机 CAN 驱动，支持 DM4310/DM6006/DM6220 自定义量程及显式在线状态跟踪。
 */
class VanguardDMMotor : public Motor
{
 public:
  /**
   * @brief 电机配置参数。
   */
  struct Param
  {
    uint16_t can_id = 1;       ///< 控制命令 CAN 标准 ID
    uint16_t feedback_id = 0;  ///< 反馈帧 CAN 标准 ID；为 0 时默认 0x10 + can_id
    bool reverse = false;      ///< 是否对反馈与下发位置/速度/力矩取反
    float p_max = 3.14159265f; ///< MIT 位置量程 (rad)
    float v_max = 10.0f;       ///< MIT 速度量程 (rad/s)
    float t_max = 10.0f;       ///< MIT 力矩量程 (N·m)
    float kp_max = 500.0f;     ///< MIT 刚度上限
    float kd_max = 5.0f;       ///< MIT 阻尼上限
    uint32_t timeout_ms = 200; ///< 反馈离线超时阈值 (ms)
  };

  /**
   * @brief 构造 VanguardDMMotor 并注册反馈接收过滤器。
   */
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
      : param_(param),
        can_(std::addressof(can_bus)),
        feedback_id_(param.feedback_id != 0U
                         ? param.feedback_id
                         : static_cast<uint16_t>(0x10U + param.can_id))
  {
    auto rx_callback = LibXR::CAN::Callback::Create(
        [](bool in_isr, VanguardDMMotor* self, const LibXR::CAN::ClassicPack& pack)
        { RxCallback(in_isr, self, pack); },
        this);
    can_->Register(rx_callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, feedback_id_, feedback_id_);
  }

  /**
   * @brief 发送使能帧 (0xFC)；超温时拒绝使能并下发失能帧。
   */
  void Enable() override
  {
    if (IsOverTemp())
    {
      Disable();
      return;
    }
    SendSpecialCmd(0xFCU);
  }

  /**
   * @brief 发送失能帧 (0xFD)。
   */
  void Disable() override { SendSpecialCmd(0xFDU); }

  /**
   * @brief 松开电机，发送失能帧 (0xFD)。
   */
  void Relax() override { Disable(); }

  /**
   * @brief 取出最新反馈并解码；未收到过反馈或超过 timeout_ms 未刷新返回 NO_RESPONSE。
   */
  LibXR::ErrorCode Update() override
  {
    TimedPack timed;
    const auto now = LibXR::Timebase::GetMicroseconds();
    if (feedback_frame_.LoadLatest(timed))
    {
      Decode(timed.pack);
      has_feedback_ = true;
      last_online_time_ = timed.rx_us;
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

    if ((now - last_online_time_).ToMillisecond() > param_.timeout_ms)
    {
      return LibXR::ErrorCode::NO_RESPONSE;
    }

    return LibXR::ErrorCode::OK;
  }

  /**
   * @brief 查询电机反馈是否在指定超时窗口内在线。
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

  bool HasFeedback() const { return has_feedback_; }
  bool IsOverTemp() const { return has_feedback_ && feedback_.temp > 90.0f; }
  uint16_t GetCanId() const { return param_.can_id; }

  const Feedback& GetFeedback() override { return feedback_; }

  /**
   * @brief 按控制模式下发控制帧（需确保已收到有效反馈且使能）。
   */
  void Control(const MotorCmd& cmd) override
  {
    switch (cmd.mode)
    {
      case ControlMode::MODE_TORQUE:
        MITControl(0.0f, 0.0f, 0.0f, 0.0f, cmd.torque);
        break;
      case ControlMode::MODE_MIT:
        MITControl(cmd.position, cmd.velocity, cmd.kp, cmd.kd, cmd.torque);
        break;
      default:
        break;
    }
  }

  /**
   * @brief 发送清错帧 (0xFB)；超温时拒绝清错并保持失能。
   */
  void ClearError() override
  {
    if (IsOverTemp())
    {
      Disable();
      return;
    }
    SendSpecialCmd(0xFBU);
  }

  /**
   * @brief 发送保存零点帧 (0xFE)。
   */
  void SaveZeroPoint() override { SendSpecialCmd(0xFEU); }

  /**
   * @brief 发送 MIT 控制帧；输入非有限或超温 (>90℃) 时安全拦截。
   */
  void MITControl(float pos, float vel, float kp, float kd, float tor)
  {
    if (!std::isfinite(pos) || !std::isfinite(vel) || !std::isfinite(kp) ||
        !std::isfinite(kd) || !std::isfinite(tor))
    {
      return;
    }

    if (has_feedback_ && feedback_.temp > 90.0f)
    {
      Disable();
      XR_LOG_WARN("VanguardDMMotor %u overtemp (%.1f C), disabled",
                  static_cast<unsigned>(param_.can_id),
                  static_cast<double>(feedback_.temp));
      return;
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
    can_->AddMessage(tx_pack);
  }

 private:
  void SendSpecialCmd(uint8_t cmd_byte)
  {
    LibXR::CAN::ClassicPack tx_pack{};
    tx_pack.id = param_.can_id;
    tx_pack.type = LibXR::CAN::Type::STANDARD;
    tx_pack.dlc = 8;
    std::memset(tx_pack.data, 0xFF, 7);
    tx_pack.data[7] = cmd_byte;
    for (uint8_t attempt = 0U; attempt < 3U; ++attempt)
    {
      if (can_->AddMessage(tx_pack) == LibXR::ErrorCode::OK)
      {
        break;
      }
    }
  }

  static uint16_t FloatToUint(float x, float x_min, float x_max, int bits)
  {
    const float span = x_max - x_min;
    if (span <= 0.0f)
    {
      return 0U;
    }
    const float clamped = std::clamp(x, x_min, x_max);
    return static_cast<uint16_t>((clamped - x_min) *
                                 static_cast<float>((1 << bits) - 1) / span);
  }

  static float UintToFloat(int x_int, float x_min, float x_max, int bits)
  {
    const float span = x_max - x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) +
           x_min;
  }

  static void RxCallback(bool in_isr, VanguardDMMotor* self,
                         const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);
    if (pack.dlc < 8U)
    {
      return;
    }
    self->feedback_frame_.Store(
        TimedPack{pack, LibXR::Timebase::GetMicroseconds()});
  }

  void Decode(const LibXR::CAN::ClassicPack& pack)
  {
    feedback_.error_id = pack.data[0] & 0x0F;
    feedback_.state = pack.data[0] >> 4;
    feedback_.position = UintToFloat(
        static_cast<int>((static_cast<uint16_t>(pack.data[1]) << 8) | pack.data[2]),
        -param_.p_max, param_.p_max, 16);
    feedback_.omega = UintToFloat(
        static_cast<int>((static_cast<uint16_t>(pack.data[3]) << 4) |
                         (pack.data[4] >> 4)),
        -param_.v_max, param_.v_max, 12);
    feedback_.velocity = feedback_.omega * 60.0f / static_cast<float>(LibXR::TWO_PI);
    feedback_.torque = UintToFloat(
        static_cast<int>((static_cast<uint16_t>(pack.data[4] & 0xF) << 8) |
                         pack.data[5]),
        -param_.t_max, param_.t_max, 12);
    feedback_.temp =
        static_cast<float>(pack.data[6] > pack.data[7] ? pack.data[6] : pack.data[7]);

    if (param_.reverse)
    {
      feedback_.position = -feedback_.position;
      feedback_.velocity = -feedback_.velocity;
      feedback_.torque = -feedback_.torque;
      feedback_.omega = -feedback_.omega;
    }
    feedback_.abs_angle = feedback_.position;
  }

  struct TimedPack
  {
    LibXR::CAN::ClassicPack pack{};
    LibXR::MicrosecondTimestamp rx_us{};
  };

  Param param_;
  LibXR::CAN* can_;
  uint16_t feedback_id_;
  Motor::Feedback feedback_{};
  bool has_feedback_ = false;
  LibXR::MicrosecondTimestamp last_online_time_ = 0;
  LibXR::LatestSnapshot<TimedPack> feedback_frame_{TimedPack{}};
};
