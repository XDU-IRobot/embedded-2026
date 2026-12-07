#pragma once

#include <librm.hpp>

#include "main.hpp"
#include "gimbal-tool-suite/dynamics/dynamics.hpp"

class GimbalIdentifier {
 public:
  // 轨迹点结构体
  struct IdentifyTrajectoryPoint {
    f32 q;
    f32 dq;
    f32 ddq;
  };

  explicit GimbalIdentifier(const f32 ts) : ts_(ts) {}

  // 初始化动力学参数
  // 此处参数值由测试后计算得出
  void InitIdentifier(const Eigen::Matrix<float, 9, 1> &theta,
                      const f32 pitch_min_limit,
                      const f32 pitch_max_limit) {
    dynamics_.SetTheta(theta);

    pitch_min_limit_ = pitch_min_limit;
    pitch_max_limit_ = pitch_max_limit;
    pitch_center_ = (pitch_min_limit + pitch_max_limit) * 0.5f;
  }

  // 系统辨识模式
  // 后续请根据 target() 的值去更新使得目标运动
  void UpdateIdentify(const f32 yaw_position, const f32 yaw_speed, const f32 pitch_position, const f32 pitch_speed) {
    state_.yaw_position = yaw_position;
    state_.yaw_speed = yaw_speed;
    state_.pitch_position = pitch_position;
    state_.pitch_speed = pitch_speed;

    IdentifyTargetUpdate();
  }

  // 前馈验证模式
  void UpdateFfVerify();

  template <rm::usize RxBufSize>
  void IdentifyDataSend(rm::hal::Serial<RxBufSize> *ident_uart) {
    char tx_buf[128]{};
    int len = std::snprintf(tx_buf, sizeof(tx_buf), "%lu,", static_cast<unsigned long>(identify_timestamp_s_ * 1000.0f));
    len += AppendFloat(tx_buf + len, sizeof(tx_buf) - len, state_.yaw_torque);
    len += std::snprintf(tx_buf + len, sizeof(tx_buf) - len, ",");
    len += AppendFloat(tx_buf + len, sizeof(tx_buf) - len, state_.yaw_position);
    len += std::snprintf(tx_buf + len, sizeof(tx_buf) - len, ",");
    len += AppendFloat(tx_buf + len, sizeof(tx_buf) - len, state_.yaw_speed);
    len += std::snprintf(tx_buf + len, sizeof(tx_buf) - len, ",");
    len += AppendFloat(tx_buf + len, sizeof(tx_buf) - len, state_.pitch_torque);
    len += std::snprintf(tx_buf + len, sizeof(tx_buf) - len, ",");
    len += AppendFloat(tx_buf + len, sizeof(tx_buf) - len, PitchRawToIdentifyModel(state_.pitch_position));
    len += std::snprintf(tx_buf + len, sizeof(tx_buf) - len, ",");
    len += AppendFloat(tx_buf + len, sizeof(tx_buf) - len, state_.pitch_speed);
    len += std::snprintf(tx_buf + len, sizeof(tx_buf) - len, "\r\n");
    if (len <= 0) {
      return;
    }
    if (static_cast<size_t>(len) >= sizeof(tx_buf)) {
      len = sizeof(tx_buf) - 1;
    }
    ident_uart->Write(reinterpret_cast<const u8 *>(tx_buf), static_cast<usize>(len), 500);
  }

  void SetIdentifyCenter(const f32 yaw_center, const f32 pitch_center) {
    yaw_identify_center_ = yaw_center;
    pitch_identify_center_ = pitch_center;
  }

  f32 PitchRawToIdentifyModel(const f32 raw_pitch) const { return raw_pitch - pitch_center_; }

  auto ComputeFf(float q1, float q2, float dq1, float dq2, float ddq1, float ddq2, const Eigen::Vector3f& g) const {
    return dynamics_.ComputeFf(q1, q2, dq1, dq2, ddq1, ddq2, g);
  }

  [[nodiscard]] auto state() const { return state_; }
  [[nodiscard]] auto target() const { return target_; }
  [[nodiscard]] auto dynamics() const { return dynamics_; }

 private:
  // ================= 常量定义 =================
  static constexpr size_t kIdentifyHarmonicCount = 5;
  static constexpr f32 kIdentifyBaseFreqHz = 0.1f;
  static constexpr f32 kEncoderTicksPerRev = 8192.0f;

  // 辨识轨迹的振幅参数
  static constexpr f32 kIdentifyYawAmp[kIdentifyHarmonicCount] = {3.5f, -2.0f, 1.2f, -0.8f, 0.5f};
  static constexpr f32 kIdentifyPitchAmp[kIdentifyHarmonicCount] = {0.34f, -0.18f, 0.11f, -0.07f, 0.04f};

  // ================= 内部状态变量 =================
  f32 ts_;   // 采样周期
  f32 identify_timestamp_s_{0.f};    // 时间戳
  f32 verify_timestamp_s_{0.f};

  f32 yaw_identify_center_{0.f};
  f32 pitch_identify_center_{0.f};

  f32 pitch_max_limit_{std::numeric_limits<float>::infinity()};   // pitch 限位最大值
  f32 pitch_min_limit_{-std::numeric_limits<float>::infinity()};  // pitch 限位最小值
  f32 pitch_center_{};

  struct {
    f32 yaw_position;
    f32 yaw_speed;
    f32 pitch_position;
    f32 pitch_speed;
    f32 yaw_torque;
    f32 pitch_torque;
  } state_{};

  struct {
    f32 yaw;
    f32 pitch;
  } target_{};

  // 动力学模型对象
  Gimbal2DofDynamics dynamics_;

  static IdentifyTrajectoryPoint EvaluateIdentifyTrajectory(const f32 center,
                                                            const f32 (&amplitudes)[kIdentifyHarmonicCount],
                                                            const f32 t) {
    IdentifyTrajectoryPoint point{center, 0.0f, 0.0f};
    constexpr f32 wf = 2.0f * static_cast<f32>(M_PI) * kIdentifyBaseFreqHz;
    for (size_t i = 0; i < kIdentifyHarmonicCount; ++i) {
      const f32 k = static_cast<f32>(i + 1);
      const f32 kwf = k * wf;
      const f32 phase = kwf * t;
      point.q += amplitudes[i] * std::sin(phase);
      point.dq += amplitudes[i] * kwf * std::cos(phase);
      point.ddq -= amplitudes[i] * kwf * kwf * std::sin(phase);
    }
    return point;
  }

  static int AppendFloat(char *buffer, size_t size, f32 value) {
    if (size == 0) {
      return 0;
    }
    const bool negative = value < 0.0f;
    f32 abs_value = negative ? -value : value;
    unsigned long integer_part = static_cast<unsigned long>(abs_value);
    unsigned long fractional_part =
        static_cast<unsigned long>((abs_value - static_cast<f32>(integer_part)) * 1000000.0f + 0.5f);
    if (fractional_part >= 1000000UL) {
      ++integer_part;
      fractional_part -= 1000000UL;
    }
    return std::snprintf(buffer, size, "%s%lu.%06lu", negative ? "-" : "", integer_part, fractional_part);
  }

  void IdentifyTargetUpdate() {
    const auto yaw =
      EvaluateIdentifyTrajectory(yaw_identify_center_, kIdentifyYawAmp, identify_timestamp_s_);
    const auto pitch =
      EvaluateIdentifyTrajectory(pitch_identify_center_, kIdentifyPitchAmp, identify_timestamp_s_);

    target_.yaw = yaw.q;
    target_.pitch = rm::modules::Clamp(pitch.q, pitch_min_limit_, pitch_max_limit_);
    identify_timestamp_s_ += ts_;
  }
};
