#pragma once

#include "smc.hpp"
#include <librm.hpp>
#include <limits>

namespace Motor {

inline constexpr float kRpmToRadPerSec = static_cast<float>(M_PI) * 2.0f / 60.0f;
inline constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);
inline constexpr float kDegToRad = static_cast<float>(M_PI) / 180.0f;

namespace GM6020 {

// GM6020 电机参数
inline constexpr float kVoltageCmdLimit = 30000.0f;
inline constexpr float kBusVoltage = 24.0f;
inline constexpr float kTorqueConstant = 0.741f;
inline constexpr float kPhaseResistance = 1.8f;
inline constexpr float kSpeedConstantRpmPerVolt = 13.33f;
inline constexpr float kBackEmfConstant = 60.0f / (2.0f * static_cast<float>(M_PI) * kSpeedConstantRpmPerVolt);

inline float VoltageCmdToTorque(const float voltage_cmd, const float speed_rad_per_sec) {
  const float voltage = voltage_cmd / kVoltageCmdLimit * kBusVoltage;
  return kTorqueConstant / kPhaseResistance * (voltage - kBackEmfConstant * speed_rad_per_sec);
}

inline float TorqueToVoltageCmd(const float torque_nm, const float speed_rad_per_sec) {
  const float voltage =
      torque_nm * kPhaseResistance / kTorqueConstant + kBackEmfConstant * speed_rad_per_sec;
  return rm::modules::Clamp(voltage / kBusVoltage * kVoltageCmdLimit, -kVoltageCmdLimit, kVoltageCmdLimit);
}

} // namespace Motor::GM6020

} // namespace Motor

enum class MotorMode {
  kPos,         // 单位置环
  kSpeed,       // 单速度环
  kPosToSpeed,  // 位置速度串级双环
  kSMC,         // 线性滑模控制
  kTSMC,        // 终端滑模控制
  kISMC,        // 积分滑模控制
};

struct EmptySMC {};
template <MotorMode M>
struct SMCSelector {
  using type = EmptySMC;
};
template <>
struct SMCSelector<MotorMode::kSMC> {
  using type = SMC<SMCMode::kSMC>;
};
template <>
struct SMCSelector<MotorMode::kTSMC> {
  using type = SMC<SMCMode::kTSMC>;
};
template <>
struct SMCSelector<MotorMode::kISMC> {
  using type = SMC<SMCMode::kISMC>;
};

template <MotorMode M>
class MotorDriver {
 public:
  MotorDriver() {
    if constexpr (M == MotorMode::kSMC || M == MotorMode::kTSMC || M == MotorMode::kISMC) {
      smc_.SetCircularCycle(M_PI * 2, true);
    } else if constexpr (M == MotorMode::kPos || M == MotorMode::kSpeed || M == MotorMode::kPosToSpeed) {
      pid_.position.SetDiffFirst(false)
          .SetCircular(true)
          .SetCircularCycle(M_PI * 2)
          .SetFuzzy(true)
          .SetFuzzyErrorScale(M_PI)
          .SetDiffLpfAlpha(0.2f);
    }
    if constexpr (M == MotorMode::kPosToSpeed) {
      this->SetSpeed(std::numeric_limits<float>::infinity());  // 速度不限幅
    }
  };

  void Update(const float raw_position, const float raw_speed, const float dt = 1.f);
  void UpdateWithImu(const float raw_imu_position, const float raw_enc_position, const float input_speed,
                     const float dt);

  void SetSpeed(float target_speed, float speed_feedforward = 0.f);
  void SetPosition(float target_position);
  void SetFeedforward(float speed_feedforward = 0.f, float output_feedforward = 0.f);
  void SetOutputLimits(const float min, const float max, const bool is_enabled = true);  // 最终输出限幅
  void SetPositionLimits(const float min, const float max,
                         const bool is_enabled = true);  // 机械位置限幅（无imu同目标限幅）
  void SetTargetLimits(const float min, const float max, const bool is_enabled = true);  // 目标值限幅

  void Enable(const bool is_enable) { is_enable_ = is_enable; }
  void EnableOutputLimits(const bool is_enable) { is_output_limits_ = is_enable; }
  void EnablePositionLimits(const bool is_enable) { is_position_limits_ = is_enable; }
  void EnableTargetLimits(const bool is_enable) { is_target_limits_ = is_enable; }

  // 对外接口
  [[nodiscard]] auto &smc() { return smc_; }
  [[nodiscard]] auto &pid() { return pid_; }
  [[nodiscard]] const auto &state() const { return state_; }
  [[nodiscard]] const auto &target() const { return target_; }
  [[nodiscard]] const auto &output() const { return output_; }

 private:
  bool is_enable_{false};           // 启用开关
  bool is_output_limits_{false};    // 输出限位
  bool is_target_limits_{false};    // 目标限位，仅对位置模式有效，速度模式无效
  bool is_position_limits_{false};  // 机械限位，仅对位置模式有效，速度模式无效

  typename SMCSelector<M>::type smc_;

  struct {
    rm::modules::PID speed, position;
  } pid_{};

  struct {
    float speed, position;
  } state_{};

  struct {
    ///< 物理电机限位
    float min_position{-std::numeric_limits<float>::infinity()};
    float max_position{std::numeric_limits<float>::infinity()};
    ///< 目标值限位
    float min_target{-std::numeric_limits<float>::infinity()};
    float max_target{std::numeric_limits<float>::infinity()};
    ///< 电机输出限幅
    float min_out{-std::numeric_limits<float>::infinity()};
    float max_out{std::numeric_limits<float>::infinity()};
  } limits_{};

  struct {
    float speed, position;
    float speed_ff;   ///< 速度前馈
    float output_ff;  ///< 控制量前馈，控制量具体是力矩、电流或者什么，取决于电机驱动
  } target_{};

  float output_{};

  void CalcOutput(float target_position, const float dt);
  float ApplyPositionLimits(float target_world_pos, float current_world_pos, float encoder_pos) const;
};

/**
 * 示例
 */
/**
// 声明
MotorDriver<MotorMode::kISMC> yaw_motor;

// PID 初始化
yaw_motor.Enable(true);    // 使能
yaw_motor.SetOutputLimits(-30000, 30000);    // 设置目标限位
yaw_motor.pid().position.SetKp(60.0f).SetKi(0.0f).SetKd(700.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);   // 设置参数
yaw_motor.pid().speed.SetKp(60.0f).SetKi(0.0f).SetKd(700.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);

// SMC 初始化
yaw_motor.Enable(true);
yaw_motor.SetOutputLimits(-30000, 30000);    // 设置目标限位
yaw_motor.smc().ISMCInit(35, 120, 0.08, 10, 1, 1, 0.00, 0, 10, 0.01);

// Update
yaw_motor.SetPosition(yaw_target);
yaw_motor.Update(yaw_position, yaw_speed, dt);
yaw_motor.SetFeedforward(speed_feedforward, output_feedforward);
yaw_torque = yaw_motor.output().yaw;

// 如果需要电机位置作为限位，imu 更新使用 UpdateWithImu
yaw_motor.SetPosition(yaw_target);
yaw_motor.UpdateWithImu(yaw_imu_position, yaw_enc_position, yaw_speed, dt);
yaw_motor.SetFeedforward(speed_feedforward, output_feedforward);
yaw_torque = yaw_motor.output().yaw;
**/

