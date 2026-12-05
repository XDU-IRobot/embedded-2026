#pragma once

#include <librm.hpp>

#include "main.hpp"
#include "gimbal-tool-suite/dynamics/dynamics.hpp"

namespace Dynamics {
constexpr size_t kIdentifyHarmonicCount = 5;
constexpr f32 kIdentifyBaseFreqHz = 0.1f;
constexpr f32 kEncoderTicksPerRev = 8192.0f;
constexpr f32 kRpmToRadPerSec = static_cast<f32>(M_PI) * 2.0f / 60.0f;
constexpr f32 kIdentifyPitchTopLimit = -0.65f;
constexpr f32 kIdentifyPitchBottomLimit = 0.47f;
constexpr f32 kIdentifyPitchCenter = (kIdentifyPitchTopLimit + kIdentifyPitchBottomLimit) * 0.5f;
constexpr f32 kIdentifyYawAmp[kIdentifyHarmonicCount] = {3.5f, -2.0f, 1.2f, -0.8f, 0.5f};
constexpr f32 kIdentifyPitchAmp[kIdentifyHarmonicCount] = {0.34f, -0.18f, 0.11f, -0.07f, 0.04f};
constexpr f32 kGm6020VoltageCmdLimit = 29000.0f;
constexpr f32 kGm6020BusVoltage = 24.0f;
constexpr f32 kGm6020TorqueConstant = 0.741f;
constexpr f32 kGm6020PhaseResistance = 1.8f;
constexpr f32 kGm6020SpeedConstantRpmPerVolt = 13.33f;
constexpr f32 kGm6020BackEmfConstant = 60.0f / (2.0f * static_cast<f32>(M_PI) * kGm6020SpeedConstantRpmPerVolt);
constexpr f32 kNormalFfMaxYawSpeed = 8.0f;
constexpr f32 kNormalFfMaxPitchSpeed = 4.0f;
constexpr f32 kNormalFfMaxYawAccel = 80.0f;
constexpr f32 kNormalFfMaxPitchAccel = 40.0f;

// 使用 gimbal-tool-suite 完整动力学模型（3D 重力补偿），参数来自 ident.ipynb 辨识结果
Gimbal2DofDynamics g_gimbal_dynamics;
bool InitDynamicsTheta() {
  Eigen::Matrix<float, 9, 1> theta;
  theta << 0.11603785, 0.13510521, 0.06316841, 0.08590306, 0.0388916, 0.01889259, 0.56985536, 0.33167135, 0.03996353;
  g_gimbal_dynamics.SetTheta(theta);
  return true;
}
const bool g_dynamics_initialized = InitDynamicsTheta();

struct IdentifyTrajectoryPoint {
  f32 q;
  f32 dq;
  f32 ddq;
};

IdentifyTrajectoryPoint EvaluateIdentifyTrajectory(f32 center, const f32 (&amplitudes)[kIdentifyHarmonicCount], f32 t) {
  IdentifyTrajectoryPoint point{center, 0.0f, 0.0f};
  const f32 wf = 2.0f * static_cast<f32>(M_PI) * kIdentifyBaseFreqHz;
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

f32 PitchRawToIdentifyModel(f32 raw_pitch) { return raw_pitch - kIdentifyPitchCenter; }

f32 YawVoltageCmdToTorque(f32 voltage_cmd, f32 speed_rad_per_sec) {
  const f32 voltage = voltage_cmd / kGm6020VoltageCmdLimit * kGm6020BusVoltage;
  return kGm6020TorqueConstant / kGm6020PhaseResistance * (voltage - kGm6020BackEmfConstant * speed_rad_per_sec);
}

f32 YawTorqueToVoltageCmd(f32 torque_nm, f32 speed_rad_per_sec) {
  const f32 voltage =
      torque_nm * kGm6020PhaseResistance / kGm6020TorqueConstant + kGm6020BackEmfConstant * speed_rad_per_sec;
  return rm::modules::Clamp(voltage / kGm6020BusVoltage * kGm6020VoltageCmdLimit, -kGm6020VoltageCmdLimit,
                            kGm6020VoltageCmdLimit);
}

int AppendFloat(char *buffer, size_t size, f32 value) {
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
}  // namespace Dynamics

void Gimbal::GimbalIdentifyUpdate() {
  // gimbal->ApplyIdentifyGimbalPID();
  // globals->gimbal_controller.EnableSpeedPid(false);  // 设置为纯位置pid模式
  gimbal->identify_yaw_encoder_counter_.Update(globals->yaw_motor->encoder());
  gimbal->identify_yaw_position_ = static_cast<f32>(gimbal->identify_yaw_encoder_counter_.linear_ticks()) /
                                   kEncoderTicksPerRev * 2.0f * static_cast<f32>(M_PI);
  gimbal->identify_yaw_speed_ = static_cast<f32>(globals->yaw_motor->rpm()) * kRpmToRadPerSec;
  gimbal->identify_pitch_position_ = globals->pitch_motor->pos();
  gimbal->identify_pitch_speed_ = globals->pitch_motor->vel();

  gimbal->GimbalIdentifyTargetUpdate();
  gimbal->GimbalIdentifyMoveUpdate();
}

void Gimbal::GimbalIdentifyTargetUpdate() {
  const auto yaw = EvaluateIdentifyTrajectory(gimbal->identify_yaw_center_, kIdentifyYawAmp, gimbal->identify_time_s_);
  const auto pitch =
      EvaluateIdentifyTrajectory(gimbal->identify_pitch_center_, kIdentifyPitchAmp, gimbal->identify_time_s_);

  gimbal->gimbal_yaw_target_ = yaw.q;
  gimbal->gimbal_pitch_target_ = rm::modules::Clamp(pitch.q, kIdentifyPitchTopLimit, kIdentifyPitchBottomLimit);
  gimbal->identify_time_s_ += gimbal->Ts;
}

void Gimbal::GimbalIdentifyMoveUpdate() {
  globals->gimbal_controller.SetTarget(gimbal->gimbal_yaw_target_, gimbal->gimbal_pitch_target_);
  globals->gimbal_controller.Update(gimbal->identify_yaw_position_, 0.0f, gimbal->identify_pitch_position_, 0.0f);
  // gimbal->yaw_current_ =
  //     rm::modules::Clamp(globals->gimbal_controller.output().yaw, -kGm6020VoltageCmdLimit, kGm6020VoltageCmdLimit);
  // gimbal->yaw_torque_ = YawVoltageCmdToTorque(gimbal->yaw_current_, gimbal->identify_yaw_speed_);
  gimbal->yaw_torque_ = globals->gimbal_controller.output().yaw;
  gimbal->yaw_current_ = std::clamp(
      YawTorqueToVoltageCmd(gimbal->yaw_torque_, static_cast<f32>(globals->yaw_motor->rpm()) * kRpmToRadPerSec),
      -kGm6020VoltageCmdLimit, kGm6020VoltageCmdLimit);
  gimbal->pitch_torque_ = rm::modules::Clamp(globals->gimbal_controller.output().pitch, -10.0f, 10.0f);
}

void Gimbal::GimbalFfVerifyUpdate() {
  globals->gimbal_controller.Enable(false);
  // globals->gimbal_controller.EnableSpeedPid(false);
  gimbal->identify_yaw_encoder_counter_.Update(globals->yaw_motor->encoder());
  gimbal->identify_yaw_position_ = static_cast<f32>(gimbal->identify_yaw_encoder_counter_.linear_ticks()) /
                                   kEncoderTicksPerRev * 2.0f * static_cast<f32>(M_PI);
  gimbal->identify_yaw_speed_ = static_cast<f32>(globals->yaw_motor->rpm()) * kRpmToRadPerSec;
  gimbal->identify_pitch_position_ = globals->pitch_motor->pos();
  gimbal->identify_pitch_speed_ = globals->pitch_motor->vel();

  const auto yaw = EvaluateIdentifyTrajectory(0.0f, kIdentifyYawAmp, gimbal->ff_verify_time_s_);
  const auto pitch = EvaluateIdentifyTrajectory(0.0f, kIdentifyPitchAmp, gimbal->ff_verify_time_s_);
  gimbal->gimbal_yaw_target_ = yaw.q;
  gimbal->gimbal_pitch_target_ =
      rm::modules::Clamp(pitch.q + kIdentifyPitchCenter, kIdentifyPitchTopLimit, kIdentifyPitchBottomLimit);

  // 重力补偿验证：dq/ddq 置零，只用实际 pitch 位置计算重力项
  const Eigen::Vector3f g_stationary(0.0f, 0.0f, -9.81f);
  const auto ff =
      g_gimbal_dynamics.ComputeFfDecomposed(yaw.q, pitch.q, yaw.dq, pitch.dq, yaw.ddq, pitch.ddq, g_stationary);

  gimbal->yaw_torque_ = ff.yaw;
  gimbal->yaw_current_ = YawTorqueToVoltageCmd(gimbal->yaw_torque_, gimbal->identify_yaw_speed_);
  gimbal->pitch_torque_ = rm::modules::Clamp(ff.pitch, -10.0f, 10.0f);
  gimbal->ff_verify_time_s_ += gimbal->Ts;
}
