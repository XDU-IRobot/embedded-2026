#ifndef GIMBAL_HPP
#define GIMBAL_HPP

#include <librm.hpp>

#include "main.hpp"
#include "identifier.hpp"

using namespace rm;

inline class Gimbal {
 public:
  StateMachineType GimbalMove_ = {kNoForce};              // 云台运动状态
  PitchGravity::Sampler<21> pitch_sampler_{-0.4f, 0.2f};  // 重力补偿采样器

  f32 pitch_torque_ = 0.0f;  // pitch轴力矩数据

 private:
  // EncoderCounter identify_yaw_encoder_counter_;

  f32 gimbal_yaw_target_ = 0.0f;    // 云台上部yaw轴目标数据
  f32 gimbal_pitch_target_ = 0.0f;  // 云台pitch轴目标数据

  f32 ammo_speed_ = -6200.0f;  // 摩擦轮速度

  f32 Ts = 0.002f;
  // f32 Kf = 1.0f;

  f32 yaw_torque_ = 0.0f;
  f32 yaw_current_ = 0.0f;
  // f32 yaw_speed_ff = 0.0f;
  f32 last_yaw_target = 0.0f;
  f32 last_pitch_target_ = 0.0f;
  f32 last_yaw_speed_ref_ = 0.0f;
  f32 last_pitch_speed_ref_ = 0.0f;

  // f32 ff_verify_time_s_ = 0.0f;
  // f32 identify_time_s_ = 0.0f;
  // f32 identify_yaw_center_ = 0.0f;
  // f32 identify_pitch_center_ = 0.0f;
  // f32 identify_yaw_position_ = 0.0f;
  // f32 identify_yaw_speed_ = 0.0f;
  // f32 identify_pitch_position_ = 0.0f;
  // f32 identify_pitch_speed_ = 0.0f;

  f32 yaw_speed_ref = 0.0f;
  f32 pitch_speed_ref = 0.0f;
  f32 yaw_accel_ref = 0.0f;
  f32 pitch_accel_ref = 0.0f;

  u16 heat_limit_ = 0;    // 热量上限值
  u16 heat_current_ = 0;  // 热量实时值

  u16 single_shoot_time_ = 0;  // 单发时长

  bool single_shoot_flag_ = false;  // 单发标志

  bool DM_enable_flag_ = false;  // 4310电机使能标志

  // 开火延迟测量
  enum FireDelayState { kFdIdle, kFdArmed, kFdDropped };
  FireDelayState fd_state_ = kFdIdle;
  uint32_t fd_tick_ = 0;
  float fd_peak_rpm_ = 0.0f;
  uint32_t fd_arm_tick_ = 0;
  float fd_sum_ms_ = 0.0f;
  int fd_count_ = 0;

  bool scan_yaw_flag_ = false;    // 扫描yaw轴方向标识位
  bool scan_pitch_flag_ = false;  // 扫描pitch轴方向标识位

  bool DF_flag_ = false;   // 大符标志
  bool XF_flag_ = false;   // 小符标志
  bool DF_state_ = false;  // 大符状态
  bool XF_state_ = false;  // 小符状态

  const f32 sensitivity_yaw_ = 0.01f;     // 云台上部yaw轴灵敏度
  const f32 sensitivity_pitch_ = 0.01f;   // 云台pitch轴灵敏度
  const f32 highest_pitch_angle_ = 0.4f;  // 云台pitch轴最高（弧度制）
  const f32 lowest_pitch_angle_ = -0.6f;  // 云台pitch轴最低（弧度制）

  GimbalIdentifier identifier_{Ts};

 public:
  void GimbalInit();

  void GimbalTask();

  // void GimbalIdentifyDataSend();

  float GetFireDelayAvg() const { return fd_count_ > 0 ? fd_sum_ms_ / static_cast<float>(fd_count_) : 0.0f; }

  [[nodiscard]] f32 yaw_target() const { return gimbal_yaw_target_; }
  [[nodiscard]] f32 pitch_target() const { return gimbal_pitch_target_; }
  [[nodiscard]] f32 yaw_speed_reference() const { return yaw_speed_ref; }
  [[nodiscard]] f32 pitch_speed_reference() const { return pitch_speed_ref; }
  [[nodiscard]] f32 yaw_accel_reference() const { return yaw_accel_ref; }
  [[nodiscard]] f32 pitch_accel_reference() const { return pitch_accel_ref; }
  [[nodiscard]] f32 yaw_feedforward_torque() const { return yaw_torque_; }
  [[nodiscard]] f32 yaw_command() const { return yaw_current_; }
  [[nodiscard]] f32 pitch_command() const { return pitch_torque_; }
  [[nodiscard]] auto identifier() const { return identifier_; }

 private:
  void GimbalStateUpdate();

  void GimbalRCTargetUpdate();

  // void GimbalScanTargetUpdate();

  void GimbalAimbotTargetUpdate();

  void GimbalDownYawFollow();

  // void GimbalMovePIDUpdate();

  void ApplyNormalGimbalPID();

  // void ApplyIdentifyGimbalPID();

  void GimbalIdentifyUpdate();

  // void GimbalIdentifyTargetUpdate();

  // void GimbalIdentifyMoveUpdate();

  // void GimbalFfVerifyUpdate();

  void GimbalMatchUpdate();

  void GimbalEnableUpdate();

  void GimbalDisableUpdate();

  void DaMiaoMotorEnable();

  void DaMiaoMotorDisable();

  void ShootEnableUpdate();

  void ShootDisableUpdate();

  void SetMotorCurrent();

  void EulerToQuaternion(f32 yaw, f32 pitch, f32 roll);

  void GimbalMoveUpdate();

  void GimbalPitchGravityCalc();

  void SetEncoderZero();
} *gimbal;

#endif  // GIMBAL_HPP
