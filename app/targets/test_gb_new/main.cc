#include <librm.hpp>

#include "can.h"
#include "usart.h"
#include "spi.h"

#include "timer_task.hpp"

#include "main.hpp"
#include "Gimbal.hpp"
#include "freemaster.hpp"

using namespace rm;

void MainLoop() {
  globals->time++;
  globals->SubLoop1000Hz();
  if (globals->time % 2 == 0) globals->SubLoop500Hz();
  if (globals->time % 4 == 0) globals->SubLoop250Hz();
  if (globals->time % 10 == 0) globals->SubLoop100Hz();
  if (globals->time % 20 == 0) globals->SubLoop50Hz();
  if (globals->time % 100 == 0) globals->SubLoop10Hz();
}

extern "C" [[noreturn]] void AppMain(void) {
  rm::Sleep(std::chrono::milliseconds(100));
  globals = new GlobalWarehouse;
  gimbal = new Gimbal;
  globals->Init();

  // // 创建主循环定时任务，定频 500Hz
  // TimerTask mainloop_500hz{
  //     &htim13,                                   //
  //     etl::delegate<void()>::create<MainLoop>()  //
  // };
  // mainloop_500hz.SetPrescalerAndPeriod(168 - 1, 1000 - 1);  // 84MHz / 168 / 1000 = 500Hz
  // mainloop_500hz.Start();

  // 创建主循环定时任务，定频 1000Hz
  TimerTask mainloop_1khz{
      &htim13,                                   //
      etl::delegate<void()>::create<MainLoop>()  //
  };
  mainloop_1khz.SetPrescalerAndPeriod(84 - 1, 1000 - 1);  // 84MHz / 84 / 1000 = 1000Hz
  mainloop_1khz.Start();

  for (;;) {
    __WFI();
  }
}

void GlobalWarehouse::Init() {
  buzzer = new Buzzer;
  led = new LED;

  can1 = new rm::hal::Can{hcan1};
  can2 = new rm::hal::Can{hcan2};
  aimbot_communicator = new rm::device::AimbotCanCommunicator{*can2};
  dbus = new rm::hal::Serial<18>{huart3, false, true};
  ident_uart = new rm::hal::Serial<128>{huart6, false, true};

  imu_uart = new rm::hal::Serial<1024>{huart1, false, true};
  imu = new rm::device::HipnucImu{*imu_uart};
  // imu->SetHeartbeatTimeout(std::chrono::milliseconds(100));
  // imu = new rm::device::BMI088{hspi1, CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, CS1_GYRO_GPIO_Port, CS1_GYRO_Pin};
  rc = new rm::device::DR16{*dbus};
  rc->SetHeartbeatTimeout(std::chrono::milliseconds(100));
  // DM4310 MIT：CAN2 反馈 ID 0x12，控制 ID 0x02
  yaw_motor = new rm::device::DmMotor<rm::device::DmMotorControlMode::kMit>  //
      {*can1, {0x12, 0x02, 12.5f, 30.0f, 10.0f, {0.0f, 500.0f}, {0.0f, 5.0f}}};
  // DM4310 MIT：CAN2 反馈 ID 0x11，控制 ID 0x01
  pitch_motor = new rm::device::DmMotor<rm::device::DmMotorControlMode::kMit>  //
      {*can1, {0x11, 0x01, 12.5f, 30.0f, 10.0f, {0.0f, 500.0f}, {0.0f, 5.0f}}};

  // 波形生成器
  yaw_wave = WaveFactory::Trapezoid(4.f, 0.1745f / 2, 0.2f, 0.2f, 0.1);
  pitch_wave = WaveFactory::Trapezoid(6.f, 0.1745f / 2, 0.2f, 0.2f, 0.2);

  device_rc << rc;                            // 遥控器
  device_gimbal << yaw_motor << pitch_motor;  // 云台电机
  device_nuc << aimbot_communicator;          // NUC

  can1->SetFilter(0, 0);
  can2->SetFilter(0, 0);
  can1->Begin();
  can2->Begin();
  imu->Begin();
  rc->Begin();
  ident_uart->Start();
  buzzer->Init();
  led->Init();

  led_controller.SetPattern<modules::led_pattern::GreenBreath>();
  buzzer_controller.Play<modules::buzzer_melody::Startup>();

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);

  globals->GimbalSMCInit();
  globals->GimbalPIDInit();
  gimbal->GimbalInit();

  freemaster_init();

  printf("Welcome To RM");
}

void GlobalWarehouse::GimbalSMCInit() {
  // 初始化 SMC
  // gimbal_controller.motor().yaw.smc().SMCInit(30, 60, 0.004, 10, 1, 0.0, 0, 5, 1);
  // gimbal_controller.motor().pitch.smc().SMCInit(50, 100, 0.005, 10, 1, 0.0, 0, 5, 1);

  // // 随动 IMU ISMC
  // gimbal_controller.motor().yaw.smc().ISMCInit(35, 120, 0.08, 10, 1, 1, 0.00, 0, 10, 0.01);
  // gimbal_controller.motor().pitch.smc().ISMCInit(30, 20, 0.1, 10, 1, 10, 0.00, 0, 10, 0.01);

  // 系统辨识参数
  gimbal_controller.motor().yaw.smc().ISMCInit(10, 5, 0.05, 1, 30, 100, 0.0, 0, 10, 0.002);
  gimbal_controller.motor().pitch.smc().ISMCInit(30, 10, 0.05, 1, 50, 100, 0.0, 0, 10, 0.002);
}

void GlobalWarehouse::GimbalPIDInit() {
  // 初始化 PID (dt = 1.0f)
  // // Yaw PID 参数
  // gimbal_controller.motor().yaw.pid().position.SetKp(20.0f).SetKi(0.0f).SetKd(100.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
  // gimbal_controller.motor().yaw.pid().speed.SetKp(0.5f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(4.0f).SetMaxIout(0.0f);
  // // pitch PID 参数
  // gimbal_controller.motor().pitch.pid().position.SetKp(60.0f).SetKi(0.0f).SetKd(700.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
  // gimbal_controller.motor().pitch.pid().speed.SetKp(0.f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(4.0f).SetMaxIout(0.0f);

  // Yaw PID 参数
  gimbal_controller.motor().yaw.pid().position.
    SetKp(20.0f).SetKi(0.0f).SetKd(3.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
  gimbal_controller.motor().yaw.pid().speed.
    SetKp(0.4f).SetKi(0.0f).SetKd(0.2f).SetMaxOut(10.0f).SetMaxIout(0.0f);
  // pitch PID 参数
  gimbal_controller.motor().pitch.pid().position.
    SetKp(18.0f).SetKi(0.0f).SetKd(2.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
  gimbal_controller.motor().pitch.pid().speed.
    SetKp(0.4f).SetKi(0.0f).SetKd(0.15f).SetMaxOut(10.0f).SetMaxIout(0.0f);
}

void GlobalWarehouse::GimbalUpdate() {
  // 期望矫正输出
  // yaw 位置：左移动：数值+  右移动：数值-     速度：左移动：数值+  右移动：数值-
  // pitch 位置：上移动：数值-  下移动：数值+     速度：上移动：数值-  下移动：数值+

  // // 测量 Bmi088
  // // yaw 位置：左移动：数值+  右移动：数值-     速度：左移动：数值+  右移动：数值-
  // // pitch 位置：上移动：数值-  下移动：数值+     速度：上移动：数值-  下移动：数值+
  // globals->imu->Update();
  // cali_ahrs.speed().x() = -globals->imu->gyro_x();
  // cali_ahrs.speed().y() = -globals->imu->gyro_y();
  // cali_ahrs.speed().z() = globals->imu->gyro_z();
  // cali_ahrs.accel().x() = -globals->imu->accel_x();
  // cali_ahrs.accel().y() = -globals->imu->accel_y();
  // cali_ahrs.accel().z() = globals->imu->accel_z();
  // globals->ahrs.Update(rm::modules::ImuData6Dof{
  //     Eigen::Vector3f{-globals->imu->gyro_x(), -globals->imu->gyro_y(), globals->imu->gyro_z() + 0.001f},
  //     Eigen::Vector3f{-globals->imu->accel_x(), -globals->imu->accel_y(), globals->imu->accel_z()}});
  // cali_ahrs.angle().x() = globals->ahrs.euler_angle().x();
  // cali_ahrs.angle().y() = globals->ahrs.euler_angle().y();
  // cali_ahrs.angle().z() = globals->ahrs.euler_angle().z();

  // 测量 Hipnuc（pitch 轴速度解析错误变成 roll 轴速度）
  // yaw 位置：左移动：数值+  右移动：数值-     速度：左移动：数值-  右移动：数值+
  // pitch 位置：上移动：数值-  下移动：数值+     速度：上移动：数值+  下移动：数值-（gyrp_x）
  cali_ahrs.angle().x() = imu->roll();
  cali_ahrs.angle().y() = imu->pitch();
  cali_ahrs.angle().z() = imu->yaw();
  cali_ahrs.speed().x() = imu->gyro_y();
  cali_ahrs.speed().y() = -imu->gyro_x();
  cali_ahrs.speed().z() = -imu->gyro_z();
  cali_ahrs.accel().x() = imu->acc_x();
  cali_ahrs.accel().y() = -imu->acc_y();
  cali_ahrs.accel().z() = -imu->acc_z();

  // globals->ahrs.Update(rm::modules::ImuData6Dof{-globals->imu->gyro_y(), globals->imu->gyro_x(),
  //                                               globals->imu->gyro_z() + 0.00075f, -globals->imu->accel_y(),
  //                                               globals->imu->accel_x(), globals->imu->accel_z()});
  // globals->ahrs.Update(rm::modules::ImuData6Dof{
  //     Eigen::Vector3f{-globals->imu->gyro_x(), -globals->imu->gyro_y(), globals->imu->gyro_z() + 0.001f},
  //     Eigen::Vector3f{-globals->imu->accel_x(), -globals->imu->accel_y(), globals->imu->accel_z()}});
  // globals->ahrs.Update(rm::modules::ImuData6Dof{
  //     Eigen::Vector3f{-globals->imu->gyro_x(), -globals->imu->gyro_y(), globals->imu->gyro_z() + 0.001f},
  //     Eigen::Vector3f{-globals->imu->acc_x(), -globals->imu->acc_y(), globals->imu->acc_z()}});

  gimbal->GimbalTask();
  globals->yaw_motor->SetMitCommand(0, 0, gimbal->yaw_torque_, 0, 0);
  globals->pitch_motor->SetMitCommand(0, 0, gimbal->pitch_torque_, 0, 0);
}

void GlobalWarehouse::RCStateUpdate() {
  const bool dt17_online = globals->device_rc.all_device_ok();
  if (dt17_online) {
    globals->remote_source = RemoteControlSource::kDt17;
  } else {
    globals->remote_source = RemoteControlSource::kNone;
  }

  if (globals->init_time > 0) {
    globals->StateMachine_ = kNoForce;
    globals->init_time--;
    return;
  }
  if (globals->remote_source == RemoteControlSource::kDt17) {
    switch (globals->rc->switch_r()) {
      case rm::device::DR16::SwitchPosition::kUp:
        // 右拨杆打到最上侧挡位
        switch (globals->rc->switch_l()) {
          case rm::device::DR16::SwitchPosition::kDown:
            globals->StateMachine_ = kMatch;
            break;
          case rm::device::DR16::SwitchPosition::kMid:
            globals->StateMachine_ = kTest;
            gimbal->GimbalMove_ = kGbFfVerify;
            break;
          case rm::device::DR16::SwitchPosition::kUp:
            globals->StateMachine_ = kTest;
            gimbal->GimbalMove_ = kGbIdentify;
            break;
          default:
            globals->StateMachine_ = kNoForce;
            break;
        }
        break;

      case rm::device::DR16::SwitchPosition::kMid:
        // 右拨杆打到中间挡位
        switch (globals->rc->switch_l()) {
          case rm::device::DR16::SwitchPosition::kDown:
            globals->StateMachine_ = kTest;
            gimbal->GimbalMove_ = kGbRemote;
            break;
          case rm::device::DR16::SwitchPosition::kMid:
            globals->StateMachine_ = kTest;
            gimbal->GimbalMove_ = kGbAimbotFu;
            break;
          case rm::device::DR16::SwitchPosition::kUp:
            globals->StateMachine_ = kTest;
            gimbal->GimbalMove_ = kGbAimbot;
            break;
          default:
            globals->StateMachine_ = kNoForce;
            break;
        }
        break;

      case rm::device::DR16::SwitchPosition::kDown:
        if (globals->rc->switch_l() == rm::device::DR16::SwitchPosition::kUp) {
          globals->Music();
        }
        globals->StateMachine_ = kNoForce;
        break;
      default:
        globals->StateMachine_ = kNoForce;  // 如果遥控器离线，进入无力模式
        break;
    }
  } else {
    globals->StateMachine_ = kNoForce;
  }
}

void GlobalWarehouse::RemoteInputUpdate() {
  globals->remote_input = {};
  if (globals->remote_source != RemoteControlSource::kDt17) {
    return;
  }

  constexpr f32 kDt17Scale = 660.0f;
  globals->remote_input.left_x = static_cast<f32>(globals->rc->left_x()) / kDt17Scale;
  globals->remote_input.left_y = static_cast<f32>(globals->rc->left_y()) / kDt17Scale;
  globals->remote_input.right_x = static_cast<f32>(globals->rc->right_x()) / kDt17Scale;
  globals->remote_input.right_y = static_cast<f32>(globals->rc->right_y()) / kDt17Scale;
  globals->remote_input.dial = static_cast<f32>(globals->rc->dial()) / kDt17Scale;
  globals->remote_input.mouse_x = globals->rc->mouse_x();
  globals->remote_input.mouse_y = globals->rc->mouse_y();
  globals->remote_input.mouse_z = globals->rc->mouse_z();
  globals->remote_input.mouse_left = globals->rc->mouse_button_left();
  globals->remote_input.mouse_right = globals->rc->mouse_button_right();
  for (u8 bit = 0; bit < 16; ++bit) {
    const auto key = static_cast<rm::device::DR16::Key>(1U << bit);
    if (globals->rc->key(key)) globals->remote_input.keyboard |= static_cast<u16>(1U << bit);
  }
}

void GlobalWarehouse::AimModeUpdate() {
  // 打符模式切换
  if (globals->remote_input.key(static_cast<u16>(rm::device::DR16::Key::kF)) && !globals->xf_state &&
      globals->StateMachine_ == kMatch) {
    globals->df_flag = true;
  } else if (globals->df_flag) {
    globals->df_flag = false;
    globals->df_state ^= true;
  }
  if (globals->remote_input.key(static_cast<u16>(rm::device::DR16::Key::kG)) && !globals->df_state &&
      globals->StateMachine_ == kMatch) {
    globals->xf_flag = true;
  } else if (globals->xf_flag) {
    globals->xf_flag = false;
    globals->xf_state ^= true;
  }
  if (globals->StateMachine_ == kMatch) {
    if (globals->df_state) {
      globals->aim_mode = 0x02;
    } else if (globals->xf_state) {
      globals->aim_mode = 0x03;
    } else {
      globals->aim_mode = 0x01;
    }
  }
}

void GlobalWarehouse::Music() {
  // Music() is called while decoding the DT17 switch combination, before the
  // unified input snapshot for this control cycle is refreshed.
  if (globals->rc->dial() >= 650) {
    globals->music_play_flag = true;
  }
  if (globals->rc->dial() <= -650 && !globals->music_change_flag) {
    globals->music_choice++;
    globals->buzzer_controller.Play<modules::buzzer_melody::Beeps<1>>();
    globals->music_change_flag = true;
  } else if (globals->rc->dial() >= 0) {
    globals->music_change_flag = false;
  }
  if (globals->music_choice == 3) {
    globals->music_choice = 0;
  }
  if (globals->music_play_flag) {
    if (globals->music_choice == 1) {
      globals->buzzer_controller.Play<modules::buzzer_melody::SeeUAgain>();
      globals->music_play_flag = false;
    }
    if (globals->music_choice == 2) {
      globals->buzzer_controller.Play<modules::buzzer_melody::SuperMario>();
      globals->music_play_flag = false;
    }
  }
}

void GlobalWarehouse::SubLoop1000Hz() {}

void GlobalWarehouse::SubLoop500Hz() {
  GimbalUpdate();
  // can 通信，发送给自瞄
  globals->aimbot_communicator->UpdateControl(globals->cali_ahrs.angle().z(), globals->cali_ahrs.angle().y(),
                                              globals->cali_ahrs.angle().x(), globals->aimbot_robot_id,
                                              globals->aim_mode, globals->imu_count, globals->aimbot_bullet_speed);

  globals->RCStateUpdate();
  globals->RemoteInputUpdate();
  globals->AimModeUpdate();

  globals->yaw_wave.Update(0.002f);
  globals->pitch_wave.Update(0.002f);
}

void GlobalWarehouse::SubLoop250Hz() {}

void GlobalWarehouse::SubLoop100Hz() {
  globals->device_rc.Update();
  globals->device_nuc.Update();
  globals->device_gimbal.Update();
  if (globals->rc->switch_l() != rm::device::DR16::SwitchPosition::kUnknown &&
      globals->rc->switch_r() != rm::device::DR16::SwitchPosition::kUnknown) {
    if (globals->rc->switch_l() != globals->last_switch_l || globals->rc->switch_r() != globals->last_switch_r) {
      globals->buzzer_controller.Play<modules::buzzer_melody::Beeps<1>>();
      globals->last_switch_l = globals->rc->switch_l();
      globals->last_switch_r = globals->rc->switch_r();
    }
  }
  freemaster();
}

void GlobalWarehouse::SubLoop50Hz() {
  if (globals->ident_uart != nullptr && globals->StateMachine_ == kTest && gimbal->GimbalMove_ == kGbIdentify) {
    gimbal->identifier().IdentifyDataSend(globals->ident_uart);
  }
  const auto &[led_r, led_g, led_b] = globals->led_controller.Update();
  (*globals->led)(0xff000000 | led_r << 16 | led_g << 8 | led_b);
  buzzer->SetFrequency(globals->buzzer_controller.Update().frequency);
}

void GlobalWarehouse::SubLoop10Hz() { globals->time = 0; }
