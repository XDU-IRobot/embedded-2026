#include <librm.hpp>

#include "can.h"
#include "usart.h"
#include "spi.h"

#include "timer_task.hpp"

#include "main.hpp"
#include "Gimbal.hpp"
#include "freemaster.hpp"

using namespace rm;

float AdelayTime = 0.0f;  // 开火延迟 (ms) 平均值

void MainLoop() {
  globals->time++;
  globals->SubLoop500Hz();
  if (globals->time % 2 == 0) globals->SubLoop250Hz();
  if (globals->time % 5 == 0) globals->SubLoop100Hz();
  if (globals->time % 10 == 0) globals->SubLoop50Hz();
  if (globals->time % 50 == 0) globals->SubLoop10Hz();
}

extern "C" [[noreturn]] void AppMain(void) {
  rm::Sleep(std::chrono::milliseconds(100));
  globals = new GlobalWarehouse;
  gimbal = new Gimbal;
  globals->Init();

  // // 创建主循环定时任务，定频1khz
  // TimerTask mainloop_1000hz{
  //     &htim13,                                   //
  //     etl::delegate<void()>::create<MainLoop>()  //
  // };
  // mainloop_1000hz.SetPrescalerAndPeriod(168 - 1, 1000 - 1);  // 84MHz / 168 / 1000 = 500Hz
  // mainloop_1000hz.Start();

  // 创建主循环定时任务，定频500hz
  TimerTask mainloop_500hz{
      &htim13,                                   //
      etl::delegate<void()>::create<MainLoop>()  //
  };
  mainloop_500hz.SetPrescalerAndPeriod(168 - 1, 1000 - 1);  // 84MHz / 168 / 1000 = 500Hz
  mainloop_500hz.Start();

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
  chassis_communicator = new rm::device::ChassisCommunicator{*can1};
  super_cap = new rm::device::GkSupercap{*can1};
  dbus = new rm::hal::Serial<18>{huart3, false, true};
  referee_uart = new rm::hal::Serial<128>{huart6, false, true};
  ident_uart = new rm::hal::Serial<128>{huart1, false, true};
  image_data = new rm::device::VT03;
  ref = new rm::device::Referee<rm::device::RefereeRevision::kNewV120>;
  rx_referee = new rm::device::RxReferee{*referee_uart, *image_data, *ref};
  image_data->SetHeartbeatTimeout(std::chrono::milliseconds(100));

  imu = new rm::device::BMI088{hspi1, CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, CS1_GYRO_GPIO_Port, CS1_GYRO_Pin};
  rc = new rm::device::DR16{*dbus};
  rc->SetHeartbeatTimeout(std::chrono::milliseconds(100));
  yaw_motor = new rm::device::GM6020{*can1, 4};
  pitch_motor = new rm::device::DmMotor<rm::device::DmMotorControlMode::kMit>  //
      {*can2, {0x03, 0x02, 12.5f, 30.0f, 10.0f, {0.0f, 500.0f}, {0.0f, 5.0f}}};
  friction_left = new rm::device::M3508{*can2, 1};
  friction_right = new rm::device::M3508{*can2, 2};
  dial_motor = new rm::device::M3508{*can1, 5};

  device_rc << rc;                                                // 遥控器
  device_gimbal << yaw_motor << pitch_motor;                      // 云台电机
  device_shoot << friction_left << friction_right << dial_motor;  // 发射机构电机
  device_nuc << aimbot_communicator;                              // NUC
  device_referee << image_data;                                   // 裁判系统

  // 波形生成器
  constexpr f32 kDegToRad = static_cast<f32>(M_PI) / 180.0f;
  yaw_wave = WaveFactory::Trapezoid(5.f, 5 * kDegToRad, 0.2f, 0.2f, 0.1);
  pitch_wave = WaveFactory::Trapezoid(6.f, 5 * kDegToRad, 0.2f, 0.2f, 0.2);

  can1->SetFilter(0, 0);
  can1->Begin();
  can2->SetFilter(0, 0);
  can2->Begin();
  rc->Begin();
  rx_referee->Begin();
  ident_uart->Start();
  buzzer->Init();
  led->Init();

  led_controller.SetPattern<modules::led_pattern::GreenBreath>();
  buzzer_controller.Play<modules::buzzer_melody::Startup>();
  const u8 uart_test[] = "[Uart1]Welcome To RM\r\n";
  ident_uart->Write(uart_test, sizeof(uart_test) - 1, 100);

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);

  globals->GimbalSMCInit();
  globals->GimbalPIDInit();
  globals->ShootPIDInit();
  gimbal->GimbalInit();

  freemaster_init();
}

void GlobalWarehouse::GimbalSMCInit() {
  // 初始化 SMC
  // gimbal_controller.motor().yaw.smc().SMCInit(30, 400, 0, 0.001, 21, 27, 30000, 90, 0.5, 1.0);
  // gimbal_controller.motor().pitch.smc(yaw_wave).SMCInit(33, 380, 0, 0.0, 21, 27, 10, 0.005, 10, 1.0);
  // gimbal_controller.motor().yaw.smc().TSMCInit(25, 120, 0.05, 21, 27, 80, 1,  0.00, 0, 30000, 1);
  // gimbal_controller.motor().pitch.smc().TSMCInit(50, 60, 0.02, 27, 27, 10, 1, 0.00,0, 10, 1);

  // 随动 IMU ISMC
  gimbal_controller.motor().yaw.smc().ISMCInit(35, 120, 0.08, 10, 1, 1, 0.00, 0, 10, 0.01);
  gimbal_controller.motor().pitch.smc().ISMCInit(30, 20, 0.1, 10, 1, 10, 0.00, 0, 10, 0.01);

  // // 辨识 Enc ISMC
  // gimbal_controller.motor().yaw.smc().ISMCInit(30, 50, 0.08, 10, 1, 1, 0.00, 0, 10, 0.01);
  // gimbal_controller.motor().pitch.smc().ISMCInit(25, 8, 0.1, 10, 1, 10, 0.00, 0, 10, 0.01);
}

void GlobalWarehouse::GimbalPIDInit() {
  // // 初始化 PID (dt = 1.0f)
  // // Yaw PID 参数
  // gimbal_controller.motor().yaw.pid().position
  //   .SetKp(380.0f).SetKi(0.0f).SetKd(9000.0f).SetMaxOut(12000.0f).SetMaxIout(0.0f);
  // gimbal_controller.motor().yaw.pid().speed
  //   .SetKp(580.0f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(15000.0f).SetMaxIout(0.0f);
  //
  // // pitch PID 参数
  // gimbal_controller.motor().pitch.pid().position
  //   .SetKp(60.0f).SetKi(0.0f).SetKd(700.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
  // gimbal_controller.motor().pitch.pid().speed
  //   .SetKp(0.5f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(10.0f).SetMaxIout(0.0f);

  // // 系统辨识 PID 参数
  // globals->gimbal_controller.motor().yaw.pid().position.
  //   SetKp(75000).SetKi(0).SetKd(20).SetMaxOut(30000).SetMaxIout(0);
  // globals->gimbal_controller.motor().pitch.pid().position.
  //   SetKp(45).SetKi(0).SetKd(0.13).SetMaxOut(10).SetMaxIout(0);
}

void GlobalWarehouse::ShootPIDInit() {
  shoot_controller.pid().fric_1_speed.SetKp(8.0f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(16384.0f).SetMaxIout(0.0f);
  shoot_controller.pid().fric_2_speed.SetKp(8.0f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(16384.0f).SetMaxIout(0.0f);
  shoot_controller.pid().loader_position.SetKp(500.0f).SetKi(0.0f).SetKd(10.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
  shoot_controller.pid().loader_speed.SetKp(8.0f).SetKi(0.0f).SetKd(0.0f).SetMaxOut(10000.0f).SetMaxIout(0.0f);
}

void GlobalWarehouse::RCStateUpdate() {
  const bool dt17_online = globals->device_rc.all_device_ok();
  const bool vt03_online = globals->device_referee.all_device_ok();

  if (!globals->chassis_communicator->gimbal_power_state()) {
    globals->remote_source = RemoteControlSource::kNone;
    globals->StateMachine_ = kUnable;
  } else {
    if (dt17_online) {
      globals->remote_source = RemoteControlSource::kDt17;
    } else if (vt03_online) {
      globals->remote_source = RemoteControlSource::kVt03;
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
    } else if (globals->remote_source == RemoteControlSource::kVt03) {
      globals->StateMachine_ =
          globals->image_data->data().switch_position == rm::device::VT03::SwitchPosition::S ? kMatch : kNoForce;
    } else {
      globals->StateMachine_ = kNoForce;
    }
  }
}

void GlobalWarehouse::RemoteInputUpdate() {
  globals->remote_input = {};
  const bool vt03_online = globals->device_referee.all_device_ok();

  if (globals->remote_source == RemoteControlSource::kDt17) {
    constexpr f32 kDt17Scale = 660.0f;
    globals->remote_input.left_x = static_cast<f32>(globals->rc->left_x()) / kDt17Scale;
    globals->remote_input.left_y = static_cast<f32>(globals->rc->left_y()) / kDt17Scale;
    globals->remote_input.right_x = static_cast<f32>(globals->rc->right_x()) / kDt17Scale;
    globals->remote_input.right_y = static_cast<f32>(globals->rc->right_y()) / kDt17Scale;
    globals->remote_input.dial = static_cast<f32>(globals->rc->dial()) / kDt17Scale;
  } else if (globals->remote_source == RemoteControlSource::kVt03) {
    const auto &data = globals->image_data->data();
    globals->remote_input.left_x = data.left_x;
    globals->remote_input.left_y = data.left_y;
    globals->remote_input.right_x = data.right_x;
    globals->remote_input.right_y = data.right_y;
    globals->remote_input.dial = data.dial;
    globals->remote_input.trigger = data.trigger;
  } else {
    return;
  }

  // Vehicle state authority is selected separately in RCStateUpdate(). When
  // VT03 is online, its keyboard and mouse remain active even while DT17 owns
  // the vehicle state; the DT17-mode overlay excludes VT03 switch/trigger data.
  if (vt03_online) {
    const auto &data = globals->image_data->data();
    globals->remote_input.mouse_x = data.mouse_x;
    globals->remote_input.mouse_y = data.mouse_y;
    globals->remote_input.mouse_z = data.mouse_z;
    globals->remote_input.keyboard = data.keyboard_key;
    globals->remote_input.mouse_left = data.mouse_button_left;
    globals->remote_input.mouse_right = data.mouse_button_right;
  } else if (globals->remote_source == RemoteControlSource::kDt17) {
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
}

void GlobalWarehouse::ChassisStateUpdate() {
  // 前后左右
  globals->chassis_move_x = rm::modules::Clamp(
      globals->remote_input.right_x * 100.0f + static_cast<f32>(globals->remote_input.key(rm::device::VT03::kD) -
                                                                globals->remote_input.key(rm::device::VT03::kA)) *
                                                   100.0f,
      -100.0f, 100.0f);
  globals->chassis_move_y = rm::modules::Clamp(
      globals->remote_input.right_y * 100.0f + static_cast<f32>(globals->remote_input.key(rm::device::VT03::kW) -
                                                                globals->remote_input.key(rm::device::VT03::kS)) *
                                                   100.0f,
      -100.0f, 100.0f);
  // 有无力
  if ((globals->StateMachine_ == kTest && gimbal->GimbalMove_ == kGbRemote) || globals->StateMachine_ == kMatch) {
    globals->chassis_state |= static_cast<u8>(1 << 0);
  } else {
    globals->chassis_state &= ~static_cast<u8>(1 << 0);
  }
  // 小陀螺
  if ((globals->StateMachine_ == kTest && globals->remote_input.dial >= 0.98f) ||
      globals->remote_input.key(rm::device::VT03::kShift)) {
    globals->chassis_state |= static_cast<u8>(1 << 1);
    globals->chassis_state &= ~static_cast<u8>(1 << 2);
  } else if (globals->StateMachine_ == kTest && globals->remote_input.dial <= -0.98f) {
    globals->chassis_state |= static_cast<u8>(1 << 2);
    globals->chassis_state &= ~static_cast<u8>(1 << 1);
  } else {
    globals->chassis_state &= ~static_cast<u8>(1 << 1);
    globals->chassis_state &= ~static_cast<u8>(1 << 2);
  }
  // 高速模式
  if (globals->super_cap->GetCapEnergy() <= 80 || globals->super_cap->GetErrorCode()) {
    globals->chassis_state &= ~static_cast<u8>(1 << 3);
  } else if (globals->StateMachine_ == kMatch) {
    if (globals->remote_input.key(rm::device::VT03::kC)) {
      globals->speed_change_flag = true;
    } else if (globals->speed_change_flag == 1) {
      globals->speed_change_flag = false;
      globals->chassis_state ^= static_cast<u8>(1 << 3);
    }
  } else if (globals->StateMachine_ == kTest && gimbal->GimbalMove_ == kGbAimbotFu) {
    globals->chassis_state |= static_cast<u8>(1 << 3);
  } else {
    globals->chassis_state &= ~static_cast<u8>(1 << 3);
  }
  // 打符模式切换
  if (globals->remote_input.key(rm::device::VT03::kF) && !globals->xf_state && globals->StateMachine_ == kMatch) {
    globals->df_flag = true;
  } else if (globals->df_flag) {
    globals->df_flag = false;
    globals->df_state ^= true;
  }
  if (globals->remote_input.key(rm::device::VT03::kG) && !globals->df_state && globals->StateMachine_ == kMatch) {
    globals->xf_flag = true;
  } else if (globals->xf_flag) {
    globals->xf_flag = false;
    globals->xf_state ^= true;
  }
  if (globals->StateMachine_ == kMatch) {
    if (globals->df_state) {
      globals->chassis_state |= static_cast<u8>(1 << 4);
      globals->chassis_state &= ~static_cast<u8>(1 << 5);
      globals->aim_mode = 0x02;
    } else if (globals->xf_state) {
      globals->chassis_state |= static_cast<u8>(1 << 5);
      globals->chassis_state &= ~static_cast<u8>(1 << 4);
      globals->aim_mode = 0x03;
    } else {
      globals->chassis_state &= ~static_cast<u8>(1 << 4);
      globals->chassis_state &= ~static_cast<u8>(1 << 5);
      globals->aim_mode = 0x01;
    }
  }
  // UI信息
  globals->ui_refresh_flag = globals->remote_input.key(rm::device::VT03::kR);
  globals->get_target_flag = globals->aimbot_communicator->aimbot_state() >> 0 & 0x01;
  globals->suggest_fire_flag = globals->aimbot_communicator->aimbot_state() >> 1 & 0x01;
  // 弹速调整
  if (globals->remote_input.key(rm::device::VT03::kCtrl)) {
    if (globals->remote_input.key(rm::device::VT03::kV)) {
      globals->aim_speed_change_flag = -1;
    } else if (globals->aim_speed_change_flag == -1) {
      globals->aim_speed_change--;
      if (globals->aim_speed_change < -10) globals->aim_speed_change = -10;
      globals->aim_speed_change_flag = 0;
    }
    if (globals->remote_input.key(rm::device::VT03::kB)) {
      globals->aim_speed_change_flag = 1;
    } else if (globals->aim_speed_change_flag == 1) {
      globals->aim_speed_change++;
      if (globals->aim_speed_change > 10) globals->aim_speed_change = 10;
      globals->aim_speed_change_flag = 0;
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

void GlobalWarehouse::SubLoop500Hz() {
  // 期望矫正输出
  // yaw 位置：左移动：数值+  右移动：数值-     速度：左移动：数值+  右移动：数值-
  // pitch 位置：上移动：数值-  下移动：数值+     速度：上移动：数值-  下移动：数值+

  // 测量 Bmi088（pitch 轴 roll 轴对调）
  // 速度：左移动：数值+  右移动：数值-
  // 速度：上移动：数值-  下移动：数值+
  globals->imu->Update();
  cali_ahrs.speed().x() = -globals->imu->gyro_y();
  cali_ahrs.speed().y() = globals->imu->gyro_x();
  cali_ahrs.speed().z() = globals->imu->gyro_z();
  cali_ahrs.accel().x() = -globals->imu->accel_y();
  cali_ahrs.accel().y() = globals->imu->accel_x();
  cali_ahrs.accel().z() = globals->imu->accel_z();

  globals->ahrs.Update(rm::modules::ImuData6Dof{
      Eigen::Vector3f{cali_ahrs.speed().x(), cali_ahrs.speed().y(), cali_ahrs.speed().z() + 0.00075f},
      Eigen::Vector3f{cali_ahrs.accel().x(), cali_ahrs.accel().y(), cali_ahrs.accel().z()}});
  cali_ahrs.angle().x() = globals->ahrs.euler_angle().x();
  cali_ahrs.angle().y() = globals->ahrs.euler_angle().y();
  cali_ahrs.angle().z() = globals->ahrs.euler_angle().z();

  // globals->imu->Update();
  // globals->ahrs.Update(rm::modules::ImuData6Dof{-globals->imu->gyro_y(), globals->imu->gyro_x(),
  //                                               globals->imu->gyro_z() + 0.00075f, -globals->imu->accel_y(),
  //                                               globals->imu->accel_x(), globals->imu->accel_z()});
  // can 通信
  f32 ammo_speed;
  if (globals->chassis_communicator->ammo_speed() > 20.0f) {
    ammo_speed = globals->chassis_communicator->ammo_speed();
  } else {
    ammo_speed = 23.5f;
  }
  memcpy(&robot_hp, globals->ref->data().robot_custom_data_3.data, 10);
  globals->aimbot_communicator->UpdateControl(cali_ahrs.angle().z(), cali_ahrs.angle().y(), cali_ahrs.angle().x(),
                                              globals->chassis_communicator->robot_id() ? 103 : 3, globals->aim_mode,
                                              globals->imu_count, ammo_speed);
  globals->RCStateUpdate();
  globals->RemoteInputUpdate();
  globals->ChassisStateUpdate();
  globals->chassis_communicator->SendChassisCommand(
      globals->chassis_move_x, globals->chassis_move_y, globals->chassis_state, globals->ui_refresh_flag,
      globals->get_target_flag, globals->suggest_fire_flag, globals->aim_speed_change, globals->robot_hp[0],
      globals->robot_hp[1], globals->robot_hp[2], globals->robot_hp[3], globals->robot_hp[4]);
  gimbal->GimbalTask();

  globals->pitch_motor->SetMitCommand(0, 0, gimbal->pitch_torque_, 0, 0);
  rm::device::DjiMotorBase::SendCommand(*can1);
  rm::device::DjiMotorBase::SendCommand(*can2);

  globals->yaw_wave.Update(0.002f);
  globals->pitch_wave.Update(0.002f);
}

void GlobalWarehouse::SubLoop250Hz() {}

void GlobalWarehouse::SubLoop100Hz() {
  globals->device_rc.Update();
  globals->device_nuc.Update();
  globals->device_gimbal.Update();
  globals->device_shoot.Update();
  globals->device_referee.Update();

  // 更新开火延迟平均值
  AdelayTime = gimbal->GetFireDelayAvg();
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
  // [Identifier] 辨识数据发送
  if (globals->ident_uart != nullptr && globals->StateMachine_ == kTest && gimbal->GimbalMove_ == kGbIdentify) {
    gimbal->identifier().IdentifyDataSend(globals->ident_uart);
  }
  const auto &[led_r, led_g, led_b] = globals->led_controller.Update();
  (*globals->led)(0xff000000 | led_r << 16 | led_g << 8 | led_b);
  buzzer->SetFrequency(globals->buzzer_controller.Update().frequency);
}

void GlobalWarehouse::SubLoop10Hz() {
  if (globals->init_time == 0) {
    globals->image_update_flag = globals->device_referee.all_device_ok();
  }
  globals->time = 0;
}
