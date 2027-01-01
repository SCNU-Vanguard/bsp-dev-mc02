#pragma once

#include <cmath>
#include <cstdint>

#include "chassis_debug.hpp"
#include "HelmProtocol.hpp"
#include "thread.hpp"
#include "topic.hpp"
#include "transform.hpp"

extern "C"
{
struct DbgGimbalController
{
  volatile float pit_z1_rad_s = 0.0f;
  volatile float pit_z2_rad_s2 = 0.0f;
  volatile float yaw_z1_rad_s = 0.0f;
  volatile float yaw_z2_rad_s2 = 0.0f;
  volatile float pit_a_prev_rad_s2 = 0.0f;
  volatile float yaw_a_prev_rad_s2 = 0.0f;
  volatile float pit_extra_torque_nm = 0.0f;
  volatile float yaw_extra_torque_nm = 0.0f;
  volatile float yaw_effective_inertia_kg_m2 = 1.0f;
  volatile float pit_base_rad_s = 0.0f;
  volatile float yaw_base_rad_s = 0.0f;
  volatile float pit_joint_angle_rad = 0.0f;
  volatile uint32_t pit_joint_valid = 0U;
};
inline DbgGimbalController dbg_gimbal_controller{};

struct DbgImu
{
  volatile float gyro_x_rad_s = 0.0f;
  volatile float gyro_y_rad_s = 0.0f;
  volatile float gyro_z_rad_s = 0.0f;
  volatile float accel_x_g = 0.0f;
  volatile float accel_y_g = 0.0f;
  volatile float accel_z_g = 0.0f;
  volatile float roll_rad = 0.0f;
  volatile float pitch_rad = 0.0f;
  volatile float yaw_rad = 0.0f;
};
inline DbgImu dbg_imu{};

struct DbgGimbalYaw
{
  volatile float target_rad = 0.0f;
  volatile float motor_pos_rad = 0.0f;
  volatile uint32_t motor_valid = 0U;
};
inline DbgGimbalYaw dbg_gimbal_yaw{};

struct DbgSyncTelemetry
{
  volatile float ins_yaw_rad = 0.0f;
  volatile float yaw_error_rad = 0.0f;
  volatile float yaw_dot_rad_s = 0.0f;
  volatile float yaw_ddot_rad_s2 = 0.0f;
  volatile float yaw_gyro_rad_s = 0.0f;
  volatile uint32_t valid = 0U;
  volatile uint32_t age_ms = 0xFFFFFFFFU;
  volatile uint32_t flags = 0U;
  volatile uint32_t flags2 = 0U;
  volatile uint32_t chassis_mode = 0U;
  volatile uint32_t neck_cmd = 0U;
  volatile uint32_t shoot_cmd = 0U;
  volatile uint32_t auto_aim = 0U;
  volatile uint32_t imu_valid = 0U;
  volatile uint32_t follow_allow = 0U;
  volatile uint32_t yaw_lock_rel = 0U;
};
inline DbgSyncTelemetry dbg_sync{};

struct DbgBaseTelemetry
{
  volatile uint32_t age_ms = 0xFFFFFFFFU;
  volatile uint32_t flags = 0U;
  volatile uint32_t yaw_online = 0U;
  volatile uint32_t feeder_online = 0U;
};
inline DbgBaseTelemetry dbg_base{};

struct DbgGimbalMotorOnline
{
  volatile uint32_t pit = 0U;
  volatile uint32_t neck = 0U;
  volatile uint32_t fric_0 = 0U;
  volatile uint32_t fric_1 = 0U;
  volatile uint32_t fric_2 = 0U;
};
inline DbgGimbalMotorOnline dbg_gimbal_motor_is_online{};

struct DbgPitchControl
{
  volatile float error_rad = 0.0f;
  volatile float fb_torque_nm = 0.0f;
  volatile float eso_torque_nm = 0.0f;
  volatile float out_torque_nm = 0.0f;
};
inline DbgPitchControl dbg_pitch{};
}

namespace GimbalDebug
{
inline void CapturePitchControl(float error_rad, float fb_torque_nm, float eso_torque_nm,
                                float out_torque_nm)
{
  dbg_pitch.error_rad = error_rad;
  dbg_pitch.fb_torque_nm = fb_torque_nm;
  dbg_pitch.eso_torque_nm = eso_torque_nm;
  dbg_pitch.out_torque_nm = out_torque_nm;
}

inline void CaptureMotorOnline(bool pit_online, bool neck_online)
{
  dbg_gimbal_motor_is_online.pit = pit_online ? 1U : 0U;
  dbg_gimbal_motor_is_online.neck = neck_online ? 1U : 0U;
}

inline void CaptureFricOnline(const bool (&fric_online)[3])
{
  dbg_gimbal_motor_is_online.fric_0 = fric_online[0] ? 1U : 0U;
  dbg_gimbal_motor_is_online.fric_1 = fric_online[1] ? 1U : 0U;
  dbg_gimbal_motor_is_online.fric_2 = fric_online[2] ? 1U : 0U;
}

inline void Sample(void*)
{
  using Vector3 = Eigen::Matrix<float, 3, 1>;
  LibXR::Topic::ASyncSubscriber<Vector3> gyro("gimbal_gyro");
  LibXR::Topic::ASyncSubscriber<Vector3> accel("gimbal_accl");
  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler("gimbal_euler");
  LibXR::Topic::ASyncSubscriber<HelmInfantry::HelmBaseStatus> base("helm_base_status");
  LibXR::Topic::ASyncSubscriber<HelmInfantry::HelmCtrlSync> sync("helm_ctrl_sync");
  sync.StartWaiting();
  gyro.StartWaiting();
  accel.StartWaiting();
  euler.StartWaiting();
  base.StartWaiting();

  uint8_t last_boot_id = 0U;
  uint16_t last_status_seq = 0U;
  uint32_t last_base_ms = 0U;
  uint32_t last_sync_ms = 0U;
  bool yaw_online = false;
  bool sync_online = false;
  auto wake = LibXR::Timebase::GetMilliseconds();
  for (;;)
  {
    const uint32_t now_ms = LibXR::Thread::GetTime();
    if (gyro.Available())
    {
      const auto& value = gyro.GetData();
      dbg_imu.gyro_x_rad_s = value.x();
      dbg_imu.gyro_y_rad_s = value.y();
      dbg_imu.gyro_z_rad_s = value.z();
      gyro.StartWaiting();
    }
    if (accel.Available())
    {
      const auto& value = accel.GetData();
      dbg_imu.accel_x_g = value.x();
      dbg_imu.accel_y_g = value.y();
      dbg_imu.accel_z_g = value.z();
      accel.StartWaiting();
    }
    if (euler.Available())
    {
      const auto& value = euler.GetData();
      dbg_imu.roll_rad = value.Roll();
      dbg_imu.pitch_rad = value.Pitch();
      dbg_imu.yaw_rad = value.Yaw();
      euler.StartWaiting();
    }
    if (sync.Available())
    {
      const auto& value = sync.GetData();
      dbg_gimbal_yaw.target_rad = value.target_yaw_rad;
      dbg_sync.ins_yaw_rad = value.ins_yaw_rad;
      dbg_sync.yaw_error_rad = HelmInfantry::WrapPi(value.target_yaw_rad - value.ins_yaw_rad);
      dbg_sync.yaw_dot_rad_s = static_cast<float>(value.target_yaw_dot_mrad_s) * 0.001f;
      dbg_sync.yaw_ddot_rad_s2 =
          static_cast<float>(value.target_yaw_ddot_crad_s2) * 0.01f;
      dbg_sync.yaw_gyro_rad_s = value.ins_yaw_gyro_rads;
      dbg_sync.flags = value.flags;
      dbg_sync.flags2 = value.flags2;
      dbg_sync.chassis_mode = value.chassis_mode;
      dbg_sync.neck_cmd = value.neck_cmd;
      dbg_sync.shoot_cmd = value.shoot_cmd;
      dbg_sync.auto_aim =
          (value.flags & HelmInfantry::HelmCtrlSync::FLAG_AUTO_AIM) != 0U ? 1U : 0U;
      dbg_sync.imu_valid =
          (value.flags & HelmInfantry::HelmCtrlSync::FLAG_IMU_VALID) != 0U ? 1U : 0U;
      dbg_sync.follow_allow =
          (value.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U ? 1U : 0U;
      dbg_sync.yaw_lock_rel =
          (value.flags2 & HelmInfantry::HelmCtrlSync::FLAG2_YAW_LOCK_REL) != 0U ? 1U : 0U;
      last_sync_ms = now_ms;
      sync_online = true;
      sync.StartWaiting();
    }
    if (base.Available())
    {
      const auto value = base.GetData();
      base.StartWaiting();
      if (value.proto_ver == HelmInfantry::PROTO_VERSION && value.base_boot_id != 0U &&
          (value.base_boot_id != last_boot_id || value.status_seq != last_status_seq))
      {
        last_boot_id = value.base_boot_id;
        last_status_seq = value.status_seq;
        last_base_ms = now_ms;
        dbg_base.flags = value.flags;
        dbg_base.yaw_online =
            (value.flags & HelmInfantry::HelmBaseStatus::FLAG_YAW_ONLINE) != 0U ? 1U : 0U;
        dbg_base.feeder_online =
            (value.flags & HelmInfantry::HelmBaseStatus::FLAG_FEEDER_ONLINE) != 0U ? 1U : 0U;
        yaw_online = (value.flags & HelmInfantry::HelmBaseStatus::FLAG_YAW_ONLINE) != 0U &&
                     std::isfinite(value.yaw_motor_pos_rad);
        if (yaw_online)
        {
          dbg_gimbal_yaw.motor_pos_rad = value.yaw_motor_pos_rad;
        }
      }
    }
    // Match the upper-board base status timeout in helm_gimbal.yaml.
    dbg_gimbal_yaw.motor_valid = yaw_online && (now_ms - last_base_ms <= 50U) ? 1U : 0U;
    dbg_base.age_ms = last_base_ms != 0U ? (now_ms - last_base_ms) : 0xFFFFFFFFU;
    dbg_sync.valid = sync_online && (now_ms - last_sync_ms <= 20U) ? 1U : 0U;
    dbg_sync.age_ms = sync_online ? (now_ms - last_sync_ms) : 0xFFFFFFFFU;
    LibXR::Thread::SleepUntil(wake, 5U);
  }
}

inline void Start()
{
  static LibXR::Thread thread;
  thread.Create(static_cast<void*>(nullptr), &Sample, "gimbal_debug", 1024,
                LibXR::Thread::Priority::LOW);
}
}  // namespace GimbalDebug
