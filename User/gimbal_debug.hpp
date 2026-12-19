#pragma once

#include <cmath>

#include "HelmProtocol.hpp"
#include "thread.hpp"
#include "topic.hpp"
#include "transform.hpp"

extern "C"
{
inline volatile float dbg_gyro_x_rad_s = 0.0f;
inline volatile float dbg_gyro_y_rad_s = 0.0f;
inline volatile float dbg_gyro_z_rad_s = 0.0f;
inline volatile float dbg_accel_x_g = 0.0f;
inline volatile float dbg_accel_y_g = 0.0f;
inline volatile float dbg_accel_z_g = 0.0f;
inline volatile float dbg_imu_roll_rad = 0.0f;
inline volatile float dbg_imu_pitch_rad = 0.0f;
inline volatile float dbg_imu_yaw_rad = 0.0f;
inline volatile float dbg_target_yaw_rad = 0.0f;
inline volatile float dbg_yaw_motor_pos_rad = 0.0f;
inline volatile uint32_t dbg_yaw_motor_valid = 0U;
inline volatile float dbg_sync_ins_yaw_rad = 0.0f;
inline volatile float dbg_sync_yaw_error_rad = 0.0f;
inline volatile float dbg_sync_yaw_dot_rad_s = 0.0f;
inline volatile float dbg_sync_yaw_ddot_rad_s2 = 0.0f;
inline volatile float dbg_sync_yaw_gyro_rad_s = 0.0f;
inline volatile uint32_t dbg_sync_valid = 0U;
inline volatile uint32_t dbg_sync_age_ms = 0xFFFFFFFFU;
inline volatile uint32_t dbg_sync_flags = 0U;
inline volatile uint32_t dbg_sync_flags2 = 0U;
inline volatile uint32_t dbg_sync_chassis_mode = 0U;
inline volatile uint32_t dbg_sync_neck_cmd = 0U;
inline volatile uint32_t dbg_sync_shoot_cmd = 0U;
inline volatile uint32_t dbg_sync_auto_aim = 0U;
inline volatile uint32_t dbg_sync_imu_valid = 0U;
inline volatile uint32_t dbg_sync_follow_allow = 0U;
inline volatile uint32_t dbg_sync_yaw_lock_rel = 0U;
inline volatile uint32_t dbg_base_age_ms = 0xFFFFFFFFU;
inline volatile uint32_t dbg_base_flags = 0U;
inline volatile uint32_t dbg_base_yaw_online = 0U;
inline volatile uint32_t dbg_base_feeder_online = 0U;
inline volatile uint32_t dbg_motor_pit_online = 0U;
inline volatile uint32_t dbg_motor_neck_online = 0U;
inline volatile uint32_t dbg_fric_0_online = 0U;
inline volatile uint32_t dbg_fric_1_online = 0U;
inline volatile uint32_t dbg_fric_2_online = 0U;
inline volatile float dbg_pitch_error_rad = 0.0f;
inline volatile float dbg_pitch_fb_torque_nm = 0.0f;
inline volatile float dbg_pitch_eso_torque_nm = 0.0f;
inline volatile float dbg_pitch_out_torque_nm = 0.0f;
}

namespace GimbalDebug
{
inline void CapturePitchControl(float error_rad, float fb_torque_nm, float eso_torque_nm,
                                float out_torque_nm)
{
  dbg_pitch_error_rad = error_rad;
  dbg_pitch_fb_torque_nm = fb_torque_nm;
  dbg_pitch_eso_torque_nm = eso_torque_nm;
  dbg_pitch_out_torque_nm = out_torque_nm;
}

inline void CaptureMotorOnline(bool pit_online, bool neck_online)
{
  dbg_motor_pit_online = pit_online ? 1U : 0U;
  dbg_motor_neck_online = neck_online ? 1U : 0U;
}

inline void CaptureFricOnline(const bool (&fric_online)[3])
{
  dbg_fric_0_online = fric_online[0] ? 1U : 0U;
  dbg_fric_1_online = fric_online[1] ? 1U : 0U;
  dbg_fric_2_online = fric_online[2] ? 1U : 0U;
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
      dbg_gyro_x_rad_s = value.x();
      dbg_gyro_y_rad_s = value.y();
      dbg_gyro_z_rad_s = value.z();
      gyro.StartWaiting();
    }
    if (accel.Available())
    {
      const auto& value = accel.GetData();
      dbg_accel_x_g = value.x();
      dbg_accel_y_g = value.y();
      dbg_accel_z_g = value.z();
      accel.StartWaiting();
    }
    if (euler.Available())
    {
      const auto& value = euler.GetData();
      dbg_imu_roll_rad = value.Roll();
      dbg_imu_pitch_rad = value.Pitch();
      dbg_imu_yaw_rad = value.Yaw();
      euler.StartWaiting();
    }
    if (sync.Available())
    {
      const auto& value = sync.GetData();
      dbg_target_yaw_rad = value.target_yaw_rad;
      dbg_sync_ins_yaw_rad = value.ins_yaw_rad;
      dbg_sync_yaw_error_rad =
          HelmInfantry::WrapPi(value.target_yaw_rad - value.ins_yaw_rad);
      dbg_sync_yaw_dot_rad_s = static_cast<float>(value.target_yaw_dot_mrad_s) * 0.001f;
      dbg_sync_yaw_ddot_rad_s2 =
          static_cast<float>(value.target_yaw_ddot_crad_s2) * 0.01f;
      dbg_sync_yaw_gyro_rad_s = value.ins_yaw_gyro_rads;
      dbg_sync_flags = value.flags;
      dbg_sync_flags2 = value.flags2;
      dbg_sync_chassis_mode = value.chassis_mode;
      dbg_sync_neck_cmd = value.neck_cmd;
      dbg_sync_shoot_cmd = value.shoot_cmd;
      dbg_sync_auto_aim =
          (value.flags & HelmInfantry::HelmCtrlSync::FLAG_AUTO_AIM) != 0U ? 1U : 0U;
      dbg_sync_imu_valid =
          (value.flags & HelmInfantry::HelmCtrlSync::FLAG_IMU_VALID) != 0U ? 1U : 0U;
      dbg_sync_follow_allow =
          (value.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U ? 1U : 0U;
      dbg_sync_yaw_lock_rel =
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
        dbg_base_flags = value.flags;
        dbg_base_yaw_online =
            (value.flags & HelmInfantry::HelmBaseStatus::FLAG_YAW_ONLINE) != 0U ? 1U : 0U;
        dbg_base_feeder_online =
            (value.flags & HelmInfantry::HelmBaseStatus::FLAG_FEEDER_ONLINE) != 0U ? 1U : 0U;
        yaw_online = (value.flags & HelmInfantry::HelmBaseStatus::FLAG_YAW_ONLINE) != 0U &&
                     std::isfinite(value.yaw_motor_pos_rad);
        if (yaw_online)
        {
          dbg_yaw_motor_pos_rad = value.yaw_motor_pos_rad;
        }
      }
    }
    // Match the upper-board base status timeout in helm_gimbal.yaml.
    dbg_yaw_motor_valid = yaw_online && (now_ms - last_base_ms <= 50U);
    dbg_base_age_ms = last_base_ms != 0U ? (now_ms - last_base_ms) : 0xFFFFFFFFU;
    dbg_sync_valid = sync_online && (now_ms - last_sync_ms <= 20U) ? 1U : 0U;
    dbg_sync_age_ms = sync_online ? (now_ms - last_sync_ms) : 0xFFFFFFFFU;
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
