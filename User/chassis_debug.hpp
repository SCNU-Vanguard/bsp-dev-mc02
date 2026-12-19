#pragma once

#include <cstdint>

// Lower-board Debug only. EmberProbe reads these scalars directly from RAM.
extern "C"
{
inline volatile float dbg_target_yaw_rad = 0.0f;
inline volatile float dbg_imu_yaw_rad = 0.0f;
inline volatile float dbg_yaw_error_rad = 0.0f;
inline volatile float dbg_yaw_motor_pos_rad = 0.0f;
inline volatile float dbg_yaw_z1_rad_s = 0.0f;
inline volatile float dbg_yaw_z2_rad_s2 = 0.0f;
inline volatile float dbg_yaw_a_prev_rad_s2 = 0.0f;
inline volatile float dbg_yaw_wy_rad_s = 0.0f;
inline volatile float dbg_yaw_wo_rad_s = 0.0f;
inline volatile float dbg_yaw_dt_s = 0.0f;
inline volatile float dbg_yaw_eso_gain = 0.0f;
inline volatile float dbg_yaw_eso_comp = 0.0f;    // rad/s², subtracted from command
inline volatile float dbg_yaw_eso_torque = 0.0f;  // N·m before total torque saturation
inline volatile uint32_t dbg_yaw_eso_valid = 0U;
inline volatile float dbg_yaw_motor_omega_rad_s = 0.0f;
inline volatile float dbg_yaw_torque_nm = 0.0f;
inline volatile float dbg_yaw_ff_torque_nm = 0.0f;
inline volatile float dbg_yaw_fb_torque_nm = 0.0f;
inline volatile float dbg_yaw_gyro_z_rad_s = 0.0f;
inline volatile float dbg_yaw_target_dot_rad_s = 0.0f;
inline volatile float dbg_yaw_target_ddot_rad_s2 = 0.0f;
inline volatile uint32_t dbg_yaw_active = 0U;
inline volatile uint32_t dbg_yaw_lock_rel = 0U;
inline volatile uint32_t dbg_yaw_mbc_valid = 0U;
inline volatile uint32_t dbg_yaw_control_mode = 0U;  // 0=relax,1=lock_rel,2=MBC,3=PID
inline volatile uint32_t dbg_yaw_sync_fresh = 0U;
inline volatile float dbg_yaw_follow_error_rad = 0.0f;
inline volatile uint32_t dbg_yaw_follow_allow = 0U;
inline volatile uint32_t dbg_chassis_mode = 0U;
inline volatile float dbg_chassis_vw = 0.0f;  // rad/s before the motion threshold
inline volatile uint32_t dbg_chassis_is_moving = 0U;
inline volatile uint32_t dbg_chassis_active = 0U;
inline volatile float dbg_chassis_drive_0_target_rad_s = 0.0f;
inline volatile float dbg_chassis_drive_1_target_rad_s = 0.0f;
inline volatile float dbg_chassis_drive_2_target_rad_s = 0.0f;
inline volatile float dbg_chassis_drive_3_target_rad_s = 0.0f;
inline volatile uint32_t dbg_motor_drive_0_online = 0U;
inline volatile uint32_t dbg_motor_drive_1_online = 0U;
inline volatile uint32_t dbg_motor_drive_2_online = 0U;
inline volatile uint32_t dbg_motor_drive_3_online = 0U;
inline volatile uint32_t dbg_motor_steer_0_online = 0U;
inline volatile uint32_t dbg_motor_steer_1_online = 0U;
inline volatile uint32_t dbg_motor_yaw_online = 0U;
inline volatile uint32_t dbg_motor_yaw_healthy = 0U;
inline volatile uint32_t dbg_motor_feeder_online = 0U;
}

namespace ChassisDebug
{
inline void CaptureYawAngles(float target, float imu, float error, float motor_pos)
{
  dbg_target_yaw_rad = target;
  dbg_imu_yaw_rad = imu;
  dbg_yaw_error_rad = error;
  dbg_yaw_motor_pos_rad = motor_pos;
}

inline void CaptureYawEso(float z1, float z2, float a_prev, float wy, float wo, float dt)
{
  dbg_yaw_z1_rad_s = z1;
  dbg_yaw_z2_rad_s2 = z2;
  dbg_yaw_a_prev_rad_s2 = a_prev;
  dbg_yaw_wy_rad_s = wy;
  dbg_yaw_wo_rad_s = wo;
  dbg_yaw_dt_s = dt;
}

inline void CaptureYawComp(float gain, float comp, float torque)
{
  dbg_yaw_eso_gain = gain;
  dbg_yaw_eso_comp = comp;
  dbg_yaw_eso_torque = torque;
  dbg_yaw_eso_valid = 1U;
}

inline void CaptureYawFlags(bool active, bool lock_rel, bool mbc_valid, bool sync_fresh,
                            float gyro_z, float target_dot, float target_ddot)
{
  dbg_yaw_active = active ? 1U : 0U;
  dbg_yaw_lock_rel = lock_rel ? 1U : 0U;
  dbg_yaw_mbc_valid = mbc_valid ? 1U : 0U;
  dbg_yaw_sync_fresh = sync_fresh ? 1U : 0U;
  dbg_yaw_gyro_z_rad_s = gyro_z;
  dbg_yaw_target_dot_rad_s = target_dot;
  dbg_yaw_target_ddot_rad_s2 = target_ddot;
}

inline void CaptureYawDrive(float motor_omega, float torque, float ff_torque, float fb_torque,
                            uint32_t mode)
{
  dbg_yaw_motor_omega_rad_s = motor_omega;
  dbg_yaw_torque_nm = torque;
  dbg_yaw_ff_torque_nm = ff_torque;
  dbg_yaw_fb_torque_nm = fb_torque;
  dbg_yaw_control_mode = mode;
}

inline void CaptureChassisMode(uint32_t mode, bool follow_allow, float follow_error)
{
  dbg_chassis_mode = mode;
  dbg_yaw_follow_allow = follow_allow ? 1U : 0U;
  dbg_yaw_follow_error_rad = follow_error;
}

inline void InvalidateYawEso() { dbg_yaw_eso_valid = 0U; }

inline void CaptureDrive(bool active, bool moving, float vw, const float (&targets)[4])
{
  dbg_chassis_vw = vw;
  dbg_chassis_is_moving = moving;
  dbg_chassis_drive_0_target_rad_s = targets[0];
  dbg_chassis_drive_1_target_rad_s = targets[1];
  dbg_chassis_drive_2_target_rad_s = targets[2];
  dbg_chassis_drive_3_target_rad_s = targets[3];
  dbg_chassis_active = active;
}

inline void CaptureMotorOnline(const bool (&drive_ok)[4], const bool (&steer_ok)[2],
                               bool yaw_ok, bool yaw_healthy, bool feeder_online)
{
  dbg_motor_drive_0_online = drive_ok[0] ? 1U : 0U;
  dbg_motor_drive_1_online = drive_ok[1] ? 1U : 0U;
  dbg_motor_drive_2_online = drive_ok[2] ? 1U : 0U;
  dbg_motor_drive_3_online = drive_ok[3] ? 1U : 0U;
  dbg_motor_steer_0_online = steer_ok[0] ? 1U : 0U;
  dbg_motor_steer_1_online = steer_ok[1] ? 1U : 0U;
  dbg_motor_yaw_online = yaw_ok ? 1U : 0U;
  dbg_motor_yaw_healthy = yaw_healthy ? 1U : 0U;
  dbg_motor_feeder_online = feeder_online ? 1U : 0U;
}
}  // namespace ChassisDebug
