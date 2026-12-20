#pragma once

#include <cmath>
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

// Feeder telemetry / 拨弹盘遥测
inline volatile float dbg_feeder_target_rpm = 0.0f;   // 速度环目标 (电机转子 RPM)
inline volatile float dbg_feeder_actual_rpm = 0.0f;   // 电机反馈 (电机转子 RPM)
inline volatile float dbg_feeder_command_norm = 0.0f; // 最近一次正常/退弹/单发分支的归一化电流指令
inline volatile float dbg_feeder_torque_nm = 0.0f;    // 电机反馈力矩 (N·m)
inline volatile float dbg_feeder_temp_c = 0.0f;       // 电机温度 (°C)
inline volatile float dbg_feeder_total_angle_rad = 0.0f; // 解缠绕累计角度 (rad)
inline volatile float dbg_feeder_virtual_heat = 0.0f;    // 本地估算虚拟热量
inline volatile float dbg_feeder_heat_limit = 0.0f;      // 当前热量上限
inline volatile float dbg_feeder_heat_reserve = 0.0f;    // 剩余热量余量
inline volatile float dbg_feeder_fire_rate_hz = 0.0f;    // 斜坡限速后的射频 (Hz)
inline volatile uint32_t dbg_feeder_bullet_count = 0U;   // 估算累计发弹数
inline volatile uint32_t dbg_feeder_jam_state = 0U;      // 卡弹状态机: 0 NORMAL, 1 SUSPECT, 2 CONFIRM, 3 PROCESS, 4 FAULT_LATCHED
inline volatile uint32_t dbg_feeder_jam_retries = 0U;    // 连续退弹重试次数
inline volatile uint32_t dbg_feeder_overheated = 0U;     // 1 = 热量门控关闭
inline volatile uint32_t dbg_feeder_braking = 0U;        // 1 = 停火主动刹车
inline volatile uint32_t dbg_feeder_single_step = 0U;    // 1 = 单发步进进行中
inline volatile uint32_t dbg_feeder_waiting_release = 0U; // 1 = 等待扳机释放重武装
inline volatile uint32_t dbg_feeder_motor_state = 0U;    // 电机反馈 state
inline volatile uint32_t dbg_feeder_motor_error = 0U;    // 电机反馈 error_id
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

inline void CaptureFeeder(float target_rotor_omega_rad_s, float actual_rotor_omega_rad_s,
                          float command_norm, float torque_nm, float temp_c,
                          float total_angle_rad, float virtual_heat, float heat_limit,
                          float heat_reserve, float fire_rate_hz, uint32_t bullet_count,
                          uint32_t jam_state, uint32_t jam_retries, bool overheated,
                          bool braking, bool single_step, bool waiting_release,
                          uint8_t motor_state, uint8_t motor_error_id)
{
  constexpr float kRadPerSecToRpm = 60.0f / 6.283185307179586f;
  dbg_feeder_target_rpm =
      std::isfinite(target_rotor_omega_rad_s) ? target_rotor_omega_rad_s * kRadPerSecToRpm
                                               : 0.0f;
  dbg_feeder_actual_rpm =
      std::isfinite(actual_rotor_omega_rad_s) ? actual_rotor_omega_rad_s * kRadPerSecToRpm
                                               : 0.0f;
  dbg_feeder_command_norm = command_norm;
  dbg_feeder_torque_nm = torque_nm;
  dbg_feeder_temp_c = temp_c;
  dbg_feeder_total_angle_rad = total_angle_rad;
  dbg_feeder_virtual_heat = virtual_heat;
  dbg_feeder_heat_limit = heat_limit;
  dbg_feeder_heat_reserve = heat_reserve;
  dbg_feeder_fire_rate_hz = fire_rate_hz;
  dbg_feeder_bullet_count = bullet_count;
  dbg_feeder_jam_state = jam_state;
  dbg_feeder_jam_retries = jam_retries;
  dbg_feeder_overheated = overheated ? 1U : 0U;
  dbg_feeder_braking = braking ? 1U : 0U;
  dbg_feeder_single_step = single_step ? 1U : 0U;
  dbg_feeder_waiting_release = waiting_release ? 1U : 0U;
  dbg_feeder_motor_state = static_cast<uint32_t>(motor_state);
  dbg_feeder_motor_error = static_cast<uint32_t>(motor_error_id);
}
}  // namespace ChassisDebug
