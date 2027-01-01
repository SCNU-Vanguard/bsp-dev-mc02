#pragma once

#include <cmath>
#include <cstdint>

// Lower-board Debug only. EmberProbe reads grouped objects directly from RAM.
extern "C"
{
struct DbgYawControl
{
  volatile float target_rad = 0.0f;
  volatile float imu_rad = 0.0f;
  volatile float error_rad = 0.0f;
  volatile float motor_pos_rad = 0.0f;
  volatile float z1_rad_s = 0.0f;
  volatile float z2_rad_s2 = 0.0f;
  volatile float a_prev_rad_s2 = 0.0f;
  volatile float wy_rad_s = 0.0f;
  volatile float wo_rad_s = 0.0f;
  volatile float dt_s = 0.0f;
  volatile float eso_gain = 0.0f;
  volatile float eso_comp = 0.0f;    // rad/s², subtracted from command
  volatile float eso_torque_nm = 0.0f;  // N·m before total torque saturation
  volatile uint32_t eso_valid = 0U;
  volatile float motor_omega_rad_s = 0.0f;
  volatile float torque_nm = 0.0f;
  volatile float ff_torque_nm = 0.0f;
  volatile float fb_torque_nm = 0.0f;
  volatile float gyro_z_rad_s = 0.0f;
  volatile float target_dot_rad_s = 0.0f;
  volatile float target_ddot_rad_s2 = 0.0f;
  volatile uint32_t active = 0U;
  volatile uint32_t lock_rel = 0U;
  volatile uint32_t mbc_valid = 0U;
  volatile uint32_t control_mode = 0U;  // 0=relax,1=lock_rel,2=MBC,3=PID
  volatile uint32_t sync_fresh = 0U;
  volatile float follow_error_rad = 0.0f;
  volatile uint32_t follow_allow = 0U;
  volatile float effective_inertia_kg_m2 = 0.0f;
};
inline DbgYawControl dbg_yaw{};

struct DbgChassisMotion
{
  volatile uint32_t mode = 0U;
  volatile float vw = 0.0f;  // rad/s before the motion threshold
  volatile uint32_t is_moving = 0U;
  volatile uint32_t active = 0U;
  volatile float drive_0_target_rad_s = 0.0f;
  volatile float drive_1_target_rad_s = 0.0f;
  volatile float drive_2_target_rad_s = 0.0f;
  volatile float drive_3_target_rad_s = 0.0f;
};
inline DbgChassisMotion dbg_chassis{};

struct DbgMotorIsOnline
{
  volatile uint32_t drive_0 = 0U;
  volatile uint32_t drive_1 = 0U;
  volatile uint32_t drive_2 = 0U;
  volatile uint32_t drive_3 = 0U;
  volatile uint32_t steer_0 = 0U;
  volatile uint32_t steer_1 = 0U;
  volatile uint32_t yaw = 0U;
  volatile uint32_t yaw_healthy = 0U;
  volatile uint32_t feeder = 0U;
};
inline DbgMotorIsOnline dbg_motor_is_online{};

struct DbgFeederTelemetry
{
  volatile float target_rpm = 0.0f;   // 速度环目标 (电机转子 RPM)
  volatile float actual_rpm = 0.0f;   // 电机反馈 (电机转子 RPM)
  volatile float command_norm = 0.0f; // 最近一次正常/退弹/单发分支的归一化电流指令
  volatile float torque_nm = 0.0f;    // 电机反馈力矩 (N·m)
  volatile float temp_c = 0.0f;       // 电机温度 (°C)
  volatile float total_angle_rad = 0.0f; // 解缠绕累计角度 (rad)
  volatile float virtual_heat = 0.0f;    // 本地估算虚拟热量
  volatile float heat_limit = 0.0f;      // 当前热量上限
  volatile float heat_reserve = 0.0f;    // 剩余热量余量
  volatile float fire_rate_hz = 0.0f;    // 斜坡限速后的射频 (Hz)
  volatile uint32_t bullet_count = 0U;   // 估算累计发弹数
  volatile uint32_t jam_state = 0U;      // 卡弹状态机: 0 NORMAL, 1 SUSPECT, 2 CONFIRM, 3 PROCESS, 4 FAULT_LATCHED
  volatile uint32_t jam_retries = 0U;    // 连续退弹重试次数
  volatile uint32_t overheated = 0U;     // 1 = 热量门控关闭
  volatile uint32_t braking = 0U;        // 1 = 停火主动刹车
  volatile uint32_t single_step = 0U;    // 1 = 单发步进进行中
  volatile uint32_t waiting_release = 0U; // 1 = 等待扳机释放重武装
  volatile uint32_t motor_state = 0U;    // 电机反馈 state
  volatile uint32_t motor_error = 0U;    // 电机反馈 error_id
};
inline DbgFeederTelemetry dbg_feeder{};
}

namespace ChassisDebug
{
inline void CaptureYawAngles(float target, float imu, float error, float motor_pos)
{
  dbg_yaw.target_rad = target;
  dbg_yaw.imu_rad = imu;
  dbg_yaw.error_rad = error;
  dbg_yaw.motor_pos_rad = motor_pos;
}

inline void CaptureYawEso(float z1, float z2, float a_prev, float wy, float wo, float dt,
                          float effective_inertia)
{
  dbg_yaw.effective_inertia_kg_m2 = effective_inertia;
  dbg_yaw.z1_rad_s = z1;
  dbg_yaw.z2_rad_s2 = z2;
  dbg_yaw.a_prev_rad_s2 = a_prev;
  dbg_yaw.wy_rad_s = wy;
  dbg_yaw.wo_rad_s = wo;
  dbg_yaw.dt_s = dt;
}

inline void CaptureYawComp(float gain, float comp, float torque)
{
  dbg_yaw.eso_gain = gain;
  dbg_yaw.eso_comp = comp;
  dbg_yaw.eso_torque_nm = torque;
  dbg_yaw.eso_valid = 1U;
}

inline void CaptureYawFlags(bool active, bool lock_rel, bool mbc_valid, bool sync_fresh,
                            float gyro_z, float target_dot, float target_ddot)
{
  dbg_yaw.active = active ? 1U : 0U;
  dbg_yaw.lock_rel = lock_rel ? 1U : 0U;
  dbg_yaw.mbc_valid = mbc_valid ? 1U : 0U;
  dbg_yaw.sync_fresh = sync_fresh ? 1U : 0U;
  dbg_yaw.gyro_z_rad_s = gyro_z;
  dbg_yaw.target_dot_rad_s = target_dot;
  dbg_yaw.target_ddot_rad_s2 = target_ddot;
}

inline void CaptureYawDrive(float motor_omega, float torque, float ff_torque, float fb_torque,
                            uint32_t mode)
{
  dbg_yaw.motor_omega_rad_s = motor_omega;
  dbg_yaw.torque_nm = torque;
  dbg_yaw.ff_torque_nm = ff_torque;
  dbg_yaw.fb_torque_nm = fb_torque;
  dbg_yaw.control_mode = mode;
}

inline void CaptureChassisMode(uint32_t mode, bool follow_allow, float follow_error)
{
  dbg_chassis.mode = mode;
  dbg_yaw.follow_allow = follow_allow ? 1U : 0U;
  dbg_yaw.follow_error_rad = follow_error;
}

inline void InvalidateYawEso() { dbg_yaw.eso_valid = 0U; }

inline void CaptureDrive(bool active, bool moving, float vw, const float (&targets)[4])
{
  dbg_chassis.vw = vw;
  dbg_chassis.is_moving = moving ? 1U : 0U;
  dbg_chassis.drive_0_target_rad_s = targets[0];
  dbg_chassis.drive_1_target_rad_s = targets[1];
  dbg_chassis.drive_2_target_rad_s = targets[2];
  dbg_chassis.drive_3_target_rad_s = targets[3];
  dbg_chassis.active = active ? 1U : 0U;
}

inline void CaptureMotorOnline(const bool (&drive_ok)[4], const bool (&steer_ok)[2],
                               bool yaw_ok, bool yaw_healthy, bool feeder_online)
{
  dbg_motor_is_online.drive_0 = drive_ok[0] ? 1U : 0U;
  dbg_motor_is_online.drive_1 = drive_ok[1] ? 1U : 0U;
  dbg_motor_is_online.drive_2 = drive_ok[2] ? 1U : 0U;
  dbg_motor_is_online.drive_3 = drive_ok[3] ? 1U : 0U;
  dbg_motor_is_online.steer_0 = steer_ok[0] ? 1U : 0U;
  dbg_motor_is_online.steer_1 = steer_ok[1] ? 1U : 0U;
  dbg_motor_is_online.yaw = yaw_ok ? 1U : 0U;
  dbg_motor_is_online.yaw_healthy = yaw_healthy ? 1U : 0U;
  dbg_motor_is_online.feeder = feeder_online ? 1U : 0U;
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
  dbg_feeder.target_rpm = std::isfinite(target_rotor_omega_rad_s)
                              ? target_rotor_omega_rad_s * kRadPerSecToRpm
                              : 0.0f;
  dbg_feeder.actual_rpm = std::isfinite(actual_rotor_omega_rad_s)
                              ? actual_rotor_omega_rad_s * kRadPerSecToRpm
                              : 0.0f;
  dbg_feeder.command_norm = command_norm;
  dbg_feeder.torque_nm = torque_nm;
  dbg_feeder.temp_c = temp_c;
  dbg_feeder.total_angle_rad = total_angle_rad;
  dbg_feeder.virtual_heat = virtual_heat;
  dbg_feeder.heat_limit = heat_limit;
  dbg_feeder.heat_reserve = heat_reserve;
  dbg_feeder.fire_rate_hz = fire_rate_hz;
  dbg_feeder.bullet_count = bullet_count;
  dbg_feeder.jam_state = jam_state;
  dbg_feeder.jam_retries = jam_retries;
  dbg_feeder.overheated = overheated ? 1U : 0U;
  dbg_feeder.braking = braking ? 1U : 0U;
  dbg_feeder.single_step = single_step ? 1U : 0U;
  dbg_feeder.waiting_release = waiting_release ? 1U : 0U;
  dbg_feeder.motor_state = static_cast<uint32_t>(motor_state);
  dbg_feeder.motor_error = static_cast<uint32_t>(motor_error_id);
}
}  // namespace ChassisDebug
