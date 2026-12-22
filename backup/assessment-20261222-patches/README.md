# 全向步兵拍考核电控模块补丁存档（2026-12-22）

本分支 `assessment/omni-20261222` 保存了 2026-12-22 考核拍摄时的电控定版参数（`User/xrobot.yaml`）：
- 云台 MBC：Pitch `kp=620, kd=28, wo=38, tc=0.028`｜Yaw `kp=310, kd=28, wo=16, tc=0.0`
- 发射机构：`fric_target_rpm=8300`, `manual=8.0`, `auto=10.0`, `fire_rate_ramp=400.0`
- 底盘：考核模式三档均为 `RELAX`，`wheel_controls_chassis=false`

## 对应模块补丁与基准 Commit
- `NeckGimbal.patch`（同步已推至 `SCNU-Vanguard/NeckGimbal` 分支 `assessment/omni-20261222`，基准 `88f5850`）
- `DR16.patch` / `CMD.patch` / `Chassis.patch`（上游 `QDU-Robomaster` 模块本地补丁）
- `TurtleBase.patch` / `TurtleHead.patch`（工作区同日哨兵模块补丁备份）
