`pitch_vision_lqr_design.m` 用于给 `pitch` 自瞄模式设计 `LQI` 直接输出力矩的控制器。

状态定义：
`x = [pitch_ref - pitch_meas; pitch_rate_ref - pitch_rate_meas; integral(angle_err)]`

控制律：
`u = u_ff + K_angle * angle_err + K_rate * rate_err + K_integral * integral(angle_err)`

其中 `u_ff` 在固件里保留重力、静摩擦和静偏置补偿。

为了减小低速段抖动，固件里额外做了两件事：
`rate_measure` 先低通再参与反馈。
摩擦项在零速附近用平滑过零代替 `sign(...)` 硬切换。
积分项在固件里按真实控制周期 `dt` 累加，不再假设固定采样周期。

使用方法：
1. 在 MATLAB 里运行 `pitch_vision_lqr_design.m`
2. 调 `Q` / `R`
3. 把输出的 `K_angle` / `K_rate` / `K_integral` 粘到 `application/gimbal/pitch_vision_lqr.c`
