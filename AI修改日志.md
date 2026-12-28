# AI 修改日志

## 2026-12-28 - DM 驱动和云台控制更新

- 采用 Sentry 的 MIT 量程配置、前馈顺序、离线探测和停机保护，未引入 MPC 并联 PID。
- GYRO 两轴改为固定增益串级 PID。Yaw 自瞄已从下文历史版本的 LQI 切换到惯量加速度前馈 + PD，通过 OPEN_LOOP 的参考值输出力矩。
- 移除模糊调参、未使用的 ADRC/ESO 和 Pitch LQI 代码及其 MATLAB 脚本。当前控制链见 `application/gimbal/gimbal.md`。

## 2026-12-28 - Yaw 电机切换为 DM4310

### 目的

将云台 Yaw 电机从 GM6020 改为 DM4310，与 Pitch 使用同一类达妙电机接口，同时保留现有 Yaw 模糊 PID、LQI、速度前馈和视觉模式控制结构。

### 修改内容

- `application/gimbal/gimbal.c`
  - 将 `yaw_motor` 从 `DJIMotorInstance` 改为 `DMMotorInstance`。
  - Yaw 配置改为 CAN2、控制 ID `0x1`、反馈 ID `0x11`、`DM_4310`、MIT 力矩控制模式。
  - 保留原 Yaw 模糊 PID、LQI 和前馈算法；把原 GM6020 电流单位按全量程映射为 DM4310 力矩单位，输出限幅为 `3 N·m`。
  - 视觉模式继续使用 LQI 输出，并通过 `DMMotorSetTorque()` 传给 DM 驱动，避免控制输出丢失。
  - Yaw 反馈位置从弧度换算为 `0~360°` 单圈角度，并换算 `yaw_ecd` 供底盘跟随逻辑使用。
- `application/cmd/robot_cmd.c`
  - 关闭 `ONE_BOARD` 下未启用的底盘 CAN2 注册，避免底盘的 `0x11` 与 Yaw DM4310 的 `0x11` 反馈冲突。
  - 保留底盘上传数据指针，发送底盘 CAN 前增加空指针保护。

### 作用

Yaw 使用 DM4310 后仍沿用原来的控制流程，速度环、前馈和 LQI 不会被替换或删除；反馈换算后，原有底盘跟随和云台控制代码可以继续使用。

### 验证

- 使用本机 ARM GCC 进行完整编译，所有源文件编译通过并成功链接。
- 生成的固件大小：FLASH 约 `101324 B`，RAM 约 `82720 B`。
- 编译中仍有未使用变量/函数警告（包括关闭底盘 CAN 注册后的未使用回调），没有新增编译错误。

### 后续

- 烧录后确认 Yaw 达妙反馈计数持续增加、控制 ID 为 `1`、反馈 ID 为 `0x11`。
- 实机确认 Yaw 正反方向；如果方向相反，再检查是否需要在 `gimbal.c` 中设置电机反转。
- 如果底盘跟随的零点不对，重新标定 `robot_def.h` 中的 `YAW_CHASSIS_ALIGN_ECD`。
