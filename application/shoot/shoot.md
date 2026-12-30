# 发射机构

`ShootTask()` 订阅 `shoot_cmd`，每周期发布 `shoot_feed`。保留 CAN1 ID 3/4 的两台 M3508 和 CAN2 ID 3 的 M2006。

## 拨盘位置控制

- `ShootInit()` 将 PE11 从 TIM1_CH2 复用改为上拉输入。首次读到非零 `ecd` 时建立临时位置基准，随后首次红外上升沿重新定基准。
- `LOADER_ANGLE_PER_BULLET` 在 `application/robot_def.h` 中配置，单位是电机轴度数，默认沿用八分度、36:1 减速比。`loader_offset` 和 `loader_pitch_offset` 默认均为零。
- `LOAD_STOP` 保持分度目标；单发只响应从停止到单发的边沿。单发分支设置 150 ms 不应期，期间仍处理电机启停，但跳过后续控制和反馈发布。连发周期由 `1000 / shoot_rate` 决定。
- `Load_Reverse()` 使用拨盘电流均值和持续周期判断堵转。反转时，每周期以当前角度减一个分度作为目标。`SHOOT_OFF` 停用三个电机，摩擦轮关闭时由 CMD 下发 `LOAD_STOP`。

## 反馈语义

`shoot_count` 表示累计接受的正向分度目标数量，不确认实际出弹。每次新增目标时记一次热量。空弹、卡弹或中途停止也可能已计数。红外校准、退弹、停机和重新上线均不增减累计计数。

摩擦轮使用速度环和启停斜坡，目标转速根据 `shoot_cmd.bullet_speed` 调整。摩擦轮转速变化不参与计数。TIM6 中断负责热量冷却，CMD 继续使用原有热量余量和消息结构。
