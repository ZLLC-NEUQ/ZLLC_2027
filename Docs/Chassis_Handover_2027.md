# ZLLC 2027 底盘部分交接文档

> 适用对象：接手底盘控制的下一位同学
> 代码基线：`4920d44`（refactor(chassis): 精简注释与死代码, 转位削力下限随车速自适应）
> 工作区额外改动：`crt_chassis.h` / `crt_chassis.cpp` 有 1 处未提交改动 —— **力/力矩限幅按功率预算动态收缩**（见 6.5），逻辑已写进代码，改动尚未提交、未单独上板验证
> 交接范围：**仅底盘（`CHASSIS` 构建分支）**。云台/发射机构、FreeRTOS 框架、IMU/EKF、性能统计等通用内容见 `Docs/Project_Summary_2027.md`

---

## 目录

- [0. 一分钟速览](#0-一分钟速览)
- [1. 先看什么（推荐阅读顺序）](#1-先看什么推荐阅读顺序)
- [2. 机械构型与坐标系](#2-机械构型与坐标系)
- [3. 硬件清单与总线映射](#3-硬件清单与总线映射)
- [4. 整车参数（实测）](#4-整车参数实测)
- [5. 代码结构与运行时序](#5-代码结构与运行时序)
- [6. 控制算法逐环节说明](#6-控制算法逐环节说明)
- [7. 宏开关总表](#7-宏开关总表)
- [8. 调试与观测手段](#8-调试与观测手段)
- [9. 已定稿参数清单（不要随意改）](#9-已定稿参数清单不要随意改)
- [10. 已知问题、风险与待办](#10-已知问题风险与待办)
- [11. 上电与验收流程](#11-上电与验收流程)
- [12. 故障排查速查表](#12-故障排查速查表)
- [13. 交接清单](#13-交接清单)

---

## 0. 一分钟速览

- **构型**：等腰三角形三舵轮。`[0]` 前轮居中（舵向用 **DM2325 + 外置磁编 MA600**），`[1]` 左后、`[2]` 右后（舵向用 **C620 + MA600**）；三个行进轮均为 **M3508**。
- **控制周期**：1ms 控制任务内做奇偶分频，底盘实际 **2ms（500Hz）** 跑一次完整控制。
- **一帧控制的数据流**：
  遥控目标 → 斜坡平滑 → 三轮正解算（阻尼最小二乘）→ 三环 LADRC（Vx、Vy、Wz）→ 重力前馈 → 功率预算限幅 → 转位削力 → **3×3 阻尼最小二乘力分配 + 摩擦圆重分配** → 逐轮扭矩（阻尼 + 超速切断 + 斜率限幅）→ CAN 2ms 下发（500Hz）。
  舵向链条独立：逆运动学求目标角 → DM 跑代码内角度环+速度环（只下发扭矩）／C620 跑角度环。
- **功率**：`config.h` 打开 `POWER_LIMIT_JH`，超电固定功率策略，**上限 50W**；平移目标速度上限随功率预算线性缩放（50W→1.3m/s，200W→3.0m/s）。
- **反馈**：默认 **轮式里程计**（`CHASSIS_BYPASS_KALMAN=1`，卡尔曼闲置）；偏航反馈用 **IMU 陀螺 yaw**（`CHASSIS_WZ_GYRO=1`，IMU 掉线自动回退里程计）。
- **本车与原版的最大差异**：解算旋转中心已从三角形质心**前移到前舵轴线正后方 214mm（云台位置）**；IMU 安装位置也与原版不同；前轮硬件整套换成了 DM2325 + 外磁编。

---

## 1. 先看什么（推荐阅读顺序）

| 顺序 | 文件 / 位置 | 看什么 |
|---|---|---|
| 1 | `User/Chariot/Inc/crt_chassis.h` 顶部宏区 | 所有功能开关、几何/整车参数、状态机类声明；一眼看清"现在开了什么" |
| 2 | `Class_Steering_Wheel_Chassis::Init()` | 电机 ID、减速比、PID/LADRC 参数、零位、轮心坐标全部在这里落地 |
| 3 | `TIM_Calculate_PeriodElapsedCallback()` | 一帧控制的编排顺序（斜坡→估计→舵向→力→功率→观测） |
| 4 | `Stree_Angle_Resolution()` | 舵向逆解、方向锁存/180°翻转、削力/前馈入口、Y 形自锁执行 |
| 5 | `Force_Speed_Resolution()` | 三环、重力前馈、限幅、力分配、摩擦圆、扭矩落地（**最核心也最长**） |
| 6 | `User/Interaction/Src/ita_chariot.cpp` 的 `Control_Chassis_Test()` | 遥控器如何映射成目标速度/模式 |
| 7 | `User/Task/Src/tsk_config_and_callback.cpp` | CAN1/CAN3 收包分发、1ms→2ms 分频、Alive 在线检测 |

---

## 2. 机械构型与坐标系

### 2.1 轮组编号

```
          [0]          前轮，居中（舵向：DM2325 + MA600）
   [1]          [2]    [1] 左后轮   [2] 右后轮（舵向：C620 + MA600）
```

### 2.2 坐标系约定（**左手系，不要按右手系去"修符号"**）

- `x` 向左为正，`y` 向前为正，`z` 向上；`wz` 俯视逆时针为正。
- 遥控摇杆右拨为正，因此 `Control_Chassis_Test()` 里 x 方向取了负号。
- 因为含 x/y 的二维映射行列式为 **-1**，这是正确的左手系表现，不是 bug。

### 2.3 几何参数

| 宏 | 值 | 含义 |
|---|---|---|
| `TRI_BASE_M` | 0.532 m | 等腰三角形底边（两后轮间距方向） |
| `TRI_HEIGHT_M` | 0.449 m | 三角形高（前后轮距方向） |
| `POS_FRONT_FWD` | 0.2993 m | 前轮相对三角形质心向前 |
| `POS_REAR_FWD` | -0.1497 m | 后轮相对质心向后 |
| `POS_REAR_LAT` | 0.266 m | 后轮相对中线左/右 |
| `ROT_CENTER_BEHIND_FRONT_M` | 0.214 m | **解算旋转中心**：前舵轴线正后方 214mm（云台正下方） |
| `ROT_CENTER_Y` | 0.0853 m | 旋转中心相对三角形质心前向偏移 |

`Init()` 中把轮心坐标平移到旋转中心后，代码里实际使用的轮心坐标是：

| 轮组 | `Wheel_Pos_X`（左正） | `Wheel_Pos_Y`（前正） |
|---|---|---|
| 0 前轮 | 0.000 | +0.214 |
| 1 左后 | +0.266 | -0.235 |
| 2 右后 | -0.266 | -0.235 |

> ⚠️ **修改旋转中心必须同步改所有 `Wheel_Pos_*` 相关计算**（正解、逆解、力分配三处共用同一组坐标，虽然代码已统一，但改动后要重新验收直行/旋转/横移）。

---

## 3. 硬件清单与总线映射

### 3.1 行进轮与舵向轮

| 轮组 | 行进电机 | 行进 CAN 反馈 ID | 行进减速比 | 轮半径 | 滚动方向符号 | 舵向电机 | 舵向 CAN 反馈 ID | 磁编 CAN ID | 舵向零位 |
|---|---|---|---|---|---|---|---|---|---|
| 0 前 | M3508 | `0x206` | **17.203**（`FRONT_WHEEL_REDUCTION_RATIO`） | **0.07 m** | -1 | **DM2325** | `0x204`（发送 `0x04`） | `0xD2` | 0.83 rad |
| 1 左后 | M3508 | `0x207` | 15.76 | 0.06 m | +1 | C620 | `0x208` | `0xD4` | -2.17 rad |
| 2 右后 | M3508 | `0x205` | 15.76 | 0.06 m | +1 | C620 | `0x201` | `0xD1` | 2.17 rad |

- `Wheel_Radius[]` 是**逐轮数组**，前轮 0.07m、后轮 0.06m，互不影响。
- `Wheel_Roll_Sign[]` 是机械安装方向补偿，前轮为 -1，改动机械后必须重新确认，否则里程计与轮速方向会整体反。
- 舵向零位 = 该轮机械正前方时磁编读到的角度，换磁编/换机械后必须重标。

### 3.2 CAN1（FDCAN1）收发

**接收（`Chassis_Device_CAN1_Callback()`）**

| ID | 设备 |
|---|---|
| `0x201` | 2 组（右后）舵向 C620 |
| `0x204` | DM2325 反馈（Master ID，等于 `0x04 + 0x200`） |
| `0x205` / `0x206` / `0x207` | 右后 / 前 / 左后行进 M3508 |
| `0x208` | 1 组（左后）舵向 C620 |
| `0x67` | 超电上报（含 `Chassis_Actual_Power`） |

**发送**

| 帧 ID | 内容 | 周期 |
|---|---|---|
| `0x1FF` | `0x205` 右后行进 / `0x206` 前行进 / `0x207` 左后行进 / `0x208` 左后舵向 | 2ms（500Hz） |
| `0x200` | `0x201` 右后舵向 | 2ms（500Hz） |
| `0x04` | DM2325 MIT 控制帧（`k_p=0, k_d=0`，只给扭矩） | **2ms**，由舵向解算内 `Steer_TIM_PID(0)` 触发 |
| `0x66` | 超电控制帧 | 50Hz |

> 说明：`drv_can.cpp` 里 `0x200` 被注释成"轮向"、`0x1FF` 被注释成"舵向"，**注释与实际映射相反**（实际是大疆标准：`0x1FF` 装 ID 5~8，`0x200` 装 ID 1~4）。映射本身正确，只是注释误导，不要照注释改代码。

### 3.3 CAN3（磁编专用）

| ID | 设备 |
|---|---|
| `0xD2` | 0 组（前）MA600 |
| `0xD4` | 1 组（左后）MA600 |
| `0xD1` | 2 组（右后）MA600 |

### 3.4 其他外设

| 外设 | 接口 | 备注 |
|---|---|---|
| DR16 接收机 | **UART5，信号线必须接 PD2** | 接错/不共地会出现收到全 0 帧、底盘被自动失能 |
| 裁判系统 | UART10 | 心跳、UI、热量等 |
| VOFA+ 调试 | UART7，921600 | `CHASSIS_VOFA_TEST=1`，每 2ms 一帧 JustFloat |
| 超电 | CAN1 | 1Mbps，接收 `0x67`、发送 `0x66` |
| 调试器 | SWD（CMSIS-DAP） | 支持 OpenOCD 非侵入采样 |

> `CHASSIS` 构建下 **CAN2 收包回调为空、给云台/上板的收发全部被注释**，这是"单底盘 + DR16 直连"的独立形态，不要误以为通信掉了是 bug。`H7_Offset_X/Y` 因此只能保持代码默认值（云台在线写入的那条通路未启用）。

---

## 4. 整车参数（实测）

| 参数 | 值 | 宏 |
|---|---|---|
| 整车质量 | **26.8 kg** | `CHASSIS_TOTAL_MASS` |
| 前轮静载 | 16.003 kg（157.0 N） | `COM_CALIB_M0` |
| 左后静载 | 6.167 kg（60.5 N） | `COM_CALIB_M1` |
| 右后静载 | 4.630 kg（45.4 N） | `COM_CALIB_M2` |
| 逐轮摩擦系数 | 0.50 / 0.55 / 0.55 | `TRACTION_MU_0/1/2` |
| 逐轮摩擦圆 | 78.5 / 33.3 / 25.0 N，合计 **136.8 N** | 由静载×μ 实时计算 |
| 质心高度 | 0.139 m | `CHASSIS_COM_HEIGHT_M`（仅坡道载荷转移用） |
| IMU 零偏 | Roll -1.27°，Pitch -3.19°（**左倾为正**） | `IMU_ROLL_OFFSET_DEG` / `IMU_PITCH_OFFSET_DEG` |
| IMU 离心补偿 | `H7_Offset_X=-0.0403`，`H7_Offset_Y=0.0021`（= -r） | 旧车实测值，新底盘未重标 |

**IMU 轴向（实测，已双重验证）**

- 物理 x = 车头方向，物理 y = 车体左侧，物理 z = 向上（静止 `accel_z≈+9.7`）。
- 陀螺 `gyro_z` 正 = 俯视逆时针，与底盘 `wz` 同向，**不需要取反**。
- 代码里 `Ins_Accel_X_b ← IMU_Y`、`Ins_Accel_Y_b ← IMU_X` 的"纯交换"是正确的。

---

## 5. 代码结构与运行时序

### 5.1 文件职责

| 文件 | 职责 |
|---|---|
| `User/Chariot/Inc/crt_chassis.h` | 全部宏开关、几何/整车参数、4 个状态机类、`Class_Steering_Wheel_Chassis` 声明与内联访问器 |
| `User/Chariot/Src/crt_chassis.cpp` | 底盘全部实现：估计、逆解、三环、力分配、功率、观测通道 |
| `User/Interaction/Src/ita_chariot.cpp` | 底盘与遥控器/上下板交互：`Control_Chassis_Test()`、CAN 上下板回调、50ms 在线检测 |
| `User/Task/Src/tsk_config_and_callback.cpp` | CAN1/CAN3 收包分发、初始化绑定、1ms 任务的分频与调用入口 |
| `User/Driver/Src/drv_can.cpp` | `TIM_CAN_PeriodElapsedCallback()`：2ms 电流帧、50Hz 超电帧（注释里的 250Hz 与实际不符） |
| `User/Device/*dvc_djimotor, dmmotor, supercap*` | C620 / DM2325 / 超电驱动 |
| `User/Algorithm/*alg_ladrc, alg_pid, alg_slope, alg_fsm, kalman_filter*` | 控制算法组件 |
| `Tools/build_flash.ps1` | 一键编译（Keil AC6）+ 烧录（OpenOCD + CMSIS-DAP） |
| `Tools/openocd_sample.py` | 运行时非侵入采样（SWD 直接读 RAM） |

### 5.2 调度与周期

| 节拍 | 载体 | 内容 |
|---|---|---|
| 1ms | `Task_1ms_Control`（`User/Task/Src/freertos_tasks.cpp`） | 应用 IMU 快照、处理接收队列、10ms 板间打包、`Task1ms_TIM5_Callback()` |
| **2ms** | `Task1ms_TIM5_Callback()` 里的 `mod2` 奇偶分频 | `chariot.TIM_Calculate_PeriodElapsedCallback()` → 底盘完整控制 |
| 1ms | `Task_100us_Fast`（历史名，实为 1ms） | 只跑 IMU 私有解算区 |
| 1ms | `Task_1ms_Alive` | 低优先级；50ms 门控执行模块在线扫描（电机/磁编/DR16/裁判/超电） |
| 后台 | `Task_Background` | 50ms 循环 UI/日志等 |
| 2ms | `drv_can.cpp` 的 `mod2` 分频 | 电流帧 `0x1FF` / `0x200`（源码注释写的 250Hz 与实际 500Hz 不符） |
| 50Hz | 同上 `mod20` 分频 | 超电控制帧 `0x66` |

> 工程里所有"2ms 周期计数"换算：`500` 期 = 1s。状态机里 `Time >= X * 0.5f` 就是在把毫秒换成 2ms 计数。

### 5.3 一帧（2ms）执行顺序

`Class_Steering_Wheel_Chassis::TIM_Calculate_PeriodElapsedCallback()`：

1. `Slope_Velocity_X/Y`、`Slope_Omega` 推进斜坡。
2. `Chassis_Speed_Estimate()`：三轮正解算 → 静止判定 → 反馈源选择 → 航向积分 → **航向保持状态机**（输出 `Omega_Target_Effective`）。
3. `Stree_Angle_Resolution()`：失能/磁编门控 → `Lock_Brake` 状态机（Y 形自锁）→ 三舵轮逆解 → 方向锁存与 180° 翻转 → 舵向 PID → 舵向输出斜率限幅 → 目标轮速。
4. `Force_Speed_Resolution()`：三环 → 重力前馈 → 力限幅 → 转位削力 → 力分配 → 摩擦圆 → 扭矩落地 → 下发 C620 扭矩指令。
5. 超电/功率：`Supercap.TIM_Supercap_PeriodElapsedCallback()` → 取回功率上限 → 功率缩放目标速度上限 → `Power_Limit.Power_Task()` 按模型收缩电流 → 写回电机输出。
6. 观测：VOFA 帧（UART7 DMA）、`dbg_ext` 快照、可选 `jt_pow_buf` 插桩。
7. 失能兜底：底盘 `DISABLE` 时把所有电机强制成开环 0 输出。

### 5.4 输入链路（遥控）

```
DR16 一帧串口数据
  → UART5 中断/USB 队列
  → FreeRTOS_DispatchUART()（控制任务上下文）
  → DR16_UART5_Callback()
  → Class_Chariot::Control_Chassis_Test()   // 生成目标速度 / 控制模式
  → Chassis.Set_Target_Velocity_X/Y()、Set_Chassis_Control_Type()
```

**DR16 拨杆映射（`CHASSIS` 构型，无云台）**

| 左拨杆 | 行为 |
|---|---|
| 上 | 小陀螺（右拨杆下 = 反向小陀螺 `SPIN_NePositive`），目标角速度 = `Spin_Omega = 10 rad/s` |
| 中 | 手动直驱 `Drive`，右摇杆 X 控制转向 |
| 下 | **失能 `DISABLE`** |

- 摇杆做了"矩形→圆形"映射，保证任意方向打满时速度模一致。
- DR16 离线（50ms 在线检测）→ `TIM_Alive_Protect_PeriodElapsedCallback()` 主动把底盘置 `DISABLE` 并清目标。

---

## 6. 控制算法逐环节说明

### 6.1 目标与斜坡（`Class_Slope`）

| 对象 | 加速 | 减速/反向 |
|---|---|---|
| Vx | 0.010 m/s per 2ms（≈5 m/s²） | 0.020 |
| Vy | 0.010 | 0.020 |
| Wz | 0.08 rad/s per 2ms | 0.08 |

- 反向段加速度是正向的 2 倍，用来缩短换向过零时间（实测过零延迟 0.78s → 0.27s）。
- 目标速度上限不是写死的：`Velocity_X/Y_Max` 随功率预算线性缩放（`CHASSIS_TARGET_V_50W=1.3`、`CHASSIS_TARGET_V_MAX=3.0`、`CHASSIS_TARGET_V_P_FULL=200`）。

### 6.2 速度估计（`Chassis_Speed_Estimate()`）

1. 每轮：轮速 `ω` → 线速度 `v_i = ω × 滚动符号 × 轮半径`。
2. 建正解方程 `v_i = Vx·sinα + Vy·cosα + ω·(y_i·sinα − x_i·cosα)`；**ω 列除以特征长度 `SPEED_EST_OMEGA_LEN=0.30m` 归一化**，否则会被λ过度压制导致旋转跟随失效。
3. 打滑降权：轮速与轮面投影速度差超过 0.05 m/s 起线性降权，0.15 m/s 权重归零；权重和小于 0.5 时回退全 1。
4. 解 `(AᵀA + λI)x = Aᵀb`，`FORCE_ALLOC_DAMP_LAMBDA = 0.39`，解出的 ω 再乘回 0.30 反归一化。
5. 静止判定：三轮线速全部 < `CHASSIS_STILL_WHEEL_V=0.03` 并持续 100ms（50 期）→ `Chassis_Still=1`；用于陀螺零偏学习、偏航环冻结、LADRC 冻结。
6. 反馈源：
   - `CHASSIS_BYPASS_KALMAN=1` → 直接用里程计结果。
   - `CHASSIS_WZ_GYRO=1` → `Now_Omega = (gyro_yaw − 在线零偏) × 0.9778`；IMU 掉线回退里程计；里程计原值保留在 `Now_Omega_Odometry`（`dbg_ext[31]`）。
   - 关闭旁路时才走卡尔曼（6 状态：Vx, Vy, ax, ay, w, 陀螺漂移）。
7. 航向积分 `Chassis_Yaw_Angle += Now_Omega × 0.002`（**不卷绕**），供航向保持使用。

> 为什么偏航反馈必须用陀螺：三轮原地搓地时里程计 `wz` 会系统性低估 0.3~1.1 rad/s，是"实际比指令快 20%"的根因；换陀螺后稳态偏差降到约 2%。

### 6.3 三环控制（`CHASSIS_LOOP_LADRC=1` → 全部 LADRC）

| 环 | 类型 | b0 | wo | wc | 输出限幅 | z2 限幅 | dt |
|---|---|---|---|---|---|---|---|
| Vx | 一阶 LADRC | 0.02773 | 25 | **10** | 170 N | 4.0 m/s² | 2ms |
| Vy | 一阶 LADRC | 0.02773 | 15 | **9** | 170 N | 4.0 m/s² | 2ms |
| Wz | 一阶 LADRC | 0.40 | 42 | **3.72** | 49 N·m | 20 rad/s² | 2ms |

**静止冻结逻辑（三条环都有，必须保留）**

- Vx：`|斜坡目标+摆振注入| < 0.05` 且 `|实测| < 0.08`，连续 30 期（60ms）才 `Reset()`，输出强制 0。
  - 60ms 保持延迟是为了防止换向过零瞬间误复位造成"力断档"。
- Vy：同上。
- Wz：额外要求 `Chassis_Still`，否则**直行时 wz 目标与实测都接近 0，会把整环复位掉**（历史 bug）。

**PID 回退参数（`CHASSIS_LOOP_LADRC=0` 时使用）**：Vx/Vy 为 `Kp=75, Ki=60, Kd=0`，输出 170N；Wz 为 `Kp=30, Ki=0`，输出 49N·m。

> `b0` 是"控制量→加速度"的斜率，滚阻/坡度等加性扰动归 `z2`，**不要往 b0 里塞**。实测链路等效 b0 是 0.0236（含执行链效率 η≈0.70），代码保留 0.02773 是有意为之，改动前先读第 9 节。

### 6.4 重力前馈（`CHASSIS_GRAVITY_FF=1`）

```
roll_rad  = IMU_Roll  − (-1.27°)
pitch_rad = IMU_Pitch − (-3.19°)
ff_y = -m·g·sin(roll_rad)      // 前后
ff_x = -m·g·sin(pitch_rad)     // 左右
force_x += ff_x; force_y += ff_y
```

- 坡度工况实测：14.7° 坡下前馈 90N，与理论 89.8N 误差 0.2%；坡上松杆 10s 不溜坡不爬升。
- **平地静止时前馈必须接近 0**，否则说明 IMU 零偏标定错了。
- 观测量：`dbg_ff_x/dbg_ff_y`，`dbg_ext[29][30]` 为解算 Roll/Pitch。

### 6.5 力/力矩限幅随功率预算缩放（**工作区未提交改动**）

固定 170N 会让力分配器长期贴摩擦圆、扭曲合力方向，实际执行又只剩约 1/3。改为按机械功率 `P≈F·v` 反推可落地需求：

```c
p_budget = Power_Management.Max_Power > 0 ? Max_Power : 50W
v_cap_lpf / w_cap_lpf   // 实测速度的一阶低通，系数 0.02（≈0.1s）
f_cap = clamp(p_budget / max(v_cap_lpf, 0.40), 40, 170)     // N
t_cap = clamp(p_budget / max(w_cap_lpf, 0.50), 12, 49)      // N·m
force_x/y、torque_omega 各自按 f_cap / t_cap 钳位
```

- 参数宏：`CHASSIS_FORCE_CAP_MAX/MIN`、`CHASSIS_TORQUE_CAP_MAX/MIN`、`CHASSIS_CAP_V_FLOOR/W_FLOOR`、`CHASSIS_CAP_LPF`。
- 50W 下的实际效果：静止起步（`v_cap≈0`）力上限 ≈ 125N；车速到 1.25 m/s 以上才被压到 40N 下限。相当于把"低速可用力"和"高速可用力"分开了。
- 接手第一件事：确认这版改动是否需要保留，并单独做一次落地验收（重点看静止起步是否变肉、高速小杆量是否发飘）。

### 6.6 转位削力（舵向没转正前按比例收力）

1. 逐轮算舵向误差 δ = |目标方向 − 当前角|（短路径，>90° 取 π−δ）。
2. 取三轮最大误差 `steer_emax`：
   - `δ < E0(0.25)` → 全力；
   - `δ > E1(0.60)` → 最小力比例 `steer_smin`；
   - 中间线性插值。
3. `steer_smin` 随"近期车速"自适应：
   - 参考速度 `v_ref = min(指令速度, max(实测速度, 速度包络))`；
   - 包络以 1 m/s² 释放；
   - 0.20 m/s 以下保持 **0.10**，0.60 m/s 以上升到 **0.45**。
   - 目的：静止/原地转位保留 0.10 防甩尾；行进中换向不再出现"力被砍到 0.5 以下"的拖沓感。
4. 力比例变化率限制：上升 50/s、下降 30/s，不允许单周期跳变。

> 参数 E1/SMIN 曾被放宽（0.80/0.30）验证过，**会引发舵向稳态抖动与力纹波放大，已回滚，禁止再改**。

### 6.7 力分配（3×3 阻尼最小二乘 + 摩擦圆重分配）

1. 构造 `[Fx, Fy, τ]ᵀ = M · [f0,f1,f2]ᵀ`，`M` 的行：`sinα`、`cosα`、`(y·sinα − x·cosα)/L`（**力矩行同样除以 0.30 归一化**，否则横摆力矩实现率只有 26.6%）。
2. `G = M·Mᵀ + λI`，`λ = 0.39`，解 `Gz = F`，`f = Mᵀz`。
3. 摩擦圆钳位 + 重分配（最多 2 轮迭代）：
   - `f_lim[i] = μ_i · N_i`，`N_i` = 静载 × cos(坡) ∓ 坡道载荷转移（转移仅 `CHASSIS_SLOPE_LOAD_SHIFT=1` 时启用，当前关闭）。
   - 超限轮钉在圆上，计算剩余需求，在自由轮上重新最小二乘。
   - 仍越限则强行钳位，残差由外环吸收。
4. 可选叠加（当前宏状态）：侧向预算 `CHASSIS_FRICTION_CIRCLE_LAT=0`（关）、牵引力控制 `CHASSIS_TC=1`（开，滑磨超阈值按比例收缩摩擦圆）、IMU 打滑守卫收缩（`CHASSIS_IMU_STALL_GUARD=0`）。
5. 观测：`dbg_f_lim[]`（圆上限）、`dbg_f_cmd[]`（钳位后输出），两者贴住即表示摩擦圆饱和。

### 6.8 扭矩落地（逐轮）

```
drive_tq = f[i] × 轮半径 × 滚动符号
if (该轮 |ω| 比三轮中位数大 3.0 rad/s 且同向)  drive_tq = 0        // 单轮飞转切断
tq += 0.02 × (目标轮速 − 实测轮速)                                  // 速度误差回拉/制动
if (!CHASSIS_DISABLE_FEEDFORWARD && |目标轮速|>1.0) tq ±= 滚阻前馈  // 当前为 1 → 关闭
tq 斜率限幅 ±2.0 N·m per 2ms
以 TORQUE 模式下发 C620
```

> ⚠️ `CHASSIS_DISABLE_FEEDFORWARD` 的**头文件注释写的是"禁用防超速阻尼与滚阻前馈"，但实现只关掉了滚阻前馈**，超速切断与速度误差回拉始终生效。以代码为准。

### 6.9 舵向控制

**0 组（前轮）：DM2325 + 外磁编，代码内双环，只下发扭矩**

- 控制方式固定 `MIT_POSITION`、`k_p=k_d=0`，父类不做任何内置 PID，只负责打包发送扭矩。**禁止切到 DM 自身的 OMEGA 模式**（会与反馈 ID 冲突）。
- 角度反馈：MA600 磁编（`Zero_Offset_Radian`），零点 0.83 rad。
- 角度环：`Kp=20, Ki=0.2, 输出限幅 6`，输出是**目标输出轴速度**。
- 目标速度斜率限幅 `STEER_DM_OMEGA_SLEW=0.10 rad/s per 2ms`，抑制大误差/180° 翻转过冲。
- 速度环：`Kp=0.64, Ki=0.50, 积分限幅 1.5 N·m, 输出限幅 5 N·m, 死区 0.15 rad/s`。
- 速度反馈：`ω_out = -DM回传速度 × (25/17.75)` 再 20Hz 一阶低通（`0.20` 系数）。
  - DM 已拆内置减速箱、用外置 17.75:1；DM 回传速度已除内置 25，需乘 1.408 换算到输出轴系。
- 静摩擦前馈：误差 > 0.05 rad 投入 `±1.5 N·m`，< 0.01 rad 撤除（带方向滞回），且仅在 `|ω|<0.3` 时施加。
- 堵转保护：误差 > 0.06 且 `|ω|<0.30` 连续 500 期（1s）→ 扭矩 × 0.25 卸力；轴在动时按 -2/期 缓慢退计时。
- 另行限制输出扭矩斜率 `0.5 N·m per 2ms`。

**1/2 组（后轮）：C620 + MA600，`AGV_MODE`**

- 角度环 `Kp=28, Ki=3`（Ki 用来顶破减速箱静摩擦）。
- 速度内环 `Kp=1000`（角度环输出当速度目标）。
- 统一入口（crt_chassis.h 中按索引分流）：`Steer_Set_Method / Steer_Get_Angle / Steer_Set_Target / Steer_TIM_PID / Steer_Disable / ...` 内部按 `i==0` 分流到 DM2325 或 C620，新增逻辑**走这些入口**，不要直接写 `Motor_Steer[i]`。

**逆解与方向处理（`Stree_Angle_Resolution()`）**

- `Wheel_Vx = Vx + Wz·y_i`，`Wheel_Vy = Vy − Wz·x_i`；目标角 `atan2(Wheel_Vx, Wheel_Vy)`。
- 低速（`Wheel_Speed<0.15`）沿用 `Last_Dir`，避免"实测角/atan2"来回切换导致目标轮速每秒翻转。
- 180° 翻转带 0.20 rad 滞回，翻转时轮速取反。
- 松杆时冻结松杆瞬间的舵向角，沿轮面刹停。
- 舵向输出再叠 3000/2ms 的变化率限幅。

### 6.10 四个状态机

| 状态机 | 宏 | 状态 | 说明 |
|---|---|---|---|
| `Class_FSM_Chassis_Yaw_Hold` | 常开 | IDLE ↔ HOLD | 直行航向保持。判定条件：底盘使能 + 无转向指令（wz_cmd 绝对值 < 0.05）+ 平移指令模 > 0.20 m/s。保持态冻结航向基准，输出 `wz = Kp(7.0)×(基准−当前)`，限幅 0.8 rad/s，死区 0.008 rad，变化率 0.03/2ms。非保持态基准持续跟随当前航向（否则起步甩尾会被锁成目标） |
| `Class_FSM_Chassis_Lock_Brake` | `CHASSIS_LOCK_BRAKE_FSM=1` | NORMAL → FREEZE → SETTLE_WAIT → LOCKED | 静止自锁：松杆（三轴目标 < 0.05）→ 冻结舵向沿轮面刹停 → 停稳后等 500ms → 三舵轮转 Y 形自锁角（0 / +120° / -120°）并清轮速。拨杆即退出 |
| `Class_FSM_Chassis_Wiggle` | `CHASSIS_WIGGLE_BREAKAWAY=0` | IDLE → ACTIVE → COOLDOWN | 坡道堵转破锚：需求贴圆 + 三轮停转 + 车未动 + 有驱动意图持续 300ms → 注入 0.5Hz、±4 m/s 的 X 向方波强制转位，破锚或 3s 超时退出。**当前关闭** |
| `Class_FSM_Chassis_Stall_Guard` | `CHASSIS_IMU_STALL_GUARD=0` | IDLE → ACTIVE → COOLDOWN | IMU 打滑守卫：加速度去重力 + 漏积分估车速，判定"轮在转车没动"后收缩空转轮摩擦圆并清速度环积分。**当前关闭**，且其去重力公式符号与实测"左倾为正"相反，开启前必须先修符号 |

### 6.11 功率与超电（`POWER_LIMIT_JH`）

- `Supercap.Init(&hfdcan1, 50W)`，策略 `Fixed`，`Max_Power_test = 50W`，每 2ms 下发一次。
- 每帧控制读回 `Supercap.Get_Chassis_Device_LimitPower()`，≤0 时回退 50W，写入 `Power_Management.Max_Power`。
- `Power_Limit.Power_Task()` 按电机模型算理论功率并等比收缩行进轮电流（`k1=0.015`、`k2=500`、`k3=2.3/3.0`）。
- **只对行进轮限功率，舵向不参与**。
- 实测：模型侧峰值 91.98W 被压到正好 50W，超电实测峰值 53.9W（约 4.5% 瞬态超调，来自模型前馈与超电闭环的延迟）。
- 慢速实测外环修正已评估为**无效并删除**（平均功率只有 18~39W，永远触发不到 50W 修正），现在只有模型侧内环。

### 6.12 安全与失能门控

| 机制 | 位置 | 行为 |
|---|---|---|
| 底盘失能 | `Stree_Angle_Resolution()` 入口 + `Force_Speed_Resolution()` | 三轮开环 0 输出，舵向开环 0 输出（DM 不下发失能帧，只补发 0 扭矩，避免舵向松开）、清所有积分、复位 LADRC |
| 磁编离线 | `Stree_Angle_Resolution()` | 任一路 MA600 离线 → 蜂鸣 + 所有电机 0 输出 + 撤前馈 |
| DR16 离线 | `TIM_Alive_Protect_PeriodElapsedCallback()` | 清目标 + 底盘 `DISABLE` |
| 单轮飞转 | 扭矩落地 | 比中位轮快 3 rad/s 且同向 → 该轮扭矩置 0 |
| 舵向堵转 | `TIM_PID_PeriodElapsedCallback()` | 1s 后扭矩 ×0.25 |
| CAN Bus-Off | `drv_can.cpp` | 恢复期间不发控制帧（不积压过期目标），100ms 轮询重试，未开 ABOM |

---

## 7. 宏开关总表

`crt_chassis.h` 顶部，1=启用 / 0=关闭。

| 宏 | 当前 | 作用 | 备注 |
|---|---|---|---|
| `CHASSIS_WHEEL_CMD_MUTE` | 0 | 行进轮输出恒 0，只调舵向 | 调舵向参数时置 1 |
| `CHASSIS_BYPASS_KALMAN` | **1** | 1=轮式里程计，0=卡尔曼融合 | 卡尔曼参数仍在，切换前需重标 Q/R |
| `CHASSIS_GRAVITY_FF` | **1** | IMU 姿态重力前馈 | 零偏已标定 |
| `CHASSIS_SLOPE_LOAD_SHIFT` | 0 | 坡道法向载荷重分配 | 关闭时按平地处理 |
| `CHASSIS_POWER_TRACE` | 0 | 功率插桩 `jt_pow_buf`（8×6000） | 触发条件：目标 Vx 绝对值 > 0.2 |
| `CHASSIS_VOFA_TEST` | **1** | UART7 JustFloat 波形 | 36 通道，注意带宽 |
| `CHASSIS_DBG_EXPORT` | **1** | `dbg_ext[39]` SWD 快照 | 配合 openocd_sample.py |
| `CHASSIS_WIGGLE_BREAKAWAY` | 0 | 坡道堵转破锚摆振 | 未标定，保持关闭 |
| `CHASSIS_IMU_STALL_GUARD` | 0 | IMU 打滑守卫 | 符号有误，开启前先修 |
| `CHASSIS_LOCK_BRAKE_FSM` | **1** | 静止 Y 形自锁 | 停车时会自动摆成 Y 形，属正常 |
| `CHASSIS_DISABLE_FEEDFORWARD` | 1 | 关滚阻前馈（见 6.8 的注释不一致） | 超速切断/阻尼仍生效 |
| `CHASSIS_WHEEL_NOTCH` | 0 | 轮速 29Hz 陷波 | 新底盘未扫频，且陷波收益不确定 |
| `CHASSIS_TC` | **1** | 牵引力控制（打滑收缩摩擦圆） | 阈值已抬到轮速噪声之上 |
| `CHASSIS_FRICTION_CIRCLE_LAT` | 0 | 转位摩擦圆侧向预算 | |
| `CHASSIS_LOOP_LADRC` | **1** | 1=三环 LADRC，0=PID | 单宏统管三环 |
| `CHASSIS_WZ_GYRO` | **1** | 1=陀螺 yaw，0=里程计 | IMU 掉线自动回退 |
| `CHASSIS_GYRO_YAW_SCALE` | 0.9778 | 陀螺 yaw 刻度 | 实测刻度仅差 2% |
| `CHASSIS_B0_CALIB` | 0 | b0 开环标定（OZONE Trigger） | 需落地直行，慎用 |

`config.h` 关键项：`#define CHASSIS`（不是 GIMBAL）、`#define AGV`（舵轮底盘，决定 6 电机功率模型与电机 ID 分组）、`#define POWER_LIMIT_JH`、`#define DEBUG`。

---

## 8. 调试与观测手段

### 8.1 VOFA+（UART7，921600，2ms 一帧）

`CHASSIS_VOFA_TEST=1` 时 36 通道（`CHASSIS_LOOP_LADRC=0` 时 33 通道）。通道定义写在 `crt_chassis.cpp` 文件头，摘要：

| 通道 | 内容 |
|---|---|
| 0 | 时间 s |
| 1~2 | 目标 / 实际 Vx |
| 3~4 | 目标 / 实际 Vy |
| 5~6 | 目标 / 实际 Omega |
| 7~9 | 三轮舵向角 rad |
| 10~12 | 三轮轮轴角速度 rad/s |
| 13~15 | 力分配需求 N（限功率前） |
| 16 | 行进轮理论功率和 W |
| 17 | 功率收缩系数 |
| 18~20 | 限制后轮端力 N |
| 21 | 超电实测功率 W |
| 22~24 | 转子扭矩反馈 N·m |
| 25~26 | 摆振状态 / 注入量 |
| 27~32 | 守卫状态 / 速度估计 / 逐轮收缩 |
| 33~35 | LADRC 输出力 / z1 / z2（仅 LADRC 开启） |

### 8.2 SWD 快照 `dbg_ext[39]`

通道表见 `crt_chassis.cpp` 文件头，常用：

| 索引 | 内容 |
|---|---|
| 0~1 | Vy 环输出力 / 横摆力矩 |
| 2~4 | 原始目标 Vx/Vy/Wz（斜坡前） |
| 5~7 | 舵向目标角 |
| 8~10 | 目标轮速 |
| 12~13 | 前舵扭矩指令 / 反馈 |
| 16~17 | 左后 / 右后舵向输出 |
| 18~20 | 前舵编码器角 / DM 裸测速 / 磁编测速 |
| 29~30 | 解算 Roll / Pitch |
| 31 | 里程计偏航角速度（对比陀螺） |
| 32 | 整车静止标志（直行时应为 0，否则偏航环被冻结） |
| 33~35 | 陀螺积分航向 / 生效 wz 目标 / 航向保持态 |
| 36 | 陀螺 yaw 零偏 |
| 37~38 | 转位削力系数 / 三轮最大舵向误差 |

### 8.3 构建与烧录

```powershell
# 编译 + 烧录（Keil AC6 → OpenOCD + CMSIS-DAP，默认 1000kHz）
.\Tools\build_flash.ps1
# 只编译 / 只烧录
.\Tools\build_flash.ps1 -BuildOnly
.\Tools\build_flash.ps1 -FlashOnly
```

- **不要用根目录 GNU Makefile 构建**。
- 无线 CMSIS-DAP 在 8000/4000kHz 下易读超时，默认 1000kHz 稳定。
- 产物在 `MDK-ARM/output/`（已 gitignore，仅本机保留）。

### 8.4 运行时采样

```powershell
python Tools/openocd_sample.py --speed 1000
```

- 通过 OpenOCD TCL 口直接读 RAM，**不 halt CPU、不占串口、不打断 2ms 环**。
- 符号地址自动从 `ZLLC_2027.map` 解析（历史版本硬编码地址曾因新增成员变量错位，已修）。
- 输出 CSV 含时间戳，可直接进 Excel / Python / VOFA+。
- 采样是否正常的基准变量：`RTOS_Memory.sample_count` 与 `RTOS_Memory.timestamp_ms` 持续递增。

### 8.5 Ozone / J-Link

- 用 `FreeRTOSPlugin_Cortex-M`，**不要用 CM4 版本**（会卡死）。
- FreeRTOS Tasks 窗口是停机快照，运行时不刷新；运行时看变量用 Sampling。
- Keil 与 Ozone 不能同时占用同一个 J-Link。

---

## 9. 已定稿参数清单（不要随意改）

| 参数 | 定稿值 | 为什么不能动 |
|---|---|---|
| 前舵速度环 `Kp` | 0.64 | U 形曲线谷底（0.50 抖动 1.29/0.44，0.64 → 1.13/0.37，0.80 → 1.72/1.19），加大到约 1.0 即触发极限环自激 |
| 前舵速度反馈滤波 | 一阶 20Hz（系数 0.20） | 二阶 Butterworth 20Hz 实测会引发约 10.5Hz 自持极限环 |
| 前舵角度环 `Kp` / 目标速度斜率 | 20 / 0.10 rad·s⁻¹ per 2ms | 无斜率限幅时大误差会把目标速度打满导致过冲 |
| 前舵速度环 `Ki` / 积分限幅 / 输出限幅 | 0.50 / 1.5 N·m / 5 N·m | 5 N·m 是物理瓶颈（落地静止搓胎阻力约 2.9 N·m），继续加大只增加发热 |
| LADRC Vx `wc` | 10 | 扫参拐点，12 时跟随误差与力纹波退化 |
| LADRC Vy `wc` | 9 | 同上，11 退化 |
| LADRC Wz `wc` / `b0` | 3.72 / 0.40 | 环路增益 `wc/b0 ≈ 28` 是手感甜点；把 b0 改 0.28（增益 50）会让同转速扭矩纹波从 2.1 涨到 8.3 N·m。**改 b0 与改 wc 等价，不要同时动** |
| Wz 环路 `b0` 的估计方式 | 不做扭矩-角加速度回归 | 该回归 R² 仅 0.337，据此改 b0 已验证会 4 倍放大纹波 |
| 力分配 `λ` | 0.39 | 与旧车一致的 Fx↔Wz 耦合；λ 扫参对反转偏置无净收益 |
| 转位削力 `E0/E1/SMIN` | 0.25 / 0.60 / 0.10 | 放宽到 0.80/0.30 会引发舵向稳态抖动与力纹波放大，已回滚 |
| 斜坡反向加速度 | 0.020 | 换向过零延迟已优化到 0.27s，回到 0.010 会退到 0.78s |
| 舵向零点 | 0.83 / -2.17 / 2.17 rad | 机械零位，换件必重标 |
| 旋转中心 | 前舵轴线后 214mm | 正解/逆解/力分配共用，改动需全链重新验收 |

> 教训（来自实际调试）：**滤波/增益类改动的离线简化模型只能判断方向趋势，数值预测不可信**——降 Kp、加 Kp 的实测效果都曾与离线预测相反，最终参数必须实测。任何代码改动都应先生成离线验证脚本跑通，再上板。

---

## 10. 已知问题、风险与待办

### 10.1 已确认的物理/结构瓶颈

1. **前舵偶发 290ms 级卡死**：落地静止工况搓胎阻力约 2.9 N·m，叠加 5 N·m 扭矩限幅，纯调参已无优化空间，需要从机械侧（舵轴摩擦、轮胎压紧力）排查。
2. **反转方向扭矩纹波约为正转的 2.6 倍**，反转稳态落地率只有正转的 35%，维持相同转速需要 2 倍指令扭矩。判定为车体存在持续反向偏置阻力/偏心，**不是控制参数问题**，λ 扫参无收益。需单轮架空测试定位具体故障源。
3. **低速短段直行可能随机偏航**：舵向目标角可能因 `Last_Dir` 锁存停在非零斜位，轮胎侧偏产生持续偏航。与航向保持增益无关，需单独修正 `Last_Dir` 收敛逻辑。正常匀速直行已能做到每米偏角 0.5~0.8°。

### 10.2 代码层面的已知缺口

| 问题 | 影响 | 建议 |
|---|---|---|
| 磁编离线时 `Force_Speed_Resolution()` 仍会以 TORQUE 模式给行进轮出力 | `Stree_Angle_Resolution()` 里清 0 后，紧接着力控又把它设成 TORQUE，存在"以为停了其实还有力"的风险 | 在力控入口加磁编离线短路，或把门控提到更外层 |
| 控制任务无超时降级 | 单次超 2ms 只计数 deadline miss，不会自动降频/停机 | 视需要加保护 |
| 卡尔曼链未使用 | `CHASSIS_BYPASS_KALMAN=1`，卡尔曼参数是旧标定 | 不要直接切 0，需重新标 Q/R |
| 陷波器未使用 | 新底盘未扫频，且 C620 霍尔测速是宽带量化噪声、谐振峰不稳定 | 建议继续跳过 |
| `CHASSIS_IMU_STALL_GUARD` 去重力符号反 | 左倾为正的坐标系下 `sg_a_lat` 符号错 | 开启前先改符号并验证 |
| `CHASSIS_DISABLE_FEEDFORWARD` 注释与实现不一致 | 容易误判哪些保护还在生效 | 以 6.8 的描述为准 |
| `drv_can.cpp` 中 `0x200/0x1FF` 注释写反 | 误导 | 以 3.2 节表格为准 |
| `H7_Offset_X/Y` 为新底盘未重标值 | IMU 离心补偿不准，影响加速度量测 | 自转回归法在本车不收敛（振动淹没离心信号），建议放弃加速度量测、X/Y 只用轮速反馈；若要用，先在低 ω 门控下使用 |

### 10.3 硬件侧的坑（踩过，务必记住）

1. **CAN1 Bus-Off 99% 是物理层问题**，不是固件问题。典型特征：`TEC=248`、每秒 BusOff 计数 +10、只能零星收到几帧。
   - 已确认 `0x208`（1 组/左后舵向 C620）或其线束是**已知故障源**，单独接入即触发 Bus-Off，修复前不要接回总线。
   - 排查必须"一次只接一个节点、接入后立刻读状态"，同时接多个无法定位。
   - 被故障节点锁死后，**必须整车彻底断电 10s 以上**才能清除。
2. **Bus-Off 期间没有轮速反馈，速度环积分会持续累积，总线恢复瞬间输出满扭矩 → 轮子疯转**。出现该现象立刻断电，先查总线，不要先去调功率参数。
3. **超电接入前必须先确认 CAN1 链路正常**：CANH/CANL 是否接反、线束是否退针、终端电阻、共地。建议先用 50W 固定限功率、拔掉超电跑通底盘，再接超电。
4. **DR16 接收机 LED 常亮但固件显示离线**：先查信号线是否在 PD2、接线方向、共地，而不是改串口配置。

---

## 11. 上电与验收流程

**第一次接手 / 每次上电**

1. **架车**（轮子离地），确认急停/断电手段就位。
2. 上电，看蜂鸣与串口日志；确认三路磁编在线（否则会蜂鸣且全停）。
3. 遥控器左拨杆向下 = **失能**：确认舵向不抖、不嗡鸣（DM 在失能时只发 0 扭矩帧，若持续嗡鸣说明有分支提前 return 没撤前馈）。
4. 左拨杆中部 = 手动：右摇杆慢慢打，确认三个舵向都能跟随、无自激。
5. 左拨杆上部 = 小陀螺：确认能原地旋转，观察扭矩是否长期贴 49 N·m（贴限幅属正常，`Spin_Omega=10 rad/s` 会打满）。
6. **落地**，低速小杆量直行 → 观察是否直线、有无蛇形。
7. 低速横移 → 观察换向过零是否干脆（目标 0.27s 量级）。
8. 通过 VOFA / `dbg_ext` 抽查：`dbg_ext[32]` 直行时应为 0（静止标志误置会把偏航环冻结）、`dbg_ext[31]` 里程计 wz 应与 `dbg_ext[25]` 陀螺接近。

**验收指标（当前基线）**

| 指标 | 基线 |
|---|---|
| 直行每米偏角 | 0.5~0.8° |
| 50W 下横移换向过零延迟 | 0.27s |
| 反向到 90% 稳态时间 | 1.26s |
| 力落地率 | 93%+ |
| 满杆正转稳态偏差（陀螺反馈） | ≈2% |
| 前舵中位跟踪误差 | 0.028 rad（与后舵齐平） |

---

## 12. 故障排查速查表

| 现象 | 优先排查 |
|---|---|
| 底盘完全不动、蜂鸣 | 磁编离线（`0xD1/0xD2/0xD4`）、DR16 离线 |
| 底盘被自动失能 | DR16 收到全 0 帧（PD2 接线/共地） |
| 轮子疯转 | CAN1 Bus-Off 后积分饱和；先断电查总线 |
| 底盘间歇无响应 + Bus-Off 计数上涨 | 物理层；按 10.3 单节点隔离（先怀疑 `0x208`） |
| 前舵持续嗡鸣（失能状态） | DM 控制帧"调用即发送"特性；检查是否有分支提前 return 没撤前馈/没清扭矩 |
| 前舵抖动 / 高频振荡 | 速度环 Kp 过大、反馈滤波阶数过高（二阶 20Hz 已否决）、静摩擦前馈阈值抖振 |
| 前舵回正慢、残差 1~1.5° | 速度环死区（当前 0.15 rad/s）吃掉小误差 P 项；可下调但要重新验收抖动 |
| 直行持续向一侧偏 | 舵向零点、`Wheel_Roll_Sign`、航向保持是否在 HOLD（`dbg_ext[35]`）、`Chassis_Still` 是否误 1 |
| 横移/直行"肉"、力上不去 | 功率限 50W（看 `dbg_ext[11]`、VOFA ch21）、转位削力系数（`dbg_ext[37]`）、摩擦圆饱和（`dbg_f_cmd` vs `dbg_f_lim`） |
| 小陀螺比指令快 20% | 偏航反馈是否回退到了里程计（IMU 掉线）——搓地时里程计低估 wz |
| 停车时三个轮子自动摆成 Y 形 | `CHASSIS_LOCK_BRAKE_FSM` 正常行为，拨杆即退出 |
| 只调舵向时轮子总跟着动 | `CHASSIS_WHEEL_CMD_MUTE` 置 1 |

---

## 13. 交接清单

**硬件**

- [ ] 车体 / 三个舵轮总成 / 前舵 DM2325 + 外置磁编（含 17.75:1 外置减速结构说明）
- [ ] 三个 MA600 磁编板（CAN ID `0xD1/0xD2/0xD4`）及线束
- [ ] 超电、C620、M3508、DM 调试上位机（达妙调参助手）、DR16/VT13 接收机
- [ ] 无线 CMSIS-DAP 调试器 + 备用线束
- [ ] 已知故障件：`0x208` 对应的 1 组舵向 C620（或其线束），**未修复前不得接回总线**

**软件 / 环境**

- [ ] Keil MDK + AC6 工具链（`E:\Keil5\UV4\UV4.exe`）、OpenOCD 0.12
- [ ] Python 环境（`Tools/openocd_sample.py`、标定脚本依赖）
- [ ] VOFA+ 工程配置（UART7，921600，JustFloat，36 通道）
- [ ] git 远程：`origin` = 个人仓库、`upstream` = 官方仓库；同步流程 `git pull --rebase upstream master`

**信息 / 约定**

- [ ] 参数定稿表（第 9 节）与此前所有实测依据（本文已浓缩；细粒度实验记录在项目记忆 `project_memory.md`）
- [ ] 已知问题与待办（第 10 节）：前舵卡死机械排查、反转偏置阻力定位、`Last_Dir` 收敛修正
- [ ] 未提交改动说明（6.5 的功率预算限幅），需与接手人确认是否保留 / 提交
- [ ] 安全约定：任何改动先离线验证再上板；改功率/超电相关必须先确认 CAN1 链路

---

## 附：本文与代码的对应关系

| 本文小节 | 主要代码位置 |
|---|---|
| 2 构型/几何 | `crt_chassis.h` 几何宏、`Init()` 中 `Wheel_Pos_*` 段 |
| 3 硬件映射 | `tsk_config_and_callback.cpp` 三个 CAN 回调、`Init()` 电机段 |
| 6.1 斜坡 | `Init()` 的 `Slope_*.Init` + `TIM_Calculate_PeriodElapsedCallback()` 开头 |
| 6.2 估计 | `Chassis_Speed_Estimate()` |
| 6.3 三环 | `Init()` PID/LADRC 段 + `Force_Speed_Resolution()` 开头 |
| 6.4 重力前馈 | `Force_Speed_Resolution()` 中 `CHASSIS_GRAVITY_FF` 段 |
| 6.5 功率限幅 | `Force_Speed_Resolution()` 中"力/力矩限幅与功率预算对齐"段（未提交） |
| 6.6 转位削力 | `Force_Speed_Resolution()` 第 2 段 |
| 6.7 力分配 | `Force_Speed_Resolution()` 第 3 段 |
| 6.8 扭矩落地 | `Force_Speed_Resolution()` 第 4 段 |
| 6.9 舵向 | `Stree_Angle_Resolution()` + `Class_Chassis_Steer_DM2325::TIM_PID_PeriodElapsedCallback()` |
| 6.10 状态机 | 四个 `Class_FSM_Chassis_*` 实现 |
| 6.11 功率/超电 | `Init()` 超电段、`TIM_Calculate_PeriodElapsedCallback()` 内 `POWER_LIMIT_JH` 段 |
| 8 调试 | `crt_chassis.cpp` 文件头通道表、`Tools/build_flash.ps1`、`Tools/openocd_sample.py` |
