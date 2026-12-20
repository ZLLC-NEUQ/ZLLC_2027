# ZLLC 2027 工程总结（问答整理版）

> 本文由项目问答记录整理，覆盖性能统计、任务调度、IMU/EKF、TCM、内存管理、IPC、Cache、DMA、故障恢复与验证体系。
> 对应代码为 27 赛季定稿版本，默认构建配置为 `CHASSIS`、`EKF_USE_TCM=1`、`PERFORMANCE_TEST_ENABLE=1`。

---

## 目录

1. [平台速览](#1-平台速览)
2. [性能统计模块 dvc_performance](#2-性能统计模块-dvc_performance)
3. [任务与周期](#3-任务与周期)
4. [IMU 与 EKF 解算](#4-imu-与-ekf-解算)
5. [TCM：为什么把 EKF 搬进紧耦合存储](#5-tcm为什么把-ekf-搬进紧耦合存储)
6. [内存管理](#6-内存管理)
7. [IPC 与任务间同步](#7-ipc-与任务间同步)
8. [Cache 的作用与取舍](#8-cache-的作用与取舍)
9. [中断、临界区与 DMA](#9-中断临界区与-dma)
10. [可靠性与故障恢复](#10-可靠性与故障恢复)
11. [验证体系](#11-验证体系)
12. [关键设计决策速查（答辩版）](#12-关键设计决策速查答辩版)
13. [已知缺口与改进清单](#13-已知缺口与改进清单)
14. [文件索引](#14-文件索引)

---

## 1. 平台速览

### 1.1 芯片

`STM32H723VGTx`（LQFP100，Cortex-M7，1 MB Flash，-40~85℃），带双精度 FPU 与 DSP 指令，主频上限 550 MHz，本工程跑 **480 MHz**。

时钟树（`Core/Src/main.c` 的 `SystemClock_Config`）：

| 项 | 值 | 来源 |
|---|---|---|
| HSE | 24 MHz | `HSE_VALUE` |
| PLL | M=2, N=40, P=1 | 480 MHz VCO |
| SYSCLK | 480 MHz | PLLCLK |
| HCLK | 240 MHz | AHB /2 |
| PCLK1~4 | 120 MHz | APB /2 |
| 定时器时钟 | 240 MHz | 由 HCLK 直接供给 |
| Flash 等待周期 | 3 | `FLASH_LATENCY_3` |

### 1.2 存储分区（芯片物理容量）

| 区域 | 起始地址 | 容量 | 特性 |
|---|---|---|---|
| ITCM | `0x0000_0000` | 64 KB | 指令紧耦合，零等待，不经 Cache |
| DTCM | `0x2000_0000` | 128 KB | 数据紧耦合，零等待，**DMA1/DMA2 不可达** |
| AXI SRAM (D1) | `0x2400_0000` | 320 KB | 主 SRAM，DMA 可达 |
| SRAM1/2/3 (D2) | `0x3000_0000` / `0x4000` / `0x8000` | 各 16 KB | 低速域 |
| SRAM4 (D3) | `0x3800_0000` | 64 KB | 低功耗域，BDMA 可达 |
| Backup SRAM | `0x3880_0000` | 4 KB | VBAT 保持 |
| Flash | `0x0800_0000` | 1 MB | 单 bank |

SRAM 合计 564 KB（320 + 48 + 64 + 128 + 4），ITCM 64 KB 单列。

### 1.3 工程实际声明

| 来源 | 区域 | 声明 | 说明 |
|---|---|---|---|
| `STM32H723VGTx_FLASH.ld` | `RAM` | 128 KB | 比实际 320 KB 保守 |
| 同上 | `RAM_D2` / `RAM_D3` | 32 KB / 16 KB | 保守 |
| 同上 | `DTCMRAM` / `ITCMRAM` | 128 / 64 KB | 与芯片一致 |
| `MDK-ARM/ekf_tcm.sct` | `RW_IRAM2` | 320 KB | 与芯片一致 |

> GNU 与 Keil 两套布局不能混用；按 `.ld` 的 128 KB 做容量评估会低估可用空间。

---

## 2. 性能统计模块 dvc_performance

### 2.1 定位

可裁剪的耗时 / 频率 / RTOS 内存余量统计。不初始化、不复位 DWT，避免干扰 PID、EKF 等业务时基；业务时基仍由 `dvc_dwt` 提供。

### 2.2 原理

读 Cortex-M7 的 `DWT->CYCCNT`（32 位自由运行周期计数器）做差，按 `SystemCoreClock` 换算成微秒：

```
elapsed_us = (cycles) × (1e6 / cpu_clock_hz)
```

三个关键设计：

1. **采样点在调用处**：`PERF_START/STOP` 宏里直接读 CYCCNT，而不是在记录函数里读，避免把函数调用开销算进被测区间。
2. **屏障**：读之前 `__DSB(); __ISB();`，保证流水线中的指令真正执行完。
3. **无符号减法**天然处理单次回绕。

### 2.3 三类统计对象

| 结构体 | 语义 | 关键字段 |
|---|---|---|
| `Struct_Performance_Timing` | 一段代码的耗时 | `last/avg/min/max_us`、`sample_count`、`_total_cycles` |
| `Struct_Performance_Frequency` | 相邻事件的间隔与频率 | `last/avg/min/max_us`、`last/avg/min/max_hz`、`_last_cycle`、`_last_tick_ms` |
| `Struct_Performance_Memory` | RTOS 栈/堆余量 | 四个任务的 `stack_min_free_bytes`、`heap_free/min_free_bytes` |

实现要点：

- `Performance_Prepare`：`reset_requested`、样本饱和、主频变化三种情况整组清零，并记录 `icache_enabled` / `use_tcm` 供对照。
- `Performance_Record`：累加总周期，`avg = 总周期 / 样本数 × 每周期 us`；`count==1` 时初始化 min/max。
- `Performance_Event`：首帧只建立基准；`elapsed_ms >= wrap_ms`（480 MHz 约 8.947 s）时保守丢弃该间隔；`cycles==0` 也忽略。
- `Performance_MemoryPoll`：仅后台任务调用，首次立即采样，此后 1000 ms 至多一次；栈水位由内核维护的历史最低值换算成字节。

### 2.4 宏清单

| 宏 | 作用 | 关键约束 |
|---|---|---|
| `PERF_START(name)` | 准备对象 + 采样起始 CYCCNT | 多语句，**不能放在无花括号的 `if` 下** |
| `PERF_STOP(name)` | 取差值并记录 | `do{}while(0)`；同一作用域只能出现一次 |
| `PERF_EVENT(name)` | 记录一次事件时刻 | tick 只用于回绕判断 |
| `PERF_EVENT_AT(name, cycle)` | 用调用者提供的周期值记录 | 用于 ISR 先存戳、任务后处理 |
| `PERF_CONTROL_DEADLINE_MISSED()` | 控制任务错过截止期计数 | 纯自增表达式 |
| `PERF_TASK_HANDLE_PTR(handle)` | 取句柄地址 | 关闭时展开为 `0`，使调用点在两种配置下都能编译 |
| `PERF_MEMORY_BIND(imu, control, background)` | 绑定三个基础任务 | 会清除 Alive 绑定 |
| `PERF_MEMORY_BIND_ALIVE(alive)` | 可选绑定在线检测任务 | 必须在三任务绑定之后 |
| `PERF_MEMORY_POLL()` | 低频采样栈/堆 | 仅后台任务调用 |

关闭 `PERFORMANCE_TEST_ENABLE` 后全部退化为 `((void)0)`，**参数不求值**——因此不能把必须执行的业务操作写进宏参数。

---

## 3. 任务与周期

### 3.1 两套 1 ms 时基

| 时基 | 来源 | 用途 |
|---|---|---|
| FreeRTOS tick | SysTick（`xPortSysTickHandler → SysTick_Handler`），`configTICK_RATE_HZ = 1000` | 调度、`xTaskGetTickCount()` |
| HAL tick | TIM6 中断调 `HAL_IncTick()`（`drv_tim.cpp`） | `HAL_GetTick()`、HAL 超时 |

两者独立但同为 1 ms。`configCPU_CLOCK_HZ = SystemCoreClock`。

### 3.2 四个任务

| 任务 | 周期 | 周期来源 | 优先级 | 栈 |
|---|---|---|---|---|
| `Task_100us_Fast`（IMU） | 1 ms | `vTaskDelayUntil` | 30 | 2 KB |
| `Task_1ms_Control` | 1 ms | `vTaskDelayUntil` | 27 | 4 KB |
| `Task_1ms_Alive` | 1 ms | `vTaskDelayUntil` | 25 | 2 KB |
| `Task_Background` | 50 ms + 执行时间 | `vTaskDelay`（相对延时） | 24 | 4 KB |

`configMAX_PRIORITIES = 32`，优先级取 `MAX-2 / -5 / -6(Timer) / -7 / -8`。

### 3.3 绝对延时 vs 相对延时

- `vTaskDelayUntil(&lastWake, period)`：按「上次唤醒点 + period」计算，**不累积漂移**（前提是单次执行 < period）。
- `vTaskDelay(50)`：实际周期 = 延时 + 执行时间，会漂移。后台任务故意用这种，因为它是 best-effort。

### 3.4 周期之下的分频

不额外建任务，统一在 1 ms 任务里用 tick 差值分频：

| 动作 | 周期 | 位置 |
|---|---|---|
| 底盘控制解算 | 2 ms（1 ms 任务内 `mod2`） | 控制任务 |
| 板间 CAN 打包 | 10 ms | 控制任务 |
| UI 快照发布 | 50 ms | 控制任务 |
| 模块在线扫描 | 50 ms | Alive 任务 |
| 超级电容 / DR16 / 裁判检查 | 150 / 350 / 1000 ms | 50 ms 扫描内再 3/7/20 分频 |
| 内存诊断 | 1000 ms | 后台任务 `Performance_MemoryPoll` |

### 3.5 超期检测

```c
if ((TickType_t)(xTaskGetTickCount() - lastWake) >= period)
    PERF_CONTROL_DEADLINE_MISSED();
```

只计数，不降级、不停机。`vTaskDelayUntil` 本身不做补帧：错过唤醒点就立即返回，该拍周期被拉长。

### 3.6 Alive 为什么是 1 ms

- **GIMBAL 构建**：存活状态机每拍调用，按 `elapsed_ms` 累加 1000 ms 超时，并检查 `UART_RecoveryPending`，需要 1 ms 级响应。
- **CHASSIS 构建（当前）**：1 ms 回调里只做 50 ms 门控，`elapsed_ms` 直接丢弃，**技术上可以改 50 ms**；保留 1 ms 是为了与 GIMBAL 共用任务体、并延续 TIM5 1 ms 中断的迁移语义。
- 代码用 `elapsed_ms` 而非假设周期，因此对周期变化在数值上健壮，1 ms 是延迟取舍而非正确性要求。

---

## 4. IMU 与 EKF 解算

### 4.1 数据流

```
BMI088(SPI2) → IMU 任务 1ms → 采样/温控 → QuaternionEKF(6/0/3)
   → 四元数 → 机体系/导航系变换 → 运动加速度低通 → Get_Angle
   → Export_Snapshot → xQueueOverwrite(深度 1) → 控制任务 Apply_Snapshot
```

### 4.2 实现要点

- 每拍用 `DWT_GetDeltaT` 取**实测 dt**，不是假设 1 ms。
- EKF 更新包在 `PERF_START/STOP(EKF_Timing)` 内单独计时。
- 状态：0–3 四元数，4–5 陀螺 X/Y 零偏；Z 轴零偏因绕轴不可观测，用常量 `yaw_offset` 代替。
- 初始化参数：`Q1=10, Q2=0.001, R=1e7, lambda=0.9996, lpf=0.05`。
- 卡方检验：残差小于阈值一半标记收敛；超阈值且已收敛则走自适应增益或跳过量测更新，连续失败累加 `ErrorCount`。
- 温控 PID 每 50 拍执行一次，TIM3_CH4 PWM 加热。
- 在线检测：Alive 任务比较相邻快照的加速度是否变化，判断 IMU 是否掉线。

### 4.3 快照解耦

- 生产者只写 `INS` / `QEKF_INS`，通过 `Export_Snapshot` 打包 `INS + sequence + timestamp_ms`；
- 队列深度 1，`xQueueOverwrite` 永远只保留最新完整样本；
- 控制任务每周期 `Apply_Snapshot` 一份副本，业务 getter 只读副本。

---

## 5. TCM：为什么把 EKF 搬进紧耦合存储

### 5.1 先澄清概念

TCM（ITCM/DTCM）本身就是 RAM。它与「普通内存」的区别是：**直连内核、零等待、不经 Cache**；而普通代码走 Flash + ART + I-Cache，普通数据走 AXI SRAM + 总线矩阵。

### 5.2 具体做法

由 `User/Congfig/Inc/config.h` 的 `EKF_USE_TCM`（默认 1）统一开关：

| 层 | 内容 |
|---|---|
| 代码段 | `EKF_ITCM_CODE` → `section(".itcm_ekf")`，贴在 `IMU_QuaternionEKF_Update`、`Kalman_Filter_*`、坐标变换上 |
| 数据段 | `EKF_DTCM_DATA` → `section(".bss.dtcm_ekf")`，只包住平铺的 `KalmanFilterTCMWorkspace_t` |
| 链接 | GCC `.ld`：`>ITCMRAM AT>FLASH`、`>DTCMRAM (NOLOAD)`；Keil `.sct`：`ER_EKF_ITCM` / `RW_EKF_DTCM` |
| 启动 | 使能 ITCMCR/DTCMCR → 拷 ITCM → 清 DTCM → 再跑 C 库初始化 |
| 矩阵实现 | 换成仓库自带的 `EKF_arm_mat_mult_f32` / `EKF_arm_mat_inverse_f32`，避免与 RTE 的 CMSIS-DSP 符号冲突 |
| 分配 | `Kalman_Filter_Init_TCM` 替代约 30 次 `malloc`，只接受一个 6/0/3 owner，其余回退原分配器 |

### 5.3 选择理由

1. **最坏执行时间可预测**：ITCM 零等待、无 I-Cache miss，`max_us` 能贴近 `avg_us`。
2. **数据零等待且无一致性问题**：DTCM 直连内核，DMA1/DMA2 不可达，纯 CPU 工作区不需要 Cache 维护。
3. **消除初始化期的堆依赖**：静态工作区大小在链接期确定，无碎片与分配失败路径。
4. **范围克制**：I-Cache 已开，普通代码无需搬迁；ITCM 只有 64 KB，只搬 EKF 回归路径。

### 5.4 限制

- TCM 函数里调用的 HAL/PID 仍在 Flash；
- 结构体里的指针不会带走所指数组，因此工作区必须平铺真实数组；
- 只支持一个 6/0/3 实例；
- DMA 不能访问 DTCM；
- 两套链接脚本需分别维护；
- 开启 D-Cache 前需重新评估。

---

## 6. 内存管理

### 6.1 四段式

| 阶段 | 机制 |
|---|---|
| 链接期 | `.ld` / `.sct` 划段定容，`map` 可查 |
| 启动期 | `Reset_Handler` 复制 `.itcm_ekf`、清零 `.bss.dtcm_ekf`，C 库初始化 `.data/.bss` |
| 运行期 | FreeRTOS `heap_4` 64 KB + C 库堆 |
| 专用区 | ITCM/DTCM 静态段，不走堆 |

### 6.2 启动顺序（GCC）

1. `ldr sp, =_estack`；
2. `SystemInit`；
3. 重设 `SCB->VTOR`（因为随后 ITCM 会占用 `0x0000_0000`）；
4. 使能 ITCMCR / DTCMCR；
5. 按 64 位字把 `.itcm_ekf` 从 Flash 拷到 ITCM；
6. 清零 `.bss.dtcm_ekf`；
7. 交给 `__main` 做标准初始化，进 `main` → `Task_Init` → `FreeRTOS_Start`。

### 6.3 两个堆

| 堆 | 大小 | 位置 | 服务对象 |
|---|---|---|---|
| FreeRTOS `heap_4` | 64 KB（`static ucHeap`） | AXI SRAM `.bss` | 任务栈/TCB、队列 |
| C 库堆 | MDK 24 KB / GCC 8 KB 起 | AXI SRAM | `malloc/new` |

注意 `user_malloc` 只有在 `_CMSIS_OS_H` 已定义时才等于 `pvPortMalloc`；`kalman_filter.cpp` 未包含 `cmsis_os.h`，所以底盘速度 KF 走的是 **`malloc`**。两个堆不能互相 free。

### 6.4 heap_4 预算（约）

| 项目 | 大小 |
|---|---|
| 四个任务栈 | 2+4+2+4 = 12 KB |
| Idle + Timer 任务栈 | 各 2 KB |
| 控制输入队列（128 × ~144 B） | ≈ 18 KB |
| IMU / UI 快照队列 | 几百字节 |
| TCB 等 | < 1 KB |

合计约 35~40 KB，余量看 `RTOS_Memory.heap_min_free_bytes`。控制队列是最大单项，改 `FREERTOS_UART_RX_MAX_LEN` 会按 128 倍放大。

### 6.5 栈

- MSP：MDK 32 KB / GCC 16 KB 起；
- 任务栈从 heap_4 分配，`xTaskCreate` 单位是 **word**；
- `configCHECK_FOR_STACK_OVERFLOW = 2`；溢出进 `vApplicationStackOverflowHook` 关中断死循环；
- 运行期由 `uxTaskGetStackHighWaterMark` 每 1000 ms 采样，历史最高用量 = 分配量 − 最小剩余。

---

## 7. IPC 与任务间同步

### 7.1 三条队列

| 队列 | 生产者 → 消费者 | 深度 | 满时策略 |
|---|---|---|---|
| `xQueue_Control_Rx` | CAN/UART/USB 中断 → 控制任务 | 128 | 丢帧 + 计数 |
| `xQueue_IMU_Snapshot` | IMU → 控制 | 1 | 覆盖最旧 |
| `xQueue_UI_Snapshot` | 控制 → 后台 | 1 | 覆盖最旧 |

共同点：**按值拷贝，消息体不含指针**；ISR 端一律非阻塞；消费者有 budget（每周期最多处理 64 条）。

### 7.2 没有队列的边：Alive → Control

- 优先级串行：Alive(25) < Control(27)，任务之间不会并发；
- 中断仍可能插入，因此 `Task1ms_Alive_Callback` 用 `taskENTER_CRITICAL()` 包住整个扫描；
- 该链只允许即时返回的操作，不允许 `HAL_Delay` 或等待队列/DMA。

### 7.3 临界区的三类用途

| 位置 | 保护对象 |
|---|---|
| `UART_Send_Data` / `UART_Recovery_Service` | HAL 句柄锁、UART/DMA 状态、恢复标志 |
| `Referee_DMA_Service` / `TryEnqueuePacket` | 环形队列 head/tail/count/busy |
| `Task1ms_Alive_Callback` | 共享业务状态（模式、PID 积分、在线标志） |

共同特征：只包「判断 + 启动」，不包传输；不阻塞；成对出现（必要时用 RAII）。

### 7.4 volatile 标志

`Rx_Restart_Pending` / `Tx_Restart_Pending` / 丢帧计数等由 ISR 置位、任务处理。`volatile` 只保证每次从内存读，不保证原子与内存序；能用是因为单字节/单字对齐访问且写者唯一。

### 7.5 单写者所有权

| 数据 | 唯一写者 | 读者 |
|---|---|---|
| `chariot` 业务状态 | 控制任务 | 控制任务 |
| `INS` / `QEKF_INS` | IMU 任务 | IMU 任务 |
| 控制侧 IMU 副本 | 控制任务 | 控制任务 getter |
| UI 字段 | 后台任务 | 后台任务 |
| CAN 发送缓冲 | 控制任务 | CAN 驱动（只读） |

### 7.6 为什么不用互斥量/信号量

- **单写者**让"抢资源"的前提不成立；
- **优先级**已完成任务级串行化；
- **ISR 不能阻塞**，与任务共享只能用临界区或 `FromISR` 接口；
- 互斥量会引入阻塞、优先级反转、死锁可能和额外上下文切换，而临界区不挂起任务、不会死锁、开销只有几个周期。

代价：临界区会连 SysTick 一起屏蔽，长度直接叠加到 tick 抖动和唤醒延迟，因此必须短。

### 7.7 已知例外

CAN 当前是**在 ISR 里直接解析并更新业务对象**（`HAL_FDCAN_RxFifo0Callback → Callback_Function`），`FreeRTOS_DispatchCAN` 整段被注释。因此不能声称"CAN 只入队"。

---

## 8. Cache 的作用与取舍

### 8.1 作用

Cache 是 CPU 与主存之间的高速副本，利用时间/空间局部性把大部分访问变成 1~2 周期命中；未命中时整行（32 B）搬运，延迟高数倍。

### 8.2 当前配置

| Cache | 状态 | 说明 |
|---|---|---|
| I-Cache 16 KB | **开启** | 配合 ART，普通代码无需手工搬 ITCM |
| D-Cache 16 KB | **关闭** | 无一致性问题，DMA 缓冲可保持简单 |
| MPU | 未配置 | 无内存保护隔离 |

### 8.3 代价

- 执行时间不确定：最坏执行时间（WCET）明显高于平均值；
- D-Cache 引入一致性维护：clean/invalidate、32 B 行独占对齐、CPU/DMA 所有权；
- 面积与功耗。

### 8.4 开 D-Cache 的必要条件

1. 明确哪些 SRAM 区域可被 DMA 访问；
2. DMA 缓冲按 32 B 缓存行独占并对齐；
3. 发送前 clean、接收前 invalidate（只 invalidate 不 clean 会丢 CPU 未写回的数据）；
4. 现有 UART/SPI 缓冲布局不能直接认为满足。

---

## 9. 中断、临界区与 DMA

### 9.1 BASEPRI 语义

`taskENTER_CRITICAL()` 把 `BASEPRI` 抬到 `configMAX_SYSCALL_INTERRUPT_PRIORITY = 5 << 4 = 0x50`：

| 中断 | NVIC 优先级 | 临界区内 |
|---|---|---|
| TIM6（HAL 时基） | 4 | 仍响应 |
| CAN / UART / 传感器 | 5~9 | 被屏蔽 |
| PendSV / SysTick | 15 | 被屏蔽（所以无任务切换） |

优先级 3 的 ISR 若调 `xQueueSendFromISR`，内核临界区挡不住它，会造成隐性队列损坏——`priority_config.h` 用 `#error` 在编译期禁止。

### 9.2 DMA 的四层实现

| 阶段 | 位置 | 上下文 | 临界区 |
|---|---|---|---|
| 配置 | `Core/Src/usart.c` 的 `HAL_UART_MspInit` | 初始化 | 否 |
| 启动 | `UART_Send_Data` / `UART_Rx_Start` | 任务/ISR | 是（短） |
| 搬运 | DMA2_Stream4 / DMA1_Stream0 硬件 | 硬件 | — |
| 完成 | `stm32h7xx_it.c` → HAL 回调 | ISR | 否 |
| 收尾 | `Referee_DMA_Service` | 控制任务 1 ms | 是（短） |

典型配置：USART10 TX = `DMA2_Stream4` / `DMA_REQUEST_USART10_TX` / MEM→PERIPH / NORMAL / HIGH；UART5 RX = `DMA1_Stream0` / `PERIPH_TO_MEMORY` / VERY_HIGH。

### 9.3 裁判发送队列

- 深度 40，帧按值拷贝入环形队列；
- `TryEnqueuePacket` 只在临界区改下标；
- `StartNext` 检查 `busy`、`gState`、`hdmatx->State` 后调 `UART_Send_Data`；
- **完成回调只打性能事件**，释放槽位与续发由控制任务每 1 ms 的 `Referee_DMA_Service` 轮询完成——避免在 ISR 里跑状态机与重入。

### 9.4 UART 接收

`HAL_UARTEx_ReceiveToIdle_DMA` + 关闭半传输中断；IDLE 事件给出长度后拷贝入队并重启 DMA。长度异常直接丢并计数。

---

## 10. 可靠性与故障恢复

### 10.1 集中式恢复模型

ISR 只登记，任务只执行：

- UART：错误回调置 `Rx/Tx_Restart_Pending`，控制任务 `UART_Error_Service` 在临界区里 abort + flush + 重启；
- CAN：Bus-Off 中断置 `Recovery_Pending`，控制任务 `CAN_Error_Service` 以 **100 ms** 间隔执行 Stop → （必要时）`HAL_FDCAN_Init` → 重配接收 → Start；
- 恢复流程只屏蔽本路 NVIC，不复位共享时钟，保证 TIM6 时基继续运行。

### 10.2 现状事实

- `pdMS_TO_TICKS` 与 1 ms tick 绑定；改 tick 频率会让 `pdMS_TO_TICKS(1)` 变成 0 并触发断言；
- FDCAN `AutoRetransmission = DISABLE`，没有 bxCAN 的 ABOM 位，总线恢复完全靠软件；
- Bus-Off 期间发不出帧，电机只能依赖自身命令超时；工程**没有**显式的零电流保护（也发不出去）；
- 恢复后下发的第一帧可能基于陈旧输入，现有缓解是 2 s 启动门与 DR16 离线保护，**没有斜坡过渡**。

### 10.3 启动门

`start_flag` 在约 2000 次 1 ms 调用后才置位（约 2 s），期间只处理通信错误，不进入控制计算。

---

## 11. 验证体系

### 11.1 主机端脚本

| 脚本 | 类型 | 核心检查 |
|---|---|---|
| `check_priorities.py` | 静态 | 宏求值、NVIC 阈值链、24 项 IRQ 角色、IOC/源码一致、DMA 映射、FromISR 路由优先级、任务优先级表 |
| `check_cubemx.py` | 静态 | USER CODE 标记、`Task_Init/FreeRTOS_Start` 顺序、禁止生成异常/时基处理函数、IOC 的 FREERTOS/timebase 选项、FDCAN 三路配置、Keil target/源文件/include/AXI RAM/CMSIS-DSP |
| `check_performance.py` | 编译运行 | 耗时/频率算术、复位、回绕、饱和、内存诊断限频与绑定、宏的 DSB/ISB 次数、关闭模式的零符号与零求值 |
| `check_ekf_tcm.py` | 编译运行 | `Init_TCM` 边界、owner 唯一、工作区不重叠、两条路径数值对比 |
| `check_referee_protocol.py` | 编译运行 | CHASSIS/GIMBAL 双角色、CRC、27 条命令、重同步、交互收发、速率限制 |
| `check_referee_transport.py` | 编译运行 | 队列满、槽位释放条件、FIFO 顺序、tick 回绕、恢复暂停、HAL_BUSY 重试、句柄未绑定 |

### 11.2 上板验证

| 手段 | 验证对象 |
|---|---|
| 编译警告 / `-Werror` / `static_assert` | 类型、未初始化、宏展开、位宽 |
| 链接 map | 段归属、是否真进 ITCM/DTCM、heap/栈余量 |
| 反汇编 / 符号表 | 热点是否被内联回 Flash |
| 逻辑分析仪 / 示波器 | 帧间隔、DMA 完成、GPIO 标记的中断延迟、1 ms 抖动 |
| `PERF_*` 插桩 | 单模块耗时/频率、deadline miss |
| 长跑 soak | 堆碎片、丢帧、Bus-Off 次数 |

### 11.3 覆盖边界

主机脚本不验证：真实中断延迟与关中断时间、DMA 时序、TCM 是否真的更快、Cache 行为、任务栈真实用量、WCET、CPU 负载。这些必须上板。

---

## 12. 关键设计决策速查（答辩版）

| 问题 | 一句话答案 |
|---|---|
| 为什么上 RTOS | 多速率膨胀、重活留在 ISR、恢复逻辑分散；RTOS 把重活搬出 ISR 并显式化优先级，**不是让程序变快** |
| 为什么 FreeRTOS | 与 CubeMX/STM32Cube 集成、内核小；RT-Thread 的设备框架对本项目是负担 |
| 为什么 heap_4 | 支持 free 且合并相邻空闲块；heap_1 不能释放，heap_2 会碎片化 |
| 为什么不用静态分配 | `configSUPPORT_STATIC_ALLOCATION=0`，用 malloc 失败钩子兜底；最大 malloc 用户已由 TCM 消除 |
| 任务划分依据 | IMU 是数据生产者、Control 是业务唯一写者、Alive 是低优先级在线检测、Background 是 best-effort |
| 优先级依据 | 按**数据依赖 + 关键性**，不是速率单调：IMU 必须先产出，Alive 必须不抢占 Control |
| 为什么留 31 | 最高位预留余量，非强需求 |
| vTaskDelayUntil vs vTaskDelay | 前者绝对、无累积漂移；后者相对、会漂移，后台任务故意用 |
| Control 超 1 ms 怎么办 | 只计数 deadline miss，不补帧、不降级（已知缺口） |
| IMU/Control 相位 | 没有通知/信号量；靠 IMU 更高优先级 + 深度 1 覆盖写 + 序号/时间戳，**不保证硬相位** |
| 快照会不会撕裂 | 不会：队列的 `memcpy` 在 FreeRTOS 临界区内完成，读写互斥，只能拿到完整旧样本或完整新样本 |
| 为什么 IMU/UI 用快照、UART 用队列 | 最新值语义 vs 事件流语义 |
| 为什么不用互斥量 | 单写者 + 优先级串行已消除竞争；ISR 不能阻塞；互斥量会带来反转、死锁与额外切换 |
| 临界区代价 | 连 SysTick 一起屏蔽，长度直接叠加到 tick 抖动与唤醒延迟 |
| TCM 为什么更快 | 直连内核、零等待、无 Cache miss，确定性而非平均性能 |
| DMA 缓冲放哪 | AXI SRAM `.bss`；DMA1/2 访问不到 DTCM |
| D-Cache 开了吗 | 没开；开了要做 32 B 行独占、clean/invalidate、所有权划分 |
| 向量表在哪 | Flash `0x0800_0000`，startup 显式重设 VTOR；ITCM 不加速向量取指 |
| HAL 时基为何是 TIM6 | 把 SysTick 让给 FreeRTOS；TIM6 优先级 4，高于临界区阈值，保证 HAL 超时不被冻结 |
| 恢复为什么收敛到任务 | ISR 里做长流程会重入、竞争 HAL 句柄；收敛后时序为发现 ≤1 ms + 重试 100 ms |
| 怎么证明比裸机好 | **目前没有对比数据**；插桩已具备条件，需同构建对比 avg/max、miss、丢帧 |

---

## 13. 已知缺口与改进清单

按优先级排列：

1. **CAN 路径不统一**：ISR 直接解析与预留队列路径并存，注释与实际不符，应二选一。
2. **安全缺口**：Bus-Off 期间无零电流/安全态逻辑；恢复后无输出斜坡。
3. **未测项**：CPU 负载、WCET、最长关中断时间、Alive 临界区最坏 cycles。
4. **相位竞争**：IMU→Control 无通知机制，最坏会消费上一拍样本（可改用任务通知）。
5. **CHASSIS 下 Alive 1 ms 冗余**：可考虑按构建配置 50 ms。
6. **快照拷贝在临界区内**：`Struct_IMU_Snapshot` 越大，关中断越长。
7. **无 MPU**：内存越界无法被硬件拦截，依赖链接与代码纪律。
8. **GCC `.ld` 容量声明保守**：与 Keil 布局不一致，易误判余量。
9. **FDCAN 关闭自动重传**：总线抖动下丢帧概率上升，需业务层容错。

---

## 14. 文件索引

| 主题 | 文件 |
|---|---|
| 性能统计 | `User/Device/Inc/dvc_performance.h`、`User/Device/Src/dvc_performance.cpp` |
| 任务与队列 | `User/Task/Src/freertos_tasks.cpp`、`User/Task/Inc/freertos_tasks.h` |
| 任务优先级 | `User/Task/Inc/priority_config.h` |
| FreeRTOS 配置 | `User/Task/Inc/FreeRTOSConfig.h` |
| 工程配置 | `User/Congfig/Inc/config.h` |
| IMU | `User/Device/Src/dvc_imu.cpp`、`User/Device/Inc/dvc_imu.h` |
| EKF | `User/Algorithm/Src/QuaternionEKF.cpp`、`User/Algorithm/Src/kalman_filter.cpp` |
| TCM 段属性 | `User/Algorithm/Inc/ekf_tcm.h` |
| UART/CAN 驱动 | `User/Driver/Src/drv_uart.cpp`、`User/Driver/Src/drv_can.cpp` |
| 裁判协议与传输 | `User/Device/Src/dvc_referee.cpp`、`User/Device/Src/dvc_GraphicsSendTask.cpp` |
| 启动与链接 | `startup_stm32h723xx.s`、`STM32H723VGTx_FLASH.ld`、`MDK-ARM/ekf_tcm.sct` |
| HAL 时基 | `User/Driver/Src/drv_tim.cpp` |
| 验证脚本 | `Tools/check_*.py`、`Tools/referee_protocol_tests.cpp` |
| 背景文档 | `Docs/Whitepaper_2027.md`、`Docs/Referee_2027.md`、`README.md` |
