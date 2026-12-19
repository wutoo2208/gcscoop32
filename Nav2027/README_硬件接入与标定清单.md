# Nav2027 模块硬件接入与实车标定清单

本目录实现 2027 工创赛智能搬运赛项的新增导航、扫障、里程计、闭环控制、路径跟踪与四组任务码逻辑，独立于原有开环流程（Keil 选择 `Template` 与 `ChassisRouteTest` 仍跑原流程；选择 `Nav2027Bench` 则运行顺叙主剧本 [Mission_2027.c](Mission_2027.c) 中的 `Mission_Run()`）。

---

## 一、电气接线表（零冲突外设分配）

| 设备 | STM32F407 引脚 | 通信速率 / 外设 | 供电要求（关键） |
| --- | --- | --- | --- |
| **思岚 RPLIDAR S2** | `PB10 (USART3_TX)` → S2 RX<br>`PB11 (USART3_RX)` ← S2 TX | `1,000,000 bps` 8N1<br>`DMA1_Stream1 Ch4` 环形接收 | **必须**从唯一主电池经独立 **`5V/3A` DC-DC** 供电（峰值启动电流 1500 mA，纹波 ≤150 mV）并**与主控共地** |
| **Odom1_lite 里程计**<br>（默认后端） | `PC10 (UART4_TX)` → Odom RX<br>`PC11 (UART4_RX)` ← Odom TX | `921,600 bps` 8N1<br>开启 `OVER8` + `DMA1_Stream2 Ch4` | 接集成板 `5V` 稳压；**GH1.25 4P 无反接保护**（红 5V、黑 GND、黄 TX、绿 RX），通电前万用表核对线序 |
| **OPS 旧版（测试车切换用）** | `PC10 (UART4_TX)` / `PC11 (UART4_RX)` | `115,200 bps` 8N1<br>[Car_Config.h](Car_Config.h) 中改 `ODOM_TYPE_DEFAULT` 为 `ODOM_TYPE_OPS` | 见对应旧版 OPS 供电电压 |
| **4 轮 CAN 闭环步进电机** | `PA11 (CAN1_RX)` / `PA12 (CAN1_TX)` | CAN 500 kbps（沿用原 `board_init()`） | 12V 主电池直接供电，地址沿用：`FL=2, FR=1, RL=3, RR=4` |
| **唯一启动按钮（Rule P25）** | `PC9`（内部上拉，按下接地低电平） | `swith.c`（沿用原开关输入） | 车身表面必须仅保留**唯一一个明确标记“启动”的按钮**且无遮挡 |
| **赛前选区拨码（1区/2区）** | `PE2`（内部上拉：高/悬空=1区，接地=2区） | 上电起步前读取 | **禁止**作为第二个“启动键”，仅用于发车前预选启停区 |
| **淘晶驰串口屏（Rule P10/P23）** | `PC6 (USART6_TX)` | `9600 bps` | 上部醒目安装，四组码字高 **≥ 12 mm** |

> **检录红线提醒（Rule P3 / P4 / P5）**：整车只能有**唯一一个内部电池**；所有线缆必须全部收束在车体投影包络以内，软质线束伸出即算越界。

---

## 二、模块清单（按常用程度排序）

| 文件 | 作用 |
| --- | --- |
| `Car_Config.h` | **调车参数表**（场地坐标、车宽车长、速度/加速度/Kp/Kd、轮子地址、串口波特率） |
| `Mission_2027.h/.c` | **比赛主流程剧本**（`Mission_Run()` 从上往下顺叙，以后接机械臂和视觉直接填 `Station_*` 函数） |
| `Map_Plan.h/.c` | 3×3 通道图、5×5 障碍格封边查表与 A* 8 段路线规划 |
| `Chassis_Ctrl.h/.c` | 麦轮闭环控制器（刹车曲线 + 航向 PD + 到位停稳判定） |
| `Route_Run.h/.c` | 8 段走图执行器（出库、转向、巡航、工位对接、退回安全点、回库） |
| `Lidar_S2.h/.c` | 思岚 S2 流式扫障与 5×5 多圈投票 |
| `Odom_Pos.h/.c` | `Odom1_lite` / 旧版 `OPS-9` 双协议解析与零点对齐 |
| `Task_Code.h/.c` | 4 组 6 色任务码校验、同色码垛推导与串口屏文字拼接 |
| `Board_BSP.h/.c` | STM32F407 硬件驱动（`USART3`/`UART4` DMA、`TIM7`、`CAN1`、`PC9`/`PE2`、串口屏） |
| `Car_Math.h` | 公共枚举（四轮与 8 段阶段）、角度换算、坐标旋转和小端读写 |

---

## 三、实物到位后的 5 项必调参数（集中在 `Car_Config.h`）

1. **后端切换**：旧版 OPS 测试车把 `ODOM_TYPE_DEFAULT` 改为 `ODOM_TYPE_OPS`；正式车 `Odom1_lite` 改回 `ODOM_TYPE_ODOM1`。
2. **定位轴与四轮正负号（先架空测试！）**：
   - 手推小车**向前/向左/逆时针转**时核对 `Odom_X / Odom_Y / Odom_Yaw` 变化符号；不对时改 `ODOM_SWAP_XY` / `ODOM_SIGN_X` / `ODOM_SIGN_Y` / `ODOM_SIGN_YAW`。
   - 架空发小速度分别测试前进、左移、逆时针转，哪轮反向就把 `WHEEL_DIR_*` 在 `1` 与 `-1` 间翻转。
3. **车体尺寸与初始摆车角度**：更新 `CAR_WIDTH_X`、`CAR_LEN_Y` 与 `START_YAW_DEG`。
4. **工位作业面朝向**：按机械臂与相机安装面修改 `DOCK_YAW_QRCODE`、`DOCK_YAW_RAW`、`DOCK_YAW_PROC`、`DOCK_YAW_SAVE`。
5. **思岚 S2 安装偏置与重车制动参数**：
   - 标定 `LIDAR_OFFSET_X`、`LIDAR_OFFSET_Y`、`LIDAR_OFFSET_YAW`（摆已知柱子观察 `Lidar_ObsGrids` / `Lidar_ObsCnt`）。
   - 满载过冲/点头时调低 `CAR_MAX_RPM`、`CAR_ACCEL_RPM_S`、`CAR_BRAKE_DECEL`。

---

## 四、分步上线调车顺序

1. **离线桌面验证**：只接核心板 + 雷达 + 里程计，Keil Watch 直接观察 `Odom_X` / `Odom_Y` / `Odom_Yaw`、`Lidar_ObsGrids`、`Map_Plan`、`Mission_CurState`。
2. **架空验证四轮方向**：确保闭环输出与期望方向 100% 一致。
3. **闭环直线/方框测试**：先关雷达（`m->use_lidar = false`）或平地测单段，确认过 400 mm 窄道不飘不晃。
4. **无障 8 段走图 → 摆柱绕障 8 段走图 → 在 `Mission_2027.c` 的 `Station_*` 函数里接入机械臂与视觉**。
