# Nav2027 模块硬件接入与实车标定清单

本目录实现 2027 工创赛智能搬运赛项的新增导航、扫障、里程计、闭环控制、路径跟踪与四组任务码处理逻辑，独立于原有开环流程（原有 `Template` 与 `ChassisRouteTest` 编译目标行为保持不变；选择 Keil 工程里的 `Nav2027Bench` 目标即可运行新管线）。

---

## 一、电气接线表（零冲突外设分配）

| 设备 | STM32F407 引脚 | 通信速率 / 外设 | 供电要求（关键） |
| --- | --- | --- | --- |
| **思岚 RPLIDAR S2** | `PB10 (USART3_TX)` → S2 RX<br>`PB11 (USART3_RX)` ← S2 TX | `1,000,000 bps` 8N1<br>`DMA1_Stream1 Ch4` 环形接收 | **必须**从唯一主电池经独立 **`5V/3A` DC-DC** 供电（峰值启动电流 1500 mA，纹波 ≤150 mV）并**与主控共地** |
| **Odom1_lite 里程计**<br>（默认后端） | `PC10 (UART4_TX)` → Odom RX<br>`PC11 (UART4_RX)` ← Odom TX | `921,600 bps` 8N1<br>开启 `OVER8` + `DMA1_Stream2 Ch4` | 接集成板 `5V` 稳压；**GH1.25 4P 无反接保护**（红 5V、黑 GND、黄 TX、绿 RX），通电前万用表核对线序 |
| **OPS 旧版（测试车切换用）** | `PC10 (UART4_TX)` / `PC11 (UART4_RX)` | `115,200 bps` 8N1<br>`nav_config.h` 中改宏 `NAV_ODOM_DEFAULT_BACKEND=2` | 见对应旧版 OPS 供电电压 |
| **4 轮 CAN 闭环步进电机** | `PA11 (CAN1_RX)` / `PA12 (CAN1_TX)` | CAN 500 kbps（沿用原有 `board_init()`） | 12V 主电池直接供电，地址沿用原有：`FL=2, FR=1, RL=3, RR=4` |
| **唯一启动按钮（Rule P25）** | `PC9`（内部上拉，按下接地低电平） | `swith.c`（沿用原开关输入） | 车身表面必须仅保留**唯一一个明确标记“启动”的按钮**且无遮挡 |
| **赛前选区拨码（1区/2区）** | `PE2`（内部上拉：高/悬空=1区，接地=2区） | 上电起步前读取 | **禁止**作为第二个“启动键”，仅用于发车前预选启停区 |
| **淘晶驰串口屏（Rule P10/P23）** | `PC6 (USART6_TX)` | `9600 bps` | 上部醒目安装，四组码字高 **≥ 12 mm** |

> **检录红线提醒（Rule P3 / P4 / P5）**：整车只能有**唯一一个内部电池**；所有线缆（包括雷达电源线、串口线）必须全部收束在车体投影包络以内，软质线束伸出即算越界。

---

## 二、实物到位后的 5 项必调参数（全部集中在 `nav_config.h`）

1. **后端切换**：用旧版 OPS 测试车先改 `NAV_ODOM_DEFAULT_BACKEND` 为 `NAV_ODOM_BACKEND_OPS_LEGACY`；上正式车用 `Odom1_lite` 时改回 `NAV_ODOM_BACKEND_ODOM1_LITE`。
2. **定位轴与四轮正负号（必须架空先测！）**：
   - 手推小车**向前**时，确认 `g_nav_mission.odom.pose.y_mm`（0°朝向时）或 `raw_x_mm` 按预设增加；手推**向左**、**逆时针转**时符号分别正确。不对时调整 `NAV_ODOM_AXIS_SWAP_XY` / `SIGN_X` / `SIGN_Y` / `YAW_SIGN`。
   - 架空发小速度分别测试前进、左移、逆时针旋转，若某个轮子反向则把对应的 `NAV_WHEEL_DIR_SIGN_*` 在 `1` 与 `-1` 之间翻转。
3. **车体尺寸与初始摆车角度**：实测车体包含机构与收束线束后的外轮廓，更新 `NAV_ROBOT_SIZE_X_MM`、`NAV_ROBOT_SIZE_Y_MM` 与 `NAV_START_YAW_DEG`。
4. **工位作业面朝向**：按你们机械臂与视觉相机安装的车身侧面修改 `NAV_DOCK_YAW_QRCODE_DEG`、`NAV_DOCK_YAW_RAW_DEG`、`NAV_DOCK_YAW_PROCESS_DEG`、`NAV_DOCK_YAW_STORAGE_DEG`。
5. **思岚 S2 安装偏置与重车制动参数**：
   - 根据 S2 在车上的真实安装位置标定 `NAV_RADAR_OFFSET_X_MM`、`NAV_RADAR_OFFSET_Y_MM`、`NAV_RADAR_YAW_OFFSET_DEG`（用标准柱子放在已知 `grid_id` 格中心看 `g_nav_mission.detected_grids` 验证）。
   - 满载落地实测若刹车点头/过冲，优先调低 `NAV_CHASSIS_MAX_WHEEL_RPM`、`NAV_CHASSIS_ACCEL_RPM_S` 与 `NAV_CHASSIS_BRAKE_DECEL_MM_S2`。

---

## 三、分步上线调车顺序（不要跳步）

1. **离线桌面验证（已通过电脑仿真）**：不接电机，只接核心板 + 雷达 + 里程计，Keil Watch 监视 `g_nav_mission.odom.pose`、`detected_grids`、`plan`。
2. **架空验证四轮方向**：电机上电且车轮悬空，确认闭环输出方向与期望运动方向 100% 一致。
3. **闭环直线/方框测试（测试车）**：关闭雷达（`m->use_radar = 0`）或先在平地测试短距离单段 `GotoXY`，确认过 `400 mm` 窄道直线不偏不飘。
4. **无障碍 8 段走图 → 摆柱绕障 8 段走图 → 挂回机械臂与 Jetson 6 色/4 组码视觉回调**。
