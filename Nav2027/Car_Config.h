#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/*
 * ============================================================================
 * 文 件 名：Car_Config.h
 * 模    块：2027 智能搬运赛项统一参数表
 * 说    明：调车、换场地、改机械安装偏置、调闭环速度与容差时，原则上只改这一个文件。
 *
 * 场地俯视图（右上角为世界原点 (0,0)，X+ 向左，Y+ 向下，单位 mm）：
 *
 *   (2400,0) <--- E8 --- N4(原料) <--- E3 --- N0(1区出口) <--- [1号区 300x300]
 *      |                   |                    |
 *     E11                 E6                   E1
 *      v                   v                    v
 *   N6(暂存) <-- E9 --- N5(中心) <---- E4 --- N1(扫码区)
 *      |                   |                    |
 *     E12                 E7                   E2
 *      v                   v                    v
 *   (2400,2400)         N3(加工) <---- E5 --- N2(2区出口) <--- [2号区 300x300]
 *
 *   说明：场地内 5x5 方格每格 480mm，可放置随机障碍柱（由雷达启动扫障识别）。
 *
 * 硬件接线速查（主控 STM32F407VET6）：
 *   USART3 (PB10/PB11, 1Mbps)          = 思岚 RPLIDAR S2 雷达
 *   UART4  (PC10/PC11, 921600/115200)  = Odom1_lite 里程计 / 旧版 OPS-9 定位
 *   CAN1   (PA11/PA12, 500kbps)        = 四轮 Emm_V5 步进闭环电机（FL=2, FR=1, RL=3, RR=4）
 *   PC9                                = 唯一物理启动按键（低电平按下）
 *   PE2                                = 1/2 号启停区拨码开关（高=1区，低=2区）
 *   USART6 (PC6, 115200)               = 淘晶驰 HMI 串口屏（显示任务码与抓放统计）
 *   TIM7                               = 1ms 系统软节拍定时器
 * ============================================================================
 */

/* 圆周率常量（单精度浮点，供弧度/角度换算与底盘轮速解算使用） */
#define CAR_PI                      3.14159265358979323846f

/* ==================== 1. 场地与车体尺寸 (mm / deg) ==================== */
#define MAP_SIZE_MM                 2400.0f     // 场地总边长 2400mm x 2400mm
#define MAP_YELLOW_MM               450.0f      // 角落黄区/蓝区参考尺寸（规则预留）
#define MAP_GRID_MM                 480.0f      // 5x5 蛇形栅格单格边长（2400 / 5 = 480mm）
#define MAP_GRID_NUM                25          // 5x5 栅格总格数（编号 0~24）

#define CAR_WIDTH_X                 275.0f      // 0度朝向时 X 向整车宽度（装完线束与外壳后实测）
#define CAR_LEN_Y                   300.0f      // 0度朝向时 Y 向整车长度（含机械爪收起包络）

#define START_ZONE_1                1           // 1号启停区编号（右上角蓝块）
#define START_ZONE_2                2           // 2号启停区编号（右下角蓝块）

/* 兼容旧编译宏 -DNAV_START_YAW_DEG；新编译统一使用 -DSTART_YAW_DEG */
#if !defined(START_YAW_DEG) && defined(NAV_START_YAW_DEG)
#define START_YAW_DEG               NAV_START_YAW_DEG
#endif

/* 起始摆车朝向（相对地图 Y+ 向下 = 0度，逆时针为正；仅允许 0 / 90 / -90 / 180 / -180） */
#ifndef START_YAW_DEG
#define START_YAW_DEG               0
#endif

/* 编译期强校验：防止误填非 90 度倍数的初始朝向导致雷达/出库坐标算错 */
#if (START_YAW_DEG != 0) && (START_YAW_DEG != 90) && \
    (START_YAW_DEG != -90) && (START_YAW_DEG != 180) && \
    (START_YAW_DEG != -180)
#error "START_YAW_DEG must be 0, 90, -90, 180 or -180"
#endif

/* 1号启停区（右上角 300x300 蓝块）：车中心发车坐标、安全出口坐标、终局停稳目标 */
#define ZONE1_INIT_X                150.0f      // 1区中心 X（300 / 2）
#define ZONE1_INIT_Y                150.0f      // 1区中心 Y（300 / 2）
#define ZONE1_EXIT_X                300.0f      // 1区直出蓝块后的通道节点 N0 X
#define ZONE1_EXIT_Y                340.0f      // 1区直出蓝块后的通道节点 N0 Y
#define ZONE1_PARK_X                150.0f      // 1区终局回库停车中心 X
#define ZONE1_PARK_Y                150.0f      // 1区终局回库停车中心 Y
#define ZONE1_PARK_YAW              0.0f        // 1区终局回库目标朝向 (deg)

/* 2号启停区（右下角 300x300 蓝块）：车中心发车坐标、安全出口坐标、终局停稳目标 */
#define ZONE2_INIT_X                150.0f      // 2区中心 X（300 / 2）
#define ZONE2_INIT_Y                2250.0f     // 2区中心 Y（2400 - 150）
#define ZONE2_EXIT_X                300.0f      // 2区直出蓝块后的通道节点 N2 X
#define ZONE2_EXIT_Y                2030.0f     // 2区直出蓝块后的通道节点 N2 Y
#define ZONE2_PARK_X                150.0f      // 2区终局回库停车中心 X
#define ZONE2_PARK_Y                2250.0f     // 2区终局回库停车中心 Y
#define ZONE2_PARK_YAW              0.0f        // 2区终局回库目标朝向 (deg)

/* 3x3 安全通道节点世界坐标 (mm)，对应 Map_Plan.c 中 N0~N8 */
#define NODE0_X                     300         // N0（右上：1区出口）X
#define NODE0_Y                     340         // N0 Y
#define NODE1_X                     300         // N1（右中：二维码扫码区）X
#define NODE1_Y                     1200        // N1 Y
#define NODE2_X                     300         // N2（右下：2区出口）X
#define NODE2_Y                     2030        // N2 Y
#define NODE3_X                     1200        // N3（中下：粗加工区对接点）X
#define NODE3_Y                     2030        // N3 Y
#define NODE4_X                     1200        // N4（中上：原料转盘对接点）X
#define NODE4_Y                     340         // N4 Y
#define NODE5_X                     1200        // N5（场地中心十字路口）X
#define NODE5_Y                     1200        // N5 Y
#define NODE6_X                     2030        // N6（左中：暂存区对接点）X
#define NODE6_Y                     1200        // N6 Y
#define NODE7_X                     2030        // N7（左上外角通道点）X
#define NODE7_Y                     340         // N7 Y
#define NODE8_X                     2030        // N8（左下外角通道点）X
#define NODE8_Y                     2030        // N8 Y

/* 各工位对接朝向 (deg，随机械臂/扫码相机实际安装朝向修改) */
#define DOCK_YAW_QRCODE             0.0f        // 扫码区：车头朝 Y+（向下）
#define DOCK_YAW_RAW                (-90.0f)    // 原料转盘：逆时针转 -90 度对齐原料台
#define DOCK_YAW_PROC               90.0f       // 粗加工区：逆时针转 +90 度对齐粗加工台
#define DOCK_YAW_SAVE               0.0f        // 暂存区：车头朝 Y+（侧对左侧暂存台）

/* 各工位完成抓放动作后，先退回的安全通道中心点 (mm)，防止直接斜切刮碰台沿 */
#define LEAVE_RAW_X                 1200.0f     // 原料转盘退回点 X（同 N4）
#define LEAVE_RAW_Y                 340.0f      // 原料转盘退回点 Y（同 N4）
#define LEAVE_PROC_X                1200.0f     // 粗加工区退回点 X（同 N3）
#define LEAVE_PROC_Y                2030.0f     // 粗加工区退回点 Y（同 N3）
#define LEAVE_SAVE_X                2030.0f     // 暂存区退回点 X（同 N6）
#define LEAVE_SAVE_Y                1200.0f     // 暂存区退回点 Y（同 N6）

/* ==================== 2. A* 路径规划转向代价 ==================== */
#define PLAN_TURN_90_COST           450.0f      // 拐一次 90 度弯等效多走 450mm，减少无谓折返
#define PLAN_TURN_BASE_COST         100.0f      // 只要发生转向就附加的起步代价（加减速耗时）
#define PLAN_TURN_DEADZONE          5.0f        // 夹角小于 5 度视作直行，不计入转向代价

/* ==================== 3. 思岚 S2 雷达扫障参数 ==================== */
#define USE_LIDAR_DEFAULT           1           // 1=发车后原地扫障再规划，0=跳过扫障直发车
#define LIDAR_BAUD                  1000000U    // 思岚 S2 默认串口波特率 1Mbps
#define LIDAR_TIMEOUT_MS            4500U       // 扫障超时阈值（须远小于规则 15 秒不动判停红线）
#define LIDAR_TARGET_REVS           12          // 有效采样总圈数（丢弃第 0 个不完整预热圈）
#define LIDAR_MIN_VOTE_REVS         7           // 至少 7/12 圈命中该格才判定为固定障碍柱
#define LIDAR_MIN_PTS_REV           4           // 单圈内某格至少落入 4 个激光点才投 1 票
#define LIDAR_WALL_MARGIN           110.0f      // 四周场地围墙内缩屏蔽宽度 (mm)
#define LIDAR_CELL_MARGIN           55.0f       // 5x5 方格边缘内缩宽度 (mm)，抑制压线噪点
#define LIDAR_MIN_DIST              150.0f      // 最近有效测距 (mm)，屏蔽车体自身反射
#define LIDAR_MAX_DIST              3200.0f     // 最远有效测距 (mm)，约场地对角线长度

/* 雷达中心相对车体几何中心安装偏置（车体局部系：X前+ / Y左+ / 航向逆时针+） */
#define LIDAR_OFFSET_X              0.0f        // 雷达相对车体中心前后偏置 (mm)
#define LIDAR_OFFSET_Y              0.0f        // 雷达相对车体中心左右偏置 (mm)
#define LIDAR_OFFSET_YAW            0.0f        // 雷达 0 度方向相对车头偏角 (deg)
#define LIDAR_ANGLE_SIGN            (-1.0f)     // 思岚扫描角顺时针递增，地图逆时针为正，故取 -1

/* ==================== 4. 里程计 / 旧 OPS 定位参数 ==================== */
#define ODOM_TYPE_ODOM1             1           // 正式车 Odom1_lite 协议（921600bps, CRC16）
#define ODOM_TYPE_OPS               2           // 测试车旧版 OPS-9 协议（115200bps, 28B 浮点）

/* 默认选用的定位模块型号（可通过 Keil 宏 -DODOM_TYPE_DEFAULT=... 覆盖） */
#ifndef ODOM_TYPE_DEFAULT
#define ODOM_TYPE_DEFAULT           ODOM_TYPE_ODOM1
#endif

#define ODOM1_BAUD                  921600U     // Odom1_lite 串口波特率
#define OPS_BAUD                    115200U     // 旧版 OPS-9 串口波特率
#define ODOM_TIMEOUT_MS             250U        // 超过 250ms 未收到有效定位帧即触发断链急停

/* 定位轴方向校准（手推车向前/向左/逆时针旋转核对 Odom_X/Y/Yaw 符号后修改） */
#define ODOM_SWAP_XY                0           // OPS 默认不交换 XY（Odom1_lite 在代码内强制交换）
#define ODOM_SIGN_X                 1.0f        // 局部前向 X 符号（+1 或 -1）
#define ODOM_SIGN_Y                 1.0f        // 局部左向 Y 符号（+1 或 -1）
#define ODOM_SIGN_YAW               1.0f        // 航向角符号（+1 或 -1）

/* ==================== 5. 重车闭环动力与容差参数 ==================== */
#define CAR_WHEEL_DIA               77.0f       // 麦克纳姆轮实测外径 (mm)
#define CAR_HALF_LW                 168.9f      // 底盘几何参数：半轮距 + 半轴距 (Lx+Ly, mm)
#define CAR_MAX_RPM                 130.0f      // 通道巡航最高轮速限幅 (RPM)
#define CAR_EXIT_RPM                75.0f       // 出发移出启停蓝块限速 (RPM)
#define CAR_LEAVE_RPM               60.0f       // 工位退回通道中心点限速 (RPM)
#define CAR_PARK_RPM                55.0f       // 终局直入回库停稳限速 (RPM)
#define CAR_ACCEL_RPM_S             200.0f      // 单轮加速度斜坡上限 (RPM/s)，防打滑丢定位
#define CAR_BRAKE_DECEL             750.0f      // 到位前梯形/平方根减速曲线减速度 (mm/s^2)
#define CAR_MIN_RPM                 5.0f        // 末段贴近目标时保留的最小爬行转速 (RPM)

#define CAR_YAW_KP                  1.4f        // 航向环比例系数 (RPM / deg)
#define CAR_YAW_KD                  0.08f       // 航向环角速度阻尼系数 (RPM / (deg/s))
#define CAR_YAW_MAX_RPM             22.0f       // 航向纠偏允许占用的最大轮速分量 (RPM)

/* 严格到位容差（工位停稳抓放 / 最终回库停车） */
#define CAR_STRICT_POS_TOL          4.0f        // 位置误差阈值 (mm)
#define CAR_STRICT_SPD_TOL          8.0f        // 线速度阈值 (mm/s)
#define CAR_STRICT_YAW_TOL          1.0f        // 航向误差阈值 (deg)
#define CAR_STRICT_WZ_TOL           5.0f        // 角速度阈值 (deg/s)
#define CAR_STRICT_SETTLE           6           // 连续满足周期数（6 * 20ms = 120ms）

/* 路点衔接容差（经过中间通道节点时不刹死，残差留给下一段继续修） */
#define CAR_PASS_POS_TOL            12.0f       // 过点位置误差阈值 (mm)
#define CAR_PASS_SPD_TOL            60.0f       // 过点线速度阈值 (mm/s)
#define CAR_PASS_YAW_TOL            3.0f        // 过点航向误差阈值 (deg)
#define CAR_PASS_WZ_TOL             20.0f       // 过点角速度阈值 (deg/s)
#define CAR_PASS_SETTLE             2           // 连续满足周期数（2 * 20ms = 40ms）

#define CAR_CTRL_PERIOD_MS          20U         // 主控闭环控制周期 (ms)，对应 50Hz

/* 四轮 CAN 地址与正向旋转极性（沿用原 yyb_move.c：FL=2, FR=1, RL=3, RR=4） */
#define WHEEL_ID_FL                 2           // 左前轮 Emm_V5 CAN 节点 ID
#define WHEEL_ID_FR                 1           // 右前轮 Emm_V5 CAN 节点 ID
#define WHEEL_ID_RL                 3           // 左后轮 Emm_V5 CAN 节点 ID
#define WHEEL_ID_RR                 4           // 右后轮 Emm_V5 CAN 节点 ID
#define WHEEL_DIR_FL                1           // 左前轮安装方向极性（+1 或 -1）
#define WHEEL_DIR_FR                (-1)        // 右前轮安装方向极性（与左侧镜像取反）
#define WHEEL_DIR_RL                1           // 左后轮安装方向极性
#define WHEEL_DIR_RR                (-1)        // 右后轮安装方向极性
#define CAR_MOTOR_ACCEL_REG         180         // Emm_V5 驱动器内部加减速寄存器值（0~255）

/* ==================== 6. 板级缓冲区与超时 ==================== */
#define BSP_LIDAR_DMA_SIZE          4096U       // USART3 雷达 DMA 接收环形缓冲字节数
#define BSP_ODOM_DMA_SIZE           512U        // UART4 里程计 DMA 接收环形缓冲字节数
#define BSP_KEY_DEBOUNCE            2           // 按键消抖连续确认次数（2 * 20ms = 40ms）
#define BSP_ODOM_WAIT_MS            4000U       // 起步等待里程计首帧上线超时 (ms)

#endif /* CAR_CONFIG_H */
