#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/*
 * ============================================================================
 * 2027 智能搬运赛项统一参数表（调车改参数主要就看这一个文件）
 * ============================================================================
 * 场地俯视图（右上角为原点 (0,0)，X+ 向左，Y+ 向下，单位 mm）：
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
 * 硬件接线速查：
 *   USART3(PB10/11, 1Mbps) = 思岚 S2 雷达
 *   UART4 (PC10/11, 921600/115200) = 里程计 / 旧 OPS
 *   CAN1  (PA11/12) = 四轮 Emm_V5 电机（FL=2, FR=1, RL=3, RR=4）
 *   PC9 = 唯一启动按键 | PE2 = 1/2区拨码 | USART6(PC6) = 淘晶驰串口屏
 * ============================================================================
 */

#define CAR_PI                      3.14159265358979323846f

/* ==================== 1. 场地与车体尺寸 (mm / deg) ==================== */
#define MAP_SIZE_MM                 2400.0f
#define MAP_YELLOW_MM               450.0f
#define MAP_GRID_MM                 480.0f
#define MAP_GRID_NUM                25

#define CAR_WIDTH_X                 275.0f      // 0度朝向时 X 向车宽（装完线束后实测）
#define CAR_LEN_Y                   300.0f      // 0度朝向时 Y 向车长

#define START_ZONE_1                1
#define START_ZONE_2                2

/* 兼容旧编译宏 -DNAV_START_YAW_DEG；新编译统一使用 -DSTART_YAW_DEG */
#if !defined(START_YAW_DEG) && defined(NAV_START_YAW_DEG)
#define START_YAW_DEG               NAV_START_YAW_DEG
#endif

/* 起始摆车朝向（相对地图 Y+ 向下 = 0度，逆时针为正；仅允许 0 / 90 / -90 / 180 / -180） */
#ifndef START_YAW_DEG
#define START_YAW_DEG               0
#endif

#if (START_YAW_DEG != 0) && (START_YAW_DEG != 90) && \
    (START_YAW_DEG != -90) && (START_YAW_DEG != 180) && \
    (START_YAW_DEG != -180)
#error "START_YAW_DEG must be 0, 90, -90, 180 or -180"
#endif

/* 1号启停区（右上角 300x300 蓝块）与 2号启停区（右下角 300x300 蓝块） */
#define ZONE1_INIT_X                150.0f
#define ZONE1_INIT_Y                150.0f
#define ZONE1_EXIT_X                300.0f
#define ZONE1_EXIT_Y                340.0f
#define ZONE1_PARK_X                150.0f
#define ZONE1_PARK_Y                150.0f
#define ZONE1_PARK_YAW              0.0f

#define ZONE2_INIT_X                150.0f
#define ZONE2_INIT_Y                2250.0f
#define ZONE2_EXIT_X                300.0f
#define ZONE2_EXIT_Y                2030.0f
#define ZONE2_PARK_X                150.0f
#define ZONE2_PARK_Y                2250.0f
#define ZONE2_PARK_YAW              0.0f

/* 3x3 安全通道节点坐标 (mm) */
#define NODE0_X                     300
#define NODE0_Y                     340
#define NODE1_X                     300
#define NODE1_Y                     1200
#define NODE2_X                     300
#define NODE2_Y                     2030
#define NODE3_X                     1200
#define NODE3_Y                     2030
#define NODE4_X                     1200
#define NODE4_Y                     340
#define NODE5_X                     1200
#define NODE5_Y                     1200
#define NODE6_X                     2030
#define NODE6_Y                     1200
#define NODE7_X                     2030
#define NODE7_Y                     340
#define NODE8_X                     2030
#define NODE8_Y                     2030

/* 各工位对接朝向（随机械臂/相机安装面修改） */
#define DOCK_YAW_QRCODE             0.0f
#define DOCK_YAW_RAW                (-90.0f)
#define DOCK_YAW_PROC               90.0f
#define DOCK_YAW_SAVE               0.0f

/* 各工位做完动作后先退回的安全通道中心点 */
#define LEAVE_RAW_X                 1200.0f
#define LEAVE_RAW_Y                 340.0f
#define LEAVE_PROC_X                1200.0f
#define LEAVE_PROC_Y                2030.0f
#define LEAVE_SAVE_X                2030.0f
#define LEAVE_SAVE_Y                1200.0f

/* ==================== 2. A* 路径规划转向代价 ==================== */
#define PLAN_TURN_90_COST           450.0f      // 拐一次90度弯等效多走多少mm
#define PLAN_TURN_BASE_COST         100.0f      // 只要发生转向就附加的起步代价
#define PLAN_TURN_DEADZONE          5.0f        // 小于该角度不计为一次转向

/* ==================== 3. 思岚 S2 雷达扫障参数 ==================== */
#define USE_LIDAR_DEFAULT           1           // 1=发车原地扫障，0=跳过扫障
#define LIDAR_BAUD                  1000000U
#define LIDAR_TIMEOUT_MS            4500U       // 须远小于规则 15 秒不动判停红线
#define LIDAR_TARGET_REVS           12          // 采样圈数
#define LIDAR_MIN_VOTE_REVS         7           // 命中 >=7 圈才认定为障碍柱
#define LIDAR_MIN_PTS_REV           4           // 单圈至少命中几个点才投 1 票
#define LIDAR_WALL_MARGIN           110.0f      // 围墙内缩屏蔽宽度 (mm)
#define LIDAR_CELL_MARGIN           55.0f       // 方格边缘防抖内缩宽度 (mm)
#define LIDAR_MIN_DIST              150.0f      // 最近有效测距 (mm)
#define LIDAR_MAX_DIST              3200.0f     // 最远有效测距 (mm)

/* 雷达相对车体中心安装偏置 (X前+ / Y左+ / 航向逆时针+) */
#define LIDAR_OFFSET_X              0.0f
#define LIDAR_OFFSET_Y              0.0f
#define LIDAR_OFFSET_YAW            0.0f
#define LIDAR_ANGLE_SIGN            (-1.0f)     // 思岚角顺时针递增，地图逆时针为正，故取 -1

/* ==================== 4. 里程计 / 旧 OPS 定位参数 ==================== */
#define ODOM_TYPE_ODOM1             1           // 正式车 Odom1_lite (921600bps)
#define ODOM_TYPE_OPS               2           // 测试车旧版 OPS-9 (115200bps)

#ifndef ODOM_TYPE_DEFAULT
#define ODOM_TYPE_DEFAULT           ODOM_TYPE_ODOM1
#endif

#define ODOM1_BAUD                  921600U
#define OPS_BAUD                    115200U
#define ODOM_TIMEOUT_MS             250U        // 超过 250ms 没收到定位帧就急停

/* 定位轴方向校准（手推车向前/向左/逆时针转核对符号） */
#define ODOM_SWAP_XY                0
#define ODOM_SIGN_X                 1.0f
#define ODOM_SIGN_Y                 1.0f
#define ODOM_SIGN_YAW               1.0f

/* ==================== 5. 重车闭环动力与容差参数 ==================== */
#define CAR_WHEEL_DIA               77.0f       // 麦轮直径 (mm)
#define CAR_HALF_LW                 168.9f      // 底盘半长 + 半宽 (mm)
#define CAR_MAX_RPM                 130.0f      // 巡航最高轮速 (RPM)
#define CAR_EXIT_RPM                75.0f       // 出发移出蓝块限速
#define CAR_LEAVE_RPM               60.0f       // 工位退回安全点限速
#define CAR_PARK_RPM                55.0f       // 终局直入停稳限速
#define CAR_ACCEL_RPM_S             200.0f      // 加速度斜坡 (RPM/s)
#define CAR_BRAKE_DECEL             750.0f      // 刹车减速度 (mm/s^2)
#define CAR_MIN_RPM                 5.0f        // 末段逼近最小转速 (RPM)

#define CAR_YAW_KP                  1.4f        // 航向环比例系数
#define CAR_YAW_KD                  0.08f       // 航向环阻尼系数
#define CAR_YAW_MAX_RPM             22.0f       // 航向纠偏最大轮速分量

/* 严格到位容差（工位停稳 / 最终回库） */
#define CAR_STRICT_POS_TOL          4.0f        // mm
#define CAR_STRICT_SPD_TOL          8.0f        // mm/s
#define CAR_STRICT_YAW_TOL          1.0f        // deg
#define CAR_STRICT_WZ_TOL           5.0f        // deg/s
#define CAR_STRICT_SETTLE           6           // 连续满足周期数 (6*20ms=120ms)

/* 路点衔接容差（过中间节点不停死，残差留给下一段修） */
#define CAR_PASS_POS_TOL            12.0f       // mm
#define CAR_PASS_SPD_TOL            60.0f       // mm/s
#define CAR_PASS_YAW_TOL            3.0f        // deg
#define CAR_PASS_WZ_TOL             20.0f       // deg/s
#define CAR_PASS_SETTLE             2           // 连续满足周期数 (40ms)

#define CAR_CTRL_PERIOD_MS          20U         // 主控闭环周期 (ms)

/* 四轮 CAN 地址与转向极性（沿用原 yyb_move.c：FL=2, FR=1, RL=3, RR=4） */
#define WHEEL_ID_FL                 2
#define WHEEL_ID_FR                 1
#define WHEEL_ID_RL                 3
#define WHEEL_ID_RR                 4
#define WHEEL_DIR_FL                1
#define WHEEL_DIR_FR                (-1)
#define WHEEL_DIR_RL                1
#define WHEEL_DIR_RR                (-1)
#define CAR_MOTOR_ACCEL_REG         180         // Emm_V5 驱动器内部加速度寄存器值

/* ==================== 6. 板级缓冲区与超时 ==================== */
#define BSP_LIDAR_DMA_SIZE          4096U
#define BSP_ODOM_DMA_SIZE           512U
#define BSP_KEY_DEBOUNCE            2           // 按键连续采样确认次数 (2*20ms)
#define BSP_ODOM_WAIT_MS            4000U       // 起步等待里程计首帧超时 (ms)

#endif /* CAR_CONFIG_H */
