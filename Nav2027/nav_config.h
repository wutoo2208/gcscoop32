#ifndef NAV2027_NAV_CONFIG_H
#define NAV2027_NAV_CONFIG_H

/*
 * ============================================================================
 * 2027 智能搬运赛项统一配置头文件（Nav2027 模块公共参数中心）
 * ============================================================================
 * 场地与硬件布局速览（俯视图，右上角原点 (0,0)，X+向左，Y+向下，单位 mm）：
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
 * 外设总览：USART3(PB10/11 @1Mbps)=思岚S2 | UART4(PC10/11 @921600/115200)=里程计
 *           CAN1(PA11/12)=四轮Emm_V5  | PC9=唯一启动键 | PE2=选区拨码 | USART6=串口屏
 * ============================================================================
 */

#define NAV_PI_F                    3.14159265358979323846f

/* ==================== 1. 场地与车体几何参数（单位：mm / deg） ==================== */
#define NAV_FIELD_SIZE_MM           2400.0f
#define NAV_YELLOW_SIZE_MM          450.0f
#define NAV_GRID_CELL_SIZE_MM       480.0f
#define NAV_GRID_COUNT              25

/* 默认车体投影包络：0度（车头朝地图Y+）时 X向275mm、Y向300mm（实车装完线束后实测修改） */
#define NAV_ROBOT_SIZE_X_MM         275.0f
#define NAV_ROBOT_SIZE_Y_MM         300.0f

/* 起停区编号 */
#define NAV_START_ZONE_1            1
#define NAV_START_ZONE_2            2

/*
 * 起始摆车朝向配置（相对于地图Y+向下=0度，逆时针为正）
 * 仅允许 0 / 90 / -90 / 180 / -180
 */
#ifndef NAV_START_YAW_DEG
#define NAV_START_YAW_DEG           0
#endif

#if (NAV_START_YAW_DEG != 0) && (NAV_START_YAW_DEG != 90) && \
    (NAV_START_YAW_DEG != -90) && (NAV_START_YAW_DEG != 180) && \
    (NAV_START_YAW_DEG != -180)
#error "NAV_START_YAW_DEG must be 0, 90, -90, 180 or -180"
#endif

/* 1号启停区（右上角 300x300 蓝块）与 2号启停区（右下角 300x300 蓝块） */
#define NAV_ZONE1_INIT_X_MM         150.0f
#define NAV_ZONE1_INIT_Y_MM         150.0f
#define NAV_ZONE1_EXIT_X_MM         300.0f
#define NAV_ZONE1_EXIT_Y_MM         340.0f
#define NAV_ZONE1_PARK_X_MM         150.0f
#define NAV_ZONE1_PARK_Y_MM         150.0f
#define NAV_ZONE1_PARK_YAW_DEG      0.0f

#define NAV_ZONE2_INIT_X_MM         150.0f
#define NAV_ZONE2_INIT_Y_MM         2250.0f
#define NAV_ZONE2_EXIT_X_MM         300.0f
#define NAV_ZONE2_EXIT_Y_MM         2030.0f
#define NAV_ZONE2_PARK_X_MM         150.0f
#define NAV_ZONE2_PARK_Y_MM         2250.0f
#define NAV_ZONE2_PARK_YAW_DEG      0.0f

/* 3x3 正交安全节点坐标（地图右上角为原点，X+向左，Y+向下） */
#define NAV_NODE0_X_MM              300
#define NAV_NODE0_Y_MM              340
#define NAV_NODE1_X_MM              300
#define NAV_NODE1_Y_MM              1200
#define NAV_NODE2_X_MM              300
#define NAV_NODE2_Y_MM              2030
#define NAV_NODE3_X_MM              1200
#define NAV_NODE3_Y_MM              2030
#define NAV_NODE4_X_MM              1200
#define NAV_NODE4_Y_MM              340
#define NAV_NODE5_X_MM              1200
#define NAV_NODE5_Y_MM              1200
#define NAV_NODE6_X_MM              2030
#define NAV_NODE6_Y_MM              1200
#define NAV_NODE7_X_MM              2030
#define NAV_NODE7_Y_MM              340
#define NAV_NODE8_X_MM              2030
#define NAV_NODE8_Y_MM              2030

/* 各工位对接航向角（可随正式车机械臂/相机安装面调整） */
#define NAV_DOCK_YAW_QRCODE_DEG     0.0f
#define NAV_DOCK_YAW_RAW_DEG        (-90.0f)
#define NAV_DOCK_YAW_PROCESS_DEG    90.0f
#define NAV_DOCK_YAW_STORAGE_DEG    0.0f

/* 工位离站安全中心点（工位微调结束后先全向退回该点再转向下一段） */
#define NAV_EXIT_RAW_X_MM           1200.0f
#define NAV_EXIT_RAW_Y_MM           340.0f
#define NAV_EXIT_PROCESS_X_MM       1200.0f
#define NAV_EXIT_PROCESS_Y_MM       2030.0f
#define NAV_EXIT_STORAGE_X_MM       2030.0f
#define NAV_EXIT_STORAGE_Y_MM       1200.0f

/* ==================== 2. A* 路径规划转向代价 ==================== */
#define NAV_TURN_90_COST_MM         450.0f
#define NAV_TURN_START_COST_MM      100.0f
#define NAV_TURN_IGNORE_DEG         5.0f

/* ==================== 3. 思岚 RPLIDAR S2 直连扫障参数 ==================== */
#define NAV_RADAR_ENABLED_DEFAULT   1
#define NAV_RADAR_BAUDRATE          1000000U
/* 规则P25：15秒无移动判停；扫描超时必须严格远小于15秒 */
#define NAV_RADAR_SCAN_TIMEOUT_MS   4500U
#define NAV_RADAR_TARGET_REVS       12
#define NAV_RADAR_MIN_VOTE_REVS     7
#define NAV_RADAR_MIN_POINTS_PER_REV 4
#define NAV_RADAR_WALL_MARGIN_MM    110.0f
#define NAV_RADAR_CELL_MARGIN_MM    55.0f
#define NAV_RADAR_MIN_DIST_MM       150.0f
#define NAV_RADAR_MAX_DIST_MM       3200.0f

/* 雷达安装偏置（相对车体几何中心：X+前 / Y+左 / 航向逆时针+） */
#define NAV_RADAR_OFFSET_X_MM       0.0f
#define NAV_RADAR_OFFSET_Y_MM       0.0f
#define NAV_RADAR_YAW_OFFSET_DEG    0.0f
/* 思岚雷达角度顺时针递增，地图航向逆时针递增，故默认为 -1.0 */
#define NAV_RADAR_ANGLE_SIGN        (-1.0f)

/* ==================== 4. 里程计 / OPS 定位参数 ==================== */
#define NAV_ODOM_BACKEND_ODOM1_LITE 1
#define NAV_ODOM_BACKEND_OPS_LEGACY 2

/* 切旧版 OPS 测试小车改 2，正式车用 Odom1_lite 用 1 */
#ifndef NAV_ODOM_DEFAULT_BACKEND
#define NAV_ODOM_DEFAULT_BACKEND    NAV_ODOM_BACKEND_ODOM1_LITE
#endif

#define NAV_ODOM1_LITE_BAUDRATE     921600U
#define NAV_OPS_LEGACY_BAUDRATE     115200U
#define NAV_ODOM_TIMEOUT_MS         250U

/* 定位轴符号与 XY 对调标定宏（车体局部坐标默认：X_body向前，Y_body向左） */
#define NAV_ODOM_AXIS_SWAP_XY       0
#define NAV_ODOM_AXIS_SIGN_X        1.0f
#define NAV_ODOM_AXIS_SIGN_Y        1.0f
#define NAV_ODOM_YAW_SIGN           1.0f

/* ==================== 5. 重车保守闭环动力与容差参数 ==================== */
#define NAV_CHASSIS_WHEEL_DIAMETER_MM       77.0f
#define NAV_CHASSIS_HALF_L_PLUS_W_MM        168.9f
#define NAV_CHASSIS_MAX_WHEEL_RPM           130.0f
#define NAV_CHASSIS_START_EXIT_RPM          75.0f
#define NAV_CHASSIS_STATION_EXIT_RPM        60.0f
#define NAV_CHASSIS_PARK_RPM                55.0f
#define NAV_CHASSIS_ACCEL_RPM_S             200.0f
#define NAV_CHASSIS_BRAKE_DECEL_MM_S2       750.0f
#define NAV_CHASSIS_MIN_APPROACH_RPM        5.0f

#define NAV_CHASSIS_HEADING_KP              1.4f
#define NAV_CHASSIS_HEADING_KD              0.08f
#define NAV_CHASSIS_HEADING_MAX_RPM         22.0f

/* 严格到位容差（工位对接 / 最终回库） */
#define NAV_CHASSIS_STRICT_POS_TOL_MM       4.0f
#define NAV_CHASSIS_STRICT_SPEED_TOL_MM_S   8.0f
#define NAV_CHASSIS_STRICT_YAW_TOL_DEG      1.0f
#define NAV_CHASSIS_STRICT_WZ_TOL_DEG_S     5.0f
#define NAV_CHASSIS_STRICT_SETTLE_CYCLES    6

/* 中间路点衔接容差（过节点不断停，残差留给下一段修） */
#define NAV_CHASSIS_TRANSIT_POS_TOL_MM      12.0f
#define NAV_CHASSIS_TRANSIT_SPEED_TOL_MM_S  60.0f
#define NAV_CHASSIS_TRANSIT_YAW_TOL_DEG     3.0f
#define NAV_CHASSIS_TRANSIT_WZ_TOL_DEG_S    20.0f
#define NAV_CHASSIS_TRANSIT_SETTLE_CYCLES   2

#define NAV_CHASSIS_CTRL_PERIOD_MS          20U

/* CAN 底盘 4 轮地址与极性（对照原有 yyb_move.c：ID FL=2, FR=1, RL=3, RR=4） */
#define NAV_WHEEL_CAN_ID_FL                 2
#define NAV_WHEEL_CAN_ID_FR                 1
#define NAV_WHEEL_CAN_ID_RL                 3
#define NAV_WHEEL_CAN_ID_RR                 4
#define NAV_WHEEL_DIR_SIGN_FL               1
#define NAV_WHEEL_DIR_SIGN_FR               (-1)
#define NAV_WHEEL_DIR_SIGN_RL               1
#define NAV_WHEEL_DIR_SIGN_RR               (-1)
#define NAV_CHASSIS_DRIVE_ACCEL_REG         180

/* ==================== 6. STM32F407 缓冲区与超时配置 ==================== */
#define NAV_HW_RADAR_RX_DMA_SIZE            4096U
#define NAV_HW_ODOM_RX_DMA_SIZE             512U
#define NAV_HW_START_DEBOUNCE_SAMPLES       2
#define NAV_HW_ODOM_WAIT_TIMEOUT_MS         4000U

#endif /* NAV2027_NAV_CONFIG_H */
