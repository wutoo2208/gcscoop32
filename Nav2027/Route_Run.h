#ifndef ROUTE_RUN_H
#define ROUTE_RUN_H

/*
 * ============================================================================
 * 文 件 名：Route_Run.h
 * 模    块：全场 8 段路径跟踪执行器（单实例）
 * 说    明：串联 Map_Plan 的规划边序列与 Chassis_Ctrl 的底层位姿闭环，
 *          自动完成“移出启停蓝块 -> 节点转向/直行 -> 工位对接 -> 退回安全点 ->
 *          终局回库”的完整状态推进。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 路径跟踪状态机枚举 */
typedef enum {
    ROUTE_IDLE = 0,         // 空闲未启动
    ROUTE_EXIT_START,       // 保持摆车航向移出启停区蓝块到出口节点
    ROUTE_TURN,             // 节点处原地转向对准下一条通道边
    ROUTE_MOVE,             // 沿通道边直行至终点节点
    ROUTE_DOCK_TURN,        // 到达工位节点后转向至机械臂/相机对接朝向
    ROUTE_WAIT_ACTION,      // 停稳待命，等待上层完成扫码或抓放动作后放行
    ROUTE_LEAVE_STATION,    // 工位动作完成后保持对接朝向退回通道安全点
    ROUTE_NEXT_READY,       // 无需退库（如扫码后），准备推进下一阶段首边
    ROUTE_PARK_TURN,        // 终局到达入口节点后转正回库航向
    ROUTE_PARK_MOVE,        // 低速全向直入启停区中心停稳
    ROUTE_DONE,             // 全部 8 段任务与回库完成
    ROUTE_FAULT             // 故障停机（规划无效/边无效/底盘故障）
} Route_State;

/* 路径跟踪故障码 */
typedef enum {
    ROUTE_ERR_NONE = 0,     // 无故障
    ROUTE_ERR_PLAN,         // Map_Plan 与当前启停区不匹配或存在未规划成功的阶段
    ROUTE_ERR_EDGE,         // 边索引越界、边号不存在或起终点重合
    ROUTE_ERR_CHASSIS       // 底盘控制器报故障或出库残差越限
} Route_Fault;

/* 全局走图状态（Keil Watch 直接查看） */
extern Route_State Route_CurState;      // 当前走图状态
extern Route_Fault Route_CurFault;      // 当前故障码
extern uint8_t Route_StageIdx;          // 当前正在执行的阶段编号 (0~7)
extern uint8_t Route_DoneStage;         // 最近一次刚到达停稳的阶段编号
extern int32_t Route_CurEdge;           // 当前正在行驶的有向边号（0 表示非直行段）
extern float Route_TgtX;                // 当前下发给底盘的目标 X (mm)
extern float Route_TgtY;                // 当前下发给底盘的目标 Y (mm)
extern float Route_TgtYaw;              // 当前下发给底盘的目标 Yaw (deg)

/**
  * @brief  校验 Map_Plan 并启动全程走图（第一步移出启停区蓝块）
  * @param  无
  * @retval true=启动成功；false=规划无效或底盘拒绝接收命令
  */
bool Route_Start(void);

/**
  * @brief  每 20ms 在 Chassis_Update 之后调用，推进节点/工位状态转移
  * @param  无
  * @retval 无
  */
void Route_Step(void);

/**
  * @brief  上层工位动作完成后调用，放行车辆退回安全点并进入下一阶段
  * @param  无
  * @retval true=已放行；false=当前不处于 WAIT_ACTION 或底盘拒收命令
  */
bool Route_Continue(void);

/**
  * @brief  急停并清零路径跟踪状态
  * @param  无
  * @retval 无
  */
void Route_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* ROUTE_RUN_H */
