#ifndef MISSION_2027_H
#define MISSION_2027_H

/*
 * ============================================================================
 * 文 件 名：Mission_2027.h
 * 模    块：2027 智能搬运赛项整机顶层流程编排（单实例）
 * 说    明：提供两套调用方式：
 *          1) 实车顺叙模式 Mission_Run()：从上往下按比赛顺序读懂整局流程，
 *             方便直接往 Station_* 工位函数里填机械臂/视觉代码。
 *          2) 非阻塞单步模式 Mission_Init() + Mission_Step20ms()：
 *             供 PC 端 Sim Studio 与 C99 自动化测试逐帧驱动仿真。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 顶层任务状态枚举 */
typedef enum {
    MISSION_IDLE = 0,       // 空闲未初始化
    MISSION_WAIT_START,     // 等待拨码选区并按下 PC9 唯一启动键
    MISSION_WAIT_ODOM,      // 等候里程计首帧上线并对齐发车零点
    MISSION_SCAN_LIDAR,     // 原地扫障 12 圈（4.5s 超时自动降级无障发车）
    MISSION_PLAN_PATH,      // 运行 A* 规划全场 8 段路径并启动走图
    MISSION_RUNNING,        // 闭环行驶与工位动作执行中
    MISSION_DONE,           // 全场搬运及终局回库圆满完成
    MISSION_FAULT           // 故障急停（LED2 快闪报警）
} Mission_State;

/* 顶层故障原因码 */
typedef enum {
    MISSION_ERR_NONE = 0,   // 无故障
    MISSION_ERR_ODOM,       // 里程计上线超时或运行中断链
    MISSION_ERR_NO_PATH,    // 障碍柱封死必经通道，A* 无可行解
    MISSION_ERR_ROUTE       // 路径跟踪器或底盘控制器报故障
} Mission_Fault;

/* 可选工位回调（仅非阻塞单步仿真用；实车顺叙模式直接在 Mission_Run 内写动作） */
typedef bool (*Mission_StationFn)(uint8_t stage);

/* 全局可观测任务状态（Keil Watch 直接查看） */
extern Mission_State Mission_CurState;          // 当前顶层任务状态
extern Mission_Fault Mission_CurFault;          // 当前故障码
extern uint8_t Mission_StartZone;               // 本局选中的启停区 (1/2)
extern bool Mission_UseLidar;                   // 本局是否启用雷达原地扫障
extern int32_t Mission_ObsGrids[MAP_GRID_NUM];  // 锁定的障碍格列表 (0~24)
extern int32_t Mission_ObsCnt;                  // 锁定的障碍格个数

/* ==================== 实车顺叙入口（零指针，从上往下读） ==================== */

/**
  * @brief  运行 2027 赛项完整主流程（阻塞式剧本，供 main.c 直接调用）
  * @param  无
  * @retval 无（结束或故障后在心跳灯循环中保持安全停机）
  */
void Mission_Run(void);

/**
  * @brief  阶段 1：等待拨码选区、唯一启动键按下并完成里程计零点对齐
  * @param  无
  * @retval true=对齐完成可进入扫障/规划；false=里程计超时等故障
  */
bool Mission_WaitStartAndAlign(void);

/**
  * @brief  阶段 2：完成雷达原地扫障（或超时降级）并规划全场 8 段路径
  * @param  无
  * @retval true=规划完成且已使能电机起动；false=无可行路径或故障
  */
bool Mission_ScanAndPlan(void);

/**
  * @brief  阶段 3：闭环行驶直至抵达指定任务阶段并稳停
  * @param  stage 目标阶段编号 (Stage_Id)
  * @retval true=已安全抵达停稳；false=断链/故障
  */
bool Mission_DriveToStage(Stage_Id stage);

/* ==================== 非阻塞单步接口（PC 仿真与测试用） ==================== */

/**
  * @brief  初始化整机导航各子模块与板级外设
  * @param  station_cb 非阻塞模式工位动作完成回调（顺叙模式传 NULL）
  * @retval 无
  */
void Mission_Init(Mission_StationFn station_cb);

/**
  * @brief  非阻塞推进一次 20ms 顶层任务状态机
  * @param  now_ms 当前系统毫秒时间戳
  * @retval 无
  */
void Mission_Step20ms(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* MISSION_2027_H */
