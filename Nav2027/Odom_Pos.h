#ifndef ODOM_POS_H
#define ODOM_POS_H

/*
 * ============================================================================
 * 文 件 名：Odom_Pos.h
 * 模    块：全场定位里程计双协议解析器（单实例）
 * 说    明：同时兼容正式车 Odom1_lite (V2 协议, 921600bps) 与测试车旧版 OPS-9
 *          (28 字节浮点协议, 115200bps)。解析结果直接存入下列全局变量，
 *          可在 Keil Watch 窗口中实时查看位姿、速度与收包统计。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 定位模块协议类型枚举 */
typedef enum {
    ODOM_ODOM1 = ODOM_TYPE_ODOM1,   // 正式车 Odom1_lite（921600bps，CRC16 校验）
    ODOM_OPS   = ODOM_TYPE_OPS      // 测试车旧版 OPS-9（115200bps，固定 28 字节浮点帧）
} Odom_Type;

/* Odom1_lite V2 下行配置命令字枚举 */
typedef enum {
    ODOM_CMD_SEND_MS   = 0x03,      // 设置主动上报周期 (ms)
    ODOM_CMD_REBOOT    = 0x09,      // 软重启定位模块
    ODOM_CMD_CLEAR_POS = 0x0E,      // 模块内部坐标清零
    ODOM_CMD_WHEEL_DIA = 0x0F       // 配置测速轮直径参数
} Odom_CmdId;

/* Odom1_lite V2 命令应答帧 (0x11) 解析结果 */
typedef struct {
    uint16_t seq;                   // 对应下行命令的请求序号
    uint8_t cmd_id;                 // 应答对应的命令字
    uint8_t status;                 // 执行状态：0=成功，1=参数错，2=不支持，3=失败
    uint32_t value;                 // 返回的参数值或错误码
    bool received;                  // 是否已收到过有效应答帧
} Odom_Ack;

/* 全局位姿与状态（对齐后为世界坐标，Keil Watch 直接观察） */
extern float Odom_X;                // 地图世界 X 坐标 (mm)
extern float Odom_Y;                // 地图世界 Y 坐标 (mm)
extern float Odom_Yaw;              // 地图世界航向角 (deg, (-180,180])
extern float Odom_Vx;               // 车体局部前向速度 (mm/s)
extern float Odom_Vy;               // 车体局部左向速度 (mm/s)
extern float Odom_Wz;               // 车体绕竖直轴角速度 (deg/s, 逆时针为正)
extern uint32_t Odom_RxMs;          // 最近一次收到有效遥测帧的时间戳 (ms)
extern uint16_t Odom_Seq;           // 最近一帧遥测序号（OPS 用好包计数低 16 位）
extern bool Odom_Valid;             // 是否已至少收到过 1 帧有效定位数据
extern bool Odom_HasRaw;            // 是否已缓存过原始坐标（软件校零前提）
extern uint32_t Odom_GoodCnt;       // 累计通过校验的完整帧数
extern uint32_t Odom_BadCnt;        // 累计校验失败或丢弃溢出字节计数
extern Odom_Ack Odom_LastAck;       // 最近一次收到的 V2 命令应答

/**
  * @brief  初始化里程计解析器与默认轴向映射
  * @param  type 协议类型（ODOM_ODOM1 或 ODOM_OPS）
  * @retval 无
  */
void Odom_Init(Odom_Type type);

/**
  * @brief  手动覆盖定位芯片局部轴向映射关系
  * @param  swap_xy  是否交换模块 X/Y 轴
  * @param  sign_x   映射后前向 X 符号 (+1/-1)
  * @param  sign_y   映射后左向 Y 符号 (+1/-1)
  * @param  sign_yaw 航向角符号 (+1/-1)
  * @retval 无
  */
void Odom_SetAxis(bool swap_xy, float sign_x, float sign_y, float sign_yaw);

/**
  * @brief  喂入串口或 DMA 接收到的原始字节流并尝试解帧
  * @param  data   输入字节缓冲指针
  * @param  len    本次喂入字节数
  * @param  now_ms 当前系统时间戳 (ms)
  * @retval 无
  */
void Odom_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms);

/**
  * @brief  以当前原始位姿为基准，软件对齐发车点世界坐标与朝向
  * @param  map_x   当前车中心对应的地图世界 X (mm)
  * @param  map_y   当前车中心对应的地图世界 Y (mm)
  * @param  map_yaw 当前车头对应的地图世界航向 (deg)
  * @retval true=对齐成功；false=尚未收到任何原始定位帧
  */
bool Odom_AlignZero(float map_x, float map_y, float map_yaw);

/**
  * @brief  检查定位数据是否有效且未超过断链超时时间
  * @param  now_ms     当前系统时间戳 (ms)
  * @param  timeout_ms 允许最大静默时间 (ms)，传 0 表示只判 Valid
  * @retval true=在线；false=离线或超时
  */
bool Odom_IsOnline(uint32_t now_ms, uint32_t timeout_ms);

/**
  * @brief  计算 CRC16-CCITT (多项式 0x1021，初值 0xFFFF)
  * @param  data 参与校验的字节数组指针
  * @param  len  字节长度
  * @retval 16 位 CRC 校验值
  */
uint16_t Odom_CalcCrc16(const uint8_t *data, uint16_t len);

/**
  * @brief  构造 Odom1_lite V2 下行配置命令帧（固定 15 字节）
  * @param  seq    命令序号
  * @param  cmd_id 命令字（Odom_CmdId）
  * @param  value  32 位无符号参数值
  * @param  out    输出缓冲，至少 15 字节
  * @retval 实际写入字节数（成功返回 15，空指针返回 0）
  */
uint16_t Odom_MakeCmd(uint16_t seq, uint8_t cmd_id, uint32_t value, uint8_t out[15]);

#ifdef __cplusplus
}
#endif

#endif /* ODOM_POS_H */
