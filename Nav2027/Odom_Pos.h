#ifndef ODOM_POS_H
#define ODOM_POS_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ODOM_ODOM1 = ODOM_TYPE_ODOM1,   // 正式车 Odom1_lite (921600bps)
    ODOM_OPS   = ODOM_TYPE_OPS      // 测试车旧版 OPS-9 (115200bps)
} Odom_Type;

typedef enum {
    ODOM_CMD_SEND_MS   = 0x03,      // 设置发送周期 (ms)
    ODOM_CMD_REBOOT    = 0x09,      // 重启模块
    ODOM_CMD_CLEAR_POS = 0x0E,      // 清零坐标
    ODOM_CMD_WHEEL_DIA = 0x0F       // 设置轮径
} Odom_CmdId;

typedef struct {
    uint16_t seq;
    uint8_t cmd_id;
    uint8_t status;                 // 0=成功，1=参数错，2=不支持，3=失败
    uint32_t value;
    bool received;
} Odom_Ack;

/* 全局位姿与状态（对齐后，Keil Watch 直接看） */
extern float Odom_X, Odom_Y, Odom_Yaw;
extern float Odom_Vx, Odom_Vy, Odom_Wz;
extern uint32_t Odom_RxMs;
extern uint16_t Odom_Seq;
extern bool Odom_Valid, Odom_HasRaw;
extern uint32_t Odom_GoodCnt, Odom_BadCnt;
extern Odom_Ack Odom_LastAck;

void Odom_Init(Odom_Type type);                                         // 初始化里程计解析器
void Odom_SetAxis(bool swap_xy, float sign_x, float sign_y, float sign_yaw); // 自定义轴向映射
void Odom_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms);// 喂入串口字节流
bool Odom_AlignZero(float map_x, float map_y, float map_yaw);           // 软件对齐发车零点
bool Odom_IsOnline(uint32_t now_ms, uint32_t timeout_ms);               // 检查是否有效且未超时

uint16_t Odom_CalcCrc16(const uint8_t *data, uint16_t len);
uint16_t Odom_MakeCmd(uint16_t seq, uint8_t cmd_id, uint32_t value, uint8_t out[15]);

#ifdef __cplusplus
}
#endif

#endif /* ODOM_POS_H */
