#ifndef ODOM_POS_H
#define ODOM_POS_H

#include <stdbool.h>
#include <stdint.h>

#include "Car_Math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 里程计协议类型：正式车 Odom1_lite 或测试车旧版 OPS-9 */
typedef enum {
    ODOM_ODOM1 = ODOM_TYPE_ODOM1,
    ODOM_OPS   = ODOM_TYPE_OPS
} Odom_Type;

/* Odom1_lite V2 常用配置命令 */
typedef enum {
    ODOM_CMD_SEND_MS   = 0x03,      // 设置发送周期 (ms)
    ODOM_CMD_REBOOT    = 0x09,      // 重启模块
    ODOM_CMD_CLEAR_POS = 0x0E,      // 清零坐标
    ODOM_CMD_WHEEL_DIA = 0x0F       // 设置轮径
} Odom_CmdId;

/* 传感器局部轴 -> 车体标准轴 (X前+, Y左+) 的映射参数 */
typedef struct {
    bool swap_xy;
    float sign_x;
    float sign_y;
    float sign_yaw;
} Odom_AxisCfg;

/* 对齐后的场地世界坐标位姿与车体速度 */
typedef struct {
    float x;                // 世界 X (mm，右上原点，向左为正)
    float y;                // 世界 Y (mm，右上原点，向下为正)
    float yaw;              // 世界航向 (-180, 180] (Y+向下为0度，逆时针为正)
    float vx;               // 车体前向速度 (mm/s)
    float vy;               // 车体左向速度 (mm/s)
    float wz;               // 绕 Z 轴角速度 (deg/s，逆时针为正)
    uint32_t rx_ms;         // 最近收到有效帧的时间 (ms)
    uint16_t seq;
    bool valid;
} Odom_Pose;

/* Odom1_lite V2 命令应答缓存 */
typedef struct {
    uint16_t seq;
    uint8_t cmd_id;
    uint8_t status;         // 0=成功，1=参数错，2=不支持，3=失败
    uint32_t value;
    bool received;
} Odom_Ack;

/* 里程计流式解析与零点对齐状态 */
typedef struct {
    Odom_Type type;
    Odom_AxisCfg axis;

    uint8_t rx_buf[72];
    uint16_t rx_len;
    uint32_t good_cnt;
    uint32_t bad_cnt;

    float raw_x;
    float raw_y;
    float raw_yaw;
    float wz_ref_yaw;
    uint32_t wz_ref_ms;
    bool has_raw;

    bool aligned;
    float align_raw_x;
    float align_raw_y;
    float align_raw_yaw;
    float align_map_x;
    float align_map_y;
    float align_map_yaw;

    Odom_Pose pose;
    Odom_Ack last_ack;
} Odom_Dev;

/**
  * 函    数：初始化里程计解析器
  * 参    数：dev  解析器结构体指针
  * 参    数：type 协议类型（ODOM_ODOM1 或 ODOM_OPS）
  * 参    数：axis 轴向映射配置；传 NULL 自动加载默认映射
  * 返 回 值：无
  */
void Odom_Init(Odom_Dev *dev, Odom_Type type, const Odom_AxisCfg *axis);

/**
  * 函    数：获取指定里程计的默认轴向映射
  * 参    数：type 协议类型
  * 参    数：axis 输出轴向配置结构体
  * 返 回 值：无
  */
void Odom_GetDefaultAxis(Odom_Type type, Odom_AxisCfg *axis);

/**
  * 函    数：流式喂入串口字节流并自动解帧更新位姿
  * 参    数：dev    解析器结构体指针
  * 参    数：data   收到的字节缓冲区
  * 参    数：len    字节长度
  * 参    数：now_ms 当前系统毫秒时间（用于估算角速度与打时间戳）
  * 返 回 值：无
  * 说    明：非阻塞，应在主循环排干 DMA 缓冲区后调用
  */
void Odom_FeedBytes(Odom_Dev *dev, const uint8_t *data, uint16_t len, uint32_t now_ms);

/**
  * 函    数：软件对齐里程计零点到指定发车位置
  * 参    数：dev     解析器结构体指针（需已收到至少 1 帧原始数据）
  * 参    数：map_x   发车点世界 X (mm)
  * 参    数：map_y   发车点世界 Y (mm)
  * 参    数：map_yaw 摆车世界航向 (deg)
  * 返 回 值：true=对齐成功，false=还未收到定位帧或指针为空
  * 说    明：纯软件换算，不依赖模块硬件清零指令是否成功
  */
bool Odom_AlignZero(Odom_Dev *dev, float map_x, float map_y, float map_yaw);

/**
  * 函    数：读取最新位姿并检查是否超时断流
  * 参    数：dev        解析器结构体指针
  * 参    数：now_ms     当前系统毫秒时间
  * 参    数：timeout_ms 允许最大未更新时长 (ms)，0 表示不检查超时
  * 参    数：out_pose   输出位姿结构体指针
  * 返 回 值：true=有效且未超时，false=无效或已超时
  */
bool Odom_GetPose(const Odom_Dev *dev, uint32_t now_ms, uint32_t timeout_ms, Odom_Pose *out_pose);

/**
  * 函    数：计算 CRC-16/CCITT-FALSE 校验码 (poly=0x1021, init=0xFFFF)
  * 参    数：data 输入字节数组
  * 参    数：len  参与校验的字节数
  * 返 回 值：16 位 CRC 结果
  */
uint16_t Odom_CalcCrc16(const uint8_t *data, uint16_t len);

/**
  * 函    数：构造 Odom1_lite V2 配置命令帧（固定 15 字节）
  * 参    数：seq    帧序号
  * 参    数：cmd_id 命令字（见 Odom_CmdId）
  * 参    数：value  32 位命令参数
  * 参    数：out    输出缓冲区（至少 15 字节）
  * 返 回 值：写入字节数（15；out 为空返回 0）
  */
uint16_t Odom_MakeCmd(uint16_t seq, uint8_t cmd_id, uint32_t value, uint8_t out[15]);

#ifdef __cplusplus
}
#endif

#endif /* ODOM_POS_H */
