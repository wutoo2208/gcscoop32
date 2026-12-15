#ifndef NAV2027_TASK_2027_H
#define NAV2027_TASK_2027_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初赛 6 种物料颜色编码（与任务码第 1、3 组数字一一对应） */
typedef enum {
    TASK2027_COLOR_RED        = 1,
    TASK2027_COLOR_YELLOW     = 2,
    TASK2027_COLOR_BLUE       = 3,
    TASK2027_COLOR_GREEN      = 4,
    TASK2027_COLOR_BLACK      = 5,
    TASK2027_COLOR_LIGHT_BLUE = 6
} task2027_color_t;

/** 2027 赛制四组任务码解析结果与抓放统计 */
typedef struct {
    uint16_t raw_groups[4];          /* 原始 4 个三位数任务码 */
    char code_text[16];              /* 规范文本 "452+321+254+312" + '\0' */

    /* 第 1 批：颜色顺序 (1~6) 与 粗加工/暂存放置圆环顺序 (1~3) */
    uint8_t raw_batch1[3];
    uint8_t proc_storage_batch1[3];

    /* 第 2 批：颜色顺序 (1~6)、粗加工放置圆环顺序 (1~3) 与 暂存区同色码垛环号 (1~3) */
    uint8_t raw_batch2[3];
    uint8_t proc_batch2[3];
    uint8_t storage_batch2_rings[3];

    /* 暂存区 1/2/3 号圆环底层放好的物料颜色（供视觉按目标色识别码垛点） */
    uint8_t storage_ring_color[3];

    /* 抓取与放置成功统计（赛后淘晶驰串口屏显示，规则 P23） */
    uint8_t grab_ok_count;
    uint8_t grab_total_count;
    uint8_t place_ok_count;
    uint8_t place_total_count;

    bool valid;
} task2027_mission_t;

/**
 * @brief  解析形如 "452+321+254+312" 的四组任务码字符串并推导第 2 批同色叠放环号。
 * @param  qr_str 输入任务码字符串（允许尾部带空白或回车换行）。
 * @param  out    非空输出结构体；合法时写入解析结果并置 out->valid=true，非法时清零。
 * @return true 解析合法；false 字符串格式、颜色集合一致性或圆环范围不合法。
 * @note   非阻塞；可在任意上下文调用。
 */
bool task2027_parse_qr_string(const char *qr_str, task2027_mission_t *out);

/**
 * @brief  直接由 4 个三位数任务码（如 {452, 321, 254, 312}）初始化任务并推导同色码垛环号。
 * @param  groups 包含 4 个三位数的输入数组。
 * @param  out    非空输出结构体。
 * @return true 校验并推导成功；false 参数非法或两批颜色集合不一致。
 * @note   非阻塞。
 */
bool task2027_parse_groups(const uint16_t groups[4], task2027_mission_t *out);

/**
 * @brief  记录一次抓取动作结果（带饱和累加保护）。
 * @param  mission 任务状态结构体指针。
 * @param  success true 表示抓取成功，false 表示抓取失败但计入总次数。
 * @note   非阻塞。
 */
void task2027_record_grab(task2027_mission_t *mission, bool success);

/**
 * @brief  记录一次放置动作结果（带饱和累加保护）。
 * @param  mission 任务状态结构体指针。
 * @param  success true 表示放置成功，false 表示放置失败但计入总次数。
 * @note   非阻塞。
 */
void task2027_record_place(task2027_mission_t *mission, bool success);

/**
 * @brief  生成淘晶驰串口屏两行显示的 4 组任务码命令（如 t0.txt="452+321+\r254+312"）。
 * @param  mission 已合法解析的任务结构体。
 * @param  widget  屏幕控件属性名（例如 "t0.txt"）。
 * @param  out_buf 输出字符缓冲区。
 * @param  buf_len 缓冲区字节容量。
 * @return >= 0 为实际写入字符数（不含 '\0'）；-1 表示参数非法或缓冲区容量不足。
 * @note   非阻塞；串口屏工程对应控件字高应不小于 12mm。
 */
int32_t task2027_format_hmi_task_code(const task2027_mission_t *mission,
                                      const char *widget,
                                      char *out_buf,
                                      size_t buf_len);

/**
 * @brief  生成淘晶驰串口屏抓放统计摘要命令（如 t1.txt="GRAB:6/6\rPLACE:6/6"）。
 * @param  mission 任务结构体指针。
 * @param  widget  屏幕控件属性名（例如 "t1.txt"）。
 * @param  out_buf 输出字符缓冲区。
 * @param  buf_len 缓冲区字节容量。
 * @return >= 0 为写入字符数（不含 '\0'）；-1 表示参数非法或缓冲区不足。
 * @note   非阻塞。
 */
int32_t task2027_format_hmi_summary(const task2027_mission_t *mission,
                                    const char *widget,
                                    char *out_buf,
                                    size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_TASK_2027_H */
