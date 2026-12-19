#ifndef TASK_CODE_H
#define TASK_CODE_H

/*
 * ============================================================================
 * 文 件 名：Task_Code.h
 * 模    块：2027 赛项四组三位数任务码解析与 HMI 显示格式化（单实例）
 * 说    明：负责解析二维码扫到的 "452+321+254+312" 四组三位数字，校验颜色
 *          与环号合法性，推导第 2 批在暂存区的同色码垛目标环号，并维护
 *          抓放成功率统计供淘晶驰串口屏刷新显示。
 * ============================================================================
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 物料颜色编码（1~6 对应赛题六色物料） */
typedef enum {
    COLOR_RED        = 1,           // 1 = 红
    COLOR_YELLOW     = 2,           // 2 = 黄
    COLOR_BLUE       = 3,           // 3 = 蓝
    COLOR_GREEN      = 4,           // 4 = 绿
    COLOR_BLACK      = 5,           // 5 = 黑
    COLOR_LIGHT_BLUE = 6            // 6 = 浅蓝
} Item_Color;

/* 当前局任务码解析结果与抓放统计结构体 */
typedef struct {
    uint16_t groups[4];             // 原始 4 个三位数任务码，如 {452, 321, 254, 312}
    char code_str[16];              // 规范化字符串 "452+321+254+312"（含结束符共 16B）

    uint8_t raw1[3];                // 第 1 批在原料转盘的抓取颜色顺序 (1~6)
    uint8_t place1[3];              // 第 1 批在粗加工/暂存区的圆环编号顺序 (1~3)
    uint8_t raw2[3];                // 第 2 批在原料转盘的抓取颜色顺序 (1~6)
    uint8_t place2[3];              // 第 2 批在粗加工区的圆环编号顺序 (1~3)
    uint8_t stack_ring[3];          // 第 2 批在暂存区执行同色码垛的目标环号 (1~3)
    uint8_t ring_color[3];          // 暂存区 1/2/3 号环底层放置的颜色编号 (1~6)

    uint8_t grab_ok;                // 成功抓取次数
    uint8_t grab_total;             // 总计执行抓取次数
    uint8_t place_ok;               // 成功放置次数
    uint8_t place_total;            // 总计执行放置次数
    bool valid;                     // 当前任务码是否已通过全部合法性校验
} Task_Info;

/* 全局当前任务码与抓放统计（Keil Watch 直接查看） */
extern Task_Info Task_Cur;

/**
  * @brief  解析 ASCII 任务码字符串（如 "452+321+254+312"）
  * @param  str 以 '\0' 结尾的任务码字符串（允许尾部带空白/换行）
  * @retval true=解析且校验通过；false=格式或规则非法
  */
bool Task_ParseStr(const char *str);

/**
  * @brief  解析 4 组三位数整数任务码
  * @param  groups 长度 4 的数组 {raw1, place1, raw2, place2}
  * @retval true=解析且校验通过；false=数值非法或两批颜色集合不一致
  */
bool Task_ParseGroups(const uint16_t groups[4]);

/**
  * @brief  记录一次抓取动作结果（上限钳位 255 防溢出）
  * @param  success true=抓取成功，false=抓取失败
  * @retval 无
  */
void Task_AddGrab(bool success);

/**
  * @brief  记录一次放置动作结果（上限钳位 255 防溢出）
  * @param  success true=放置成功，false=放置失败
  * @retval 无
  */
void Task_AddPlace(bool success);

/**
  * @brief  生成刷新淘晶驰串口屏任务码控件的文本指令
  * @param  widget  控件属性名，如 "t0.txt"
  * @param  out_buf 输出字符串缓冲
  * @param  buf_len 输出缓冲大小
  * @retval 写入字符数（不含 '\0'）；失败或越界返回 -1
  */
int32_t Task_FormatScreenCode(const char *widget, char *out_buf, size_t buf_len);

/**
  * @brief  生成刷新淘晶驰串口屏抓放统计控件的文本指令
  * @param  widget  控件属性名，如 "t1.txt"
  * @param  out_buf 输出字符串缓冲
  * @param  buf_len 输出缓冲大小
  * @retval 写入字符数（不含 '\0'）；失败或越界返回 -1
  */
int32_t Task_FormatScreenStats(const char *widget, char *out_buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* TASK_CODE_H */
