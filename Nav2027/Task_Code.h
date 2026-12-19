#ifndef TASK_CODE_H
#define TASK_CODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 2027 初赛 6 种物料颜色编码 */
typedef enum {
    COLOR_RED        = 1,
    COLOR_YELLOW     = 2,
    COLOR_BLUE       = 3,
    COLOR_GREEN      = 4,
    COLOR_BLACK      = 5,
    COLOR_LIGHT_BLUE = 6
} Item_Color;

/* 四组任务码解析结果与抓放统计 */
typedef struct {
    uint16_t groups[4];         // 原始 4 个三位数任务码，如 {452, 321, 254, 312}
    char code_str[16];          // 规范字符串 "452+321+254+312"

    uint8_t raw1[3];            // 第1批抓取颜色顺序 (1~6)
    uint8_t place1[3];          // 第1批粗加工/暂存圆环顺序 (1~3)
    uint8_t raw2[3];            // 第2批抓取颜色顺序 (1~6)
    uint8_t place2[3];          // 第2批粗加工圆环顺序 (1~3)
    uint8_t stack_ring[3];      // 第2批在暂存区同色码垛的目标环号 (1~3，自动推导)
    uint8_t ring_color[3];      // 暂存区 1/2/3 号环底层放置的物料颜色

    uint8_t grab_ok;
    uint8_t grab_total;
    uint8_t place_ok;
    uint8_t place_total;
    bool valid;
} Task_Info;

/**
  * 函    数：解析形如 "452+321+254+312" 的任务码字符串
  * 参    数：str  输入字符串（允许末尾带空白或换行）
  * 参    数：out  输出任务结构体（合法置 valid=true，非法清零）
  * 返 回 值：true=合法，false=格式或颜色集合不一致
  */
bool Task_ParseStr(const char *str, Task_Info *out);

/**
  * 函    数：由 4 个三位数任务码直接初始化并推导第 2 批同色码垛环号
  * 参    数：groups 4 个三位数数组
  * 参    数：out    输出任务结构体
  * 返 回 值：true=合法，false=范围非法或两批颜色集合不一致
  */
bool Task_ParseGroups(const uint16_t groups[4], Task_Info *out);

/**
  * 函    数：记录一次抓取结果（带 255 饱和防溢出）
  * 参    数：info    任务结构体指针
  * 参    数：success true=抓取成功，false=失败但计入总数
  * 返 回 值：无
  */
void Task_AddGrab(Task_Info *info, bool success);

/**
  * 函    数：记录一次放置结果（带 255 饱和防溢出）
  * 参    数：info    任务结构体指针
  * 参    数：success true=放置成功，false=失败但计入总数
  * 返 回 值：无
  */
void Task_AddPlace(Task_Info *info, bool success);

/**
  * 函    数：生成淘晶驰串口屏两行任务码命令（如 t0.txt="452+321+\r254+312"）
  * 参    数：info    已合法解析的任务结构体
  * 参    数：widget  控件属性名，如 "t0.txt"
  * 参    数：out_buf 输出字符缓冲区
  * 参    数：buf_len 缓冲区字节数
  * 返 回 值：>=0 为写入长度，-1 为参数无效或缓冲区不足
  */
int32_t Task_FormatScreenCode(const Task_Info *info, const char *widget, char *out_buf, size_t buf_len);

/**
  * 函    数：生成淘晶驰串口屏抓放统计命令（如 t1.txt="GRAB:6/6\rPLACE:6/6"）
  * 参    数：info    任务结构体指针
  * 参    数：widget  控件属性名，如 "t1.txt"
  * 参    数：out_buf 输出字符缓冲区
  * 参    数：buf_len 缓冲区字节数
  * 返 回 值：>=0 为写入长度，-1 为参数无效或缓冲区不足
  */
int32_t Task_FormatScreenStats(const Task_Info *info, const char *widget, char *out_buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* TASK_CODE_H */
