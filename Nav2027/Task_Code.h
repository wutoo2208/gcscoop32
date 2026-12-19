#ifndef TASK_CODE_H
#define TASK_CODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    COLOR_RED        = 1,
    COLOR_YELLOW     = 2,
    COLOR_BLUE       = 3,
    COLOR_GREEN      = 4,
    COLOR_BLACK      = 5,
    COLOR_LIGHT_BLUE = 6
} Item_Color;

typedef struct {
    uint16_t groups[4];         // 原始 4 个三位数任务码，如 {452, 321, 254, 312}
    char code_str[16];          // 规范字符串 "452+321+254+312"

    uint8_t raw1[3];            // 第1批抓取颜色顺序 (1~6)
    uint8_t place1[3];          // 第1批粗加工/暂存圆环顺序 (1~3)
    uint8_t raw2[3];            // 第2批抓取颜色顺序 (1~6)
    uint8_t place2[3];          // 第2批粗加工圆环顺序 (1~3)
    uint8_t stack_ring[3];      // 第2批在暂存区同色码垛的目标环号 (1~3)
    uint8_t ring_color[3];      // 暂存区 1/2/3 号环底层放置颜色

    uint8_t grab_ok, grab_total;
    uint8_t place_ok, place_total;
    bool valid;
} Task_Info;

/* 全局当前任务码与抓放统计（Keil Watch 直接看） */
extern Task_Info Task_Cur;

bool Task_ParseStr(const char *str);                                    // 解析 "452+321+254+312"
bool Task_ParseGroups(const uint16_t groups[4]);                        // 解析 4 组三位数
void Task_AddGrab(bool success);                                        // 抓取计数 +1
void Task_AddPlace(bool success);                                       // 放置计数 +1
int32_t Task_FormatScreenCode(const char *widget, char *out_buf, size_t buf_len);
int32_t Task_FormatScreenStats(const char *widget, char *out_buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* TASK_CODE_H */
