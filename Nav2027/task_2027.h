#ifndef NAV2027_TASK_2027_H
#define NAV2027_TASK_2027_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 初赛 6 种物料颜色编码 */
#define TASK2027_COLOR_RED          1U
#define TASK2027_COLOR_YELLOW       2U
#define TASK2027_COLOR_BLUE         3U
#define TASK2027_COLOR_GREEN        4U
#define TASK2027_COLOR_BLACK        5U
#define TASK2027_COLOR_LIGHT_BLUE   6U

typedef struct {
    /* 原始四组 3 位数任务码及文本 */
    uint16_t raw_groups[4];
    char code_text[16];             /* 固定格式 "452+321+254+312" + '\0' */

    /* 第 1 批：颜色顺序 (1~6) 与 粗加工/暂存放置圆环顺序 (1~3) */
    uint8_t raw_batch1[3];
    uint8_t proc_storage_batch1[3];

    /* 第 2 批：颜色顺序 (1~6)、粗加工放置圆环顺序 (1~3) 与 暂存区同色码垛环号 (1~3) */
    uint8_t raw_batch2[3];
    uint8_t proc_batch2[3];
    uint8_t storage_batch2_rings[3];

    /* 暂存区 1/2/3 号圆环底层放好的物料颜色（用于视觉按目标颜色识别码垛点） */
    uint8_t storage_ring_color[3];

    /* 抓取与放置成功计数（赛后 HMI 清晰显示，Rule P23） */
    uint8_t grab_ok_count;
    uint8_t grab_total_count;
    uint8_t place_ok_count;
    uint8_t place_total_count;

    uint8_t valid;
} task2027_mission_t;

/*
 * 解析形如 "452+321+254+312" 的 4 组任务码字符串：
 * - 第 1、3 组为 1~6 不重复颜色号，且两批包含完全相同的 3 种颜色；
 * - 第 2、4 组为 1~3 不重复圆环号；
 * - 自动推导第二批在暂存区的同色叠放目标圆环 storage_batch2_rings[]。
 * 合法返回 1 并置 out->valid=1；非法返回 0 并清空 out。
 */
uint8_t task2027_parse_qr_string(const char *qr_str, task2027_mission_t *out);

/* 直接由 4 个三位数（如 {452, 321, 254, 312}）初始化任务并推导同色码垛环号 */
uint8_t task2027_parse_groups(const uint16_t groups[4], task2027_mission_t *out);

/* 记录抓取/放置完成计数（满值保护不溢出） */
void task2027_record_grab(task2027_mission_t *mission, uint8_t success);
void task2027_record_place(task2027_mission_t *mission, uint8_t success);

/*
 * 生成淘晶驰串口屏完整 4 组任务码指令（两行防截断，字高需在屏工程设为>=12mm）
 * 例：widget="t0.txt" -> 输出 `t0.txt="452+321+\r254+312"`（写入字符数不含'\0'）
 */
int32_t task2027_format_hmi_task_code(const task2027_mission_t *mission,
                                      const char *widget,
                                      char *out_buf,
                                      size_t buf_len);

/* 生成抓取/放置成功统计指令（例 `t1.txt="Grab:10\rPlace:11"` 或 ASCII 状态） */
int32_t task2027_format_hmi_summary(const task2027_mission_t *mission,
                                    const char *widget,
                                    char *out_buf,
                                    size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* NAV2027_TASK_2027_H */
