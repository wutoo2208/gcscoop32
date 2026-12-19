#include "Task_Code.h"

#include <stdio.h>
#include <string.h>

/* 全局唯一当前局任务码与抓放统计对象 */
Task_Info Task_Cur;

/* 内部辅助函数：校验单个三位数各位范围与互不重复 */
static bool CheckTriplet(uint16_t code, uint8_t max_val, uint8_t out_digits[3]);

/**
  * 函    数：解析 4 组三位数任务码并推导码垛映射
  * 参    数：groups 四组数字 {第1批颜色, 第1批环号, 第2批颜色, 第2批环号}
  * 返 回 值：true=校验通过并已填入 Task_Cur；false=非法并已清零 Task_Cur
  */
bool Task_ParseGroups(const uint16_t groups[4])
{
    memset(&Task_Cur, 0, sizeof(Task_Cur));             // 先清零避免残留上一局脏数据
    if (groups == NULL) {
        return false;
    }

    /* 1. 拆解四组三位数：颜色组各位 1~6 且互异，环号组各位 1~3 且互异 */
    if (!CheckTriplet(groups[0], 6, Task_Cur.raw1)   || // 第 1 批抓取颜色
        !CheckTriplet(groups[1], 3, Task_Cur.place1) || // 第 1 批放置环号
        !CheckTriplet(groups[2], 6, Task_Cur.raw2)   || // 第 2 批抓取颜色
        !CheckTriplet(groups[3], 3, Task_Cur.place2)) { // 第 2 批粗加工环号
        memset(&Task_Cur, 0, sizeof(Task_Cur));
        return false;
    }

    /* 2. 用位掩码校验两批抓取的颜色集合必须完全相同（顺序可不同） */
    uint8_t mask1 = (uint8_t)((1U << Task_Cur.raw1[0]) | (1U << Task_Cur.raw1[1]) | (1U << Task_Cur.raw1[2]));
    uint8_t mask2 = (uint8_t)((1U << Task_Cur.raw2[0]) | (1U << Task_Cur.raw2[1]) | (1U << Task_Cur.raw2[2]));
    if (mask1 != mask2) {
        memset(&Task_Cur, 0, sizeof(Task_Cur));         // 颜色集合不一致，判定扫码错码
        return false;
    }

    /* 保存原始 4 组整数，供串口屏格式化直接输出 */
    for (size_t i = 0; i < 4; i++) {
        Task_Cur.groups[i] = groups[i];
    }

    /* 3. 记录暂存区 1/2/3 号环底层放置的颜色（下标 0~2 对应环号 1~3） */
    for (size_t i = 0; i < 3; i++) {
        Task_Cur.ring_color[Task_Cur.place1[i] - 1] = Task_Cur.raw1[i];
    }

    /* 4. 反查第 2 批每个颜色对应的同色底层环号，用于暂存区同色码垛 */
    for (size_t i = 0; i < 3; i++) {
        for (size_t j = 0; j < 3; j++) {
            if (Task_Cur.raw1[j] == Task_Cur.raw2[i]) {
                Task_Cur.stack_ring[i] = Task_Cur.place1[j]; // 与第 1 批该颜色落环保持一致
                break;
            }
        }
    }

    /* 5. 按已校验数字逐位拼出 "xxx+xxx+xxx+xxx"（避免 GCC format-truncation 告警） */
    const uint8_t *parts[4] = {Task_Cur.raw1, Task_Cur.place1, Task_Cur.raw2, Task_Cur.place2};
    size_t pos = 0;
    for (size_t g = 0; g < 4; g++) {
        for (size_t d = 0; d < 3; d++) {
            Task_Cur.code_str[pos++] = (char)('0' + parts[g][d]); // 数字转 ASCII 字符
        }
        if (g < 3) {
            Task_Cur.code_str[pos++] = '+';             // 组间插入加号分隔符
        }
    }
    Task_Cur.code_str[pos] = '\0';                      // 字符串结束符
    Task_Cur.valid = true;                              // 置位有效标志
    return true;
}

/**
  * 函    数：解析 ASCII 字符串格式的任务码
  * 参    数：str 格式固定为 "ddd+ddd+ddd+ddd"（末尾允许空格/制表/换行）
  * 返 回 值：true=解析且校验成功；false=格式错误或内容非法
  */
bool Task_ParseStr(const char *str)
{
    memset(&Task_Cur, 0, sizeof(Task_Cur));             // 先清零全局结构
    if (str == NULL) {
        return false;
    }

    uint16_t groups[4] = {0};
    size_t idx = 0;
    /* 1. 依次读取 4 组三位十进制数与 3 个 '+' 分隔符 */
    for (size_t g = 0; g < 4; g++) {
        uint16_t val = 0;
        for (size_t d = 0; d < 3; d++) {
            char ch = str[idx++];
            if (ch < '0' || ch > '9') {                 // 非数字字符直接判错
                return false;
            }
            val = (uint16_t)(val * 10 + (ch - '0'));    // 十进制累乘累加
        }
        groups[g] = val;
        if (g < 3 && str[idx++] != '+') {               // 前三组后必须紧跟 '+'
            return false;
        }
    }
    /* 2. 校验末尾只允许空白或换行符（兼容扫码模块自带 \r\n） */
    while (str[idx] != '\0') {
        char ch = str[idx++];
        if (ch != '\r' && ch != '\n' && ch != ' ' && ch != '\t') {
            return false;
        }
    }
    /* 3. 复用数值组校验与码垛推导逻辑 */
    return Task_ParseGroups(groups);
}

/**
  * 函    数：抓取统计加 1
  * 参    数：success true=抓取成功；false=抓取失败
  * 返 回 值：无
  */
void Task_AddGrab(bool success)
{
    if (Task_Cur.grab_total < 255) Task_Cur.grab_total++;   // 饱和自增防 uint8_t 回绕
    if (success && Task_Cur.grab_ok < 255) Task_Cur.grab_ok++;
}

/**
  * 函    数：放置统计加 1
  * 参    数：success true=放置成功；false=放置失败
  * 返 回 值：无
  */
void Task_AddPlace(bool success)
{
    if (Task_Cur.place_total < 255) Task_Cur.place_total++; // 饱和自增防 uint8_t 回绕
    if (success && Task_Cur.place_ok < 255) Task_Cur.place_ok++;
}

/**
  * 函    数：格式化淘晶驰串口屏任务码显示指令
  * 参    数：widget 控件属性名；out_buf 输出缓冲；buf_len 缓冲字节数
  * 返 回 值：写入字节数（不含 '\0'），失败返回 -1
  */
int32_t Task_FormatScreenCode(const char *widget, char *out_buf, size_t buf_len)
{
    if (!Task_Cur.valid || widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }
    /* 用 \\r 在淘晶驰文本框内换行，格式如 t0.txt="452+321+\r254+312" */
    int n = snprintf(out_buf, buf_len, "%s=\"%03u+%03u+\\r%03u+%03u\"",
                     widget,
                     (unsigned)Task_Cur.groups[0], (unsigned)Task_Cur.groups[1],
                     (unsigned)Task_Cur.groups[2], (unsigned)Task_Cur.groups[3]);
    return (n < 0 || (size_t)n >= buf_len) ? -1 : (int32_t)n;
}

/**
  * 函    数：格式化淘晶驰串口屏抓放统计显示指令
  * 参    数：widget 控件属性名；out_buf 输出缓冲；buf_len 缓冲字节数
  * 返 回 值：写入字节数（不含 '\0'），失败返回 -1
  */
int32_t Task_FormatScreenStats(const char *widget, char *out_buf, size_t buf_len)
{
    if (widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }
    /* 输出如 t1.txt="GRAB:6/6\rPLACE:6/6" */
    int n = snprintf(out_buf, buf_len, "%s=\"GRAB:%u/%u\\rPLACE:%u/%u\"",
                     widget,
                     (unsigned)Task_Cur.grab_ok, (unsigned)Task_Cur.grab_total,
                     (unsigned)Task_Cur.place_ok, (unsigned)Task_Cur.place_total);
    return (n < 0 || (size_t)n >= buf_len) ? -1 : (int32_t)n;
}

/**
  * 函    数：拆解并校验单个三位任务码数字
  * 参    数：code 原始三位整数；max_val 每位允许最大值 (颜色6/环号3)；out_digits 输出百十个位
  * 返 回 值：true=合法且三位互异；false=越界或重复
  */
static bool CheckTriplet(uint16_t code, uint8_t max_val, uint8_t out_digits[3])
{
    if (code < 100 || code > 999) {                     // 必须是正三位数
        return false;
    }
    uint8_t d0 = (uint8_t)(code / 100);                 // 百位
    uint8_t d1 = (uint8_t)((code / 10) % 10);           // 十位
    uint8_t d2 = (uint8_t)(code % 10);                  // 个位
    if (d0 < 1 || d0 > max_val || d1 < 1 || d1 > max_val || d2 < 1 || d2 > max_val) {
        return false;                                   // 任一位不在 [1, max_val]
    }
    if (d0 == d1 || d0 == d2 || d1 == d2) {
        return false;                                   // 同一组内禁止出现重复数字
    }
    out_digits[0] = d0;
    out_digits[1] = d1;
    out_digits[2] = d2;
    return true;
}
