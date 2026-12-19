#include "Task_Code.h"

#include <stdio.h>
#include <string.h>

static bool CheckTriplet(uint16_t code, uint8_t max_val, uint8_t out_digits[3]);

/* ==================== 1. 解析任务码与推导码垛 ==================== */

bool Task_ParseGroups(const uint16_t groups[4], Task_Info *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (groups == NULL) {
        return false;
    }

    /* 1. 拆解四组三位数：颜色 1~6 不重复，环号 1~3 不重复 */
    if (!CheckTriplet(groups[0], 6, out->raw1)   ||
        !CheckTriplet(groups[1], 3, out->place1) ||
        !CheckTriplet(groups[2], 6, out->raw2)   ||
        !CheckTriplet(groups[3], 3, out->place2)) {
        memset(out, 0, sizeof(*out));
        return false;
    }

    /* 2. 校验两批颜色集合完全一致（只是顺序打乱） */
    uint8_t mask1 = (uint8_t)((1U << out->raw1[0]) | (1U << out->raw1[1]) | (1U << out->raw1[2]));
    uint8_t mask2 = (uint8_t)((1U << out->raw2[0]) | (1U << out->raw2[1]) | (1U << out->raw2[2]));
    if (mask1 != mask2) {
        memset(out, 0, sizeof(*out));
        return false;
    }

    for (size_t i = 0; i < 4; i++) {
        out->groups[i] = groups[i];
    }

    /* 3. 记录第 1 批结束后，暂存区 1/2/3 号环底层各自是什么颜色 */
    for (size_t i = 0; i < 3; i++) {
        out->ring_color[out->place1[i] - 1] = out->raw1[i];
    }

    /* 4. 反查第 2 批每个颜色对应的底层环号，保证同色叠放 */
    for (size_t i = 0; i < 3; i++) {
        for (size_t j = 0; j < 3; j++) {
            if (out->raw1[j] == out->raw2[i]) {
                out->stack_ring[i] = out->place1[j];
                break;
            }
        }
    }

    const uint8_t *parts[4] = {out->raw1, out->place1, out->raw2, out->place2};
    size_t pos = 0;
    for (size_t g = 0; g < 4; g++) {
        for (size_t d = 0; d < 3; d++) {
            out->code_str[pos++] = (char)('0' + parts[g][d]);
        }
        if (g < 3) {
            out->code_str[pos++] = '+';
        }
    }
    out->code_str[pos] = '\0';
    out->valid = true;
    return true;
}

bool Task_ParseStr(const char *str, Task_Info *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (str == NULL) {
        return false;
    }

    /* 格式固定为 "xxx+xxx+xxx+xxx"，结尾允许空白或回车换行 */
    uint16_t groups[4] = {0};
    size_t idx = 0;
    for (size_t g = 0; g < 4; g++) {
        uint16_t val = 0;
        for (size_t d = 0; d < 3; d++) {
            char ch = str[idx++];
            if (ch < '0' || ch > '9') {
                return false;
            }
            val = (uint16_t)(val * 10 + (ch - '0'));
        }
        groups[g] = val;
        if (g < 3 && str[idx++] != '+') {
            return false;
        }
    }

    while (str[idx] != '\0') {
        char ch = str[idx++];
        if (ch != '\r' && ch != '\n' && ch != ' ' && ch != '\t') {
            return false;
        }
    }
    return Task_ParseGroups(groups, out);
}

/* ==================== 2. 统计与串口屏命令格式化 ==================== */

void Task_AddGrab(Task_Info *info, bool success)
{
    if (info == NULL) {
        return;
    }
    if (info->grab_total < 255) {
        info->grab_total++;
    }
    if (success && info->grab_ok < 255) {
        info->grab_ok++;
    }
}

void Task_AddPlace(Task_Info *info, bool success)
{
    if (info == NULL) {
        return;
    }
    if (info->place_total < 255) {
        info->place_total++;
    }
    if (success && info->place_ok < 255) {
        info->place_ok++;
    }
}

int32_t Task_FormatScreenCode(const Task_Info *info, const char *widget, char *out_buf, size_t buf_len)
{
    if (info == NULL || !info->valid || widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }
    int n = snprintf(out_buf, buf_len, "%s=\"%03u+%03u+\\r%03u+%03u\"",
                     widget,
                     (unsigned)info->groups[0], (unsigned)info->groups[1],
                     (unsigned)info->groups[2], (unsigned)info->groups[3]);
    return (n < 0 || (size_t)n >= buf_len) ? -1 : (int32_t)n;
}

int32_t Task_FormatScreenStats(const Task_Info *info, const char *widget, char *out_buf, size_t buf_len)
{
    if (info == NULL || widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }
    int n = snprintf(out_buf, buf_len, "%s=\"GRAB:%u/%u\\rPLACE:%u/%u\"",
                     widget,
                     (unsigned)info->grab_ok, (unsigned)info->grab_total,
                     (unsigned)info->place_ok, (unsigned)info->place_total);
    return (n < 0 || (size_t)n >= buf_len) ? -1 : (int32_t)n;
}

/* ==================== 3. 内部辅助函数 ==================== */

static bool CheckTriplet(uint16_t code, uint8_t max_val, uint8_t out_digits[3])
{
    if (code < 100 || code > 999) {
        return false;
    }
    uint8_t d0 = (uint8_t)(code / 100);
    uint8_t d1 = (uint8_t)((code / 10) % 10);
    uint8_t d2 = (uint8_t)(code % 10);

    if (d0 < 1 || d0 > max_val || d1 < 1 || d1 > max_val || d2 < 1 || d2 > max_val) {
        return false;
    }
    if (d0 == d1 || d0 == d2 || d1 == d2) {
        return false;
    }
    out_digits[0] = d0;
    out_digits[1] = d1;
    out_digits[2] = d2;
    return true;
}
