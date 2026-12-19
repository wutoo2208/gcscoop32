#include "Task_Code.h"

#include <stdio.h>
#include <string.h>

Task_Info Task_Cur;

static bool CheckTriplet(uint16_t code, uint8_t max_val, uint8_t out_digits[3]);

bool Task_ParseGroups(const uint16_t groups[4])
{
    memset(&Task_Cur, 0, sizeof(Task_Cur));
    if (groups == NULL) {
        return false;
    }

    /* 1. 拆解四组三位数：颜色 1~6 不重复，环号 1~3 不重复 */
    if (!CheckTriplet(groups[0], 6, Task_Cur.raw1)   ||
        !CheckTriplet(groups[1], 3, Task_Cur.place1) ||
        !CheckTriplet(groups[2], 6, Task_Cur.raw2)   ||
        !CheckTriplet(groups[3], 3, Task_Cur.place2)) {
        memset(&Task_Cur, 0, sizeof(Task_Cur));
        return false;
    }

    /* 2. 校验两批颜色集合完全一致 */
    uint8_t mask1 = (uint8_t)((1U << Task_Cur.raw1[0]) | (1U << Task_Cur.raw1[1]) | (1U << Task_Cur.raw1[2]));
    uint8_t mask2 = (uint8_t)((1U << Task_Cur.raw2[0]) | (1U << Task_Cur.raw2[1]) | (1U << Task_Cur.raw2[2]));
    if (mask1 != mask2) {
        memset(&Task_Cur, 0, sizeof(Task_Cur));
        return false;
    }

    for (size_t i = 0; i < 4; i++) {
        Task_Cur.groups[i] = groups[i];
    }

    /* 3. 记录暂存区 1/2/3 号环底层颜色，并反查第 2 批同色码垛环号 */
    for (size_t i = 0; i < 3; i++) {
        Task_Cur.ring_color[Task_Cur.place1[i] - 1] = Task_Cur.raw1[i];
    }
    for (size_t i = 0; i < 3; i++) {
        for (size_t j = 0; j < 3; j++) {
            if (Task_Cur.raw1[j] == Task_Cur.raw2[i]) {
                Task_Cur.stack_ring[i] = Task_Cur.place1[j];
                break;
            }
        }
    }

    const uint8_t *parts[4] = {Task_Cur.raw1, Task_Cur.place1, Task_Cur.raw2, Task_Cur.place2};
    size_t pos = 0;
    for (size_t g = 0; g < 4; g++) {
        for (size_t d = 0; d < 3; d++) {
            Task_Cur.code_str[pos++] = (char)('0' + parts[g][d]);
        }
        if (g < 3) {
            Task_Cur.code_str[pos++] = '+';
        }
    }
    Task_Cur.code_str[pos] = '\0';
    Task_Cur.valid = true;
    return true;
}

bool Task_ParseStr(const char *str)
{
    memset(&Task_Cur, 0, sizeof(Task_Cur));
    if (str == NULL) {
        return false;
    }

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
    return Task_ParseGroups(groups);
}

void Task_AddGrab(bool success)
{
    if (Task_Cur.grab_total < 255) Task_Cur.grab_total++;
    if (success && Task_Cur.grab_ok < 255) Task_Cur.grab_ok++;
}

void Task_AddPlace(bool success)
{
    if (Task_Cur.place_total < 255) Task_Cur.place_total++;
    if (success && Task_Cur.place_ok < 255) Task_Cur.place_ok++;
}

int32_t Task_FormatScreenCode(const char *widget, char *out_buf, size_t buf_len)
{
    if (!Task_Cur.valid || widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }
    int n = snprintf(out_buf, buf_len, "%s=\"%03u+%03u+\\r%03u+%03u\"",
                     widget,
                     (unsigned)Task_Cur.groups[0], (unsigned)Task_Cur.groups[1],
                     (unsigned)Task_Cur.groups[2], (unsigned)Task_Cur.groups[3]);
    return (n < 0 || (size_t)n >= buf_len) ? -1 : (int32_t)n;
}

int32_t Task_FormatScreenStats(const char *widget, char *out_buf, size_t buf_len)
{
    if (widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }
    int n = snprintf(out_buf, buf_len, "%s=\"GRAB:%u/%u\\rPLACE:%u/%u\"",
                     widget,
                     (unsigned)Task_Cur.grab_ok, (unsigned)Task_Cur.grab_total,
                     (unsigned)Task_Cur.place_ok, (unsigned)Task_Cur.place_total);
    return (n < 0 || (size_t)n >= buf_len) ? -1 : (int32_t)n;
}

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
