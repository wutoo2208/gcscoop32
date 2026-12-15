#include "task_2027.h"

#include <stdio.h>
#include <string.h>

static uint8_t task_decode_triplet(uint16_t code,
                                   uint8_t max_val,
                                   uint8_t out_digits[3])
{
    uint16_t d0 = code / 100U;
    uint16_t d1 = (code / 10U) % 10U;
    uint16_t d2 = code % 10U;

    if (code < 100U || code > 999U) {
        return 0U;
    }
    if (d0 < 1U || d0 > max_val ||
        d1 < 1U || d1 > max_val ||
        d2 < 1U || d2 > max_val) {
        return 0U;
    }
    if (d0 == d1 || d0 == d2 || d1 == d2) {
        return 0U;
    }
    out_digits[0] = (uint8_t)d0;
    out_digits[1] = (uint8_t)d1;
    out_digits[2] = (uint8_t)d2;
    return 1U;
}

static uint8_t task_same_color_set(const uint8_t a[3], const uint8_t b[3])
{
    uint8_t mask_a = (uint8_t)((1U << a[0]) | (1U << a[1]) | (1U << a[2]));
    uint8_t mask_b = (uint8_t)((1U << b[0]) | (1U << b[1]) | (1U << b[2]));
    return (mask_a == mask_b) ? 1U : 0U;
}

uint8_t task2027_parse_groups(const uint16_t groups[4], task2027_mission_t *out)
{
    uint8_t i;
    uint8_t j;

    if (out == NULL) {
        return 0U;
    }
    memset(out, 0, sizeof(*out));
    if (groups == NULL) {
        return 0U;
    }

    if (task_decode_triplet(groups[0], 6U, out->raw_batch1) == 0U ||
        task_decode_triplet(groups[1], 3U, out->proc_storage_batch1) == 0U ||
        task_decode_triplet(groups[2], 6U, out->raw_batch2) == 0U ||
        task_decode_triplet(groups[3], 3U, out->proc_batch2) == 0U) {
        memset(out, 0, sizeof(*out));
        return 0U;
    }

    if (task_same_color_set(out->raw_batch1, out->raw_batch2) == 0U) {
        memset(out, 0, sizeof(*out));
        return 0U;
    }

    for (i = 0U; i < 4U; ++i) {
        out->raw_groups[i] = groups[i];
    }

    /* 记录第一圈完成后暂存区 1/2/3 号圆环各放了什么颜色 */
    for (i = 0U; i < 3U; ++i) {
        uint8_t ring_idx = (uint8_t)(out->proc_storage_batch1[i] - 1U);
        out->storage_ring_color[ring_idx] = out->raw_batch1[i];
    }

    /* 第二圈按颜色匹配第一圈放过的圆环实现同色码垛 */
    for (i = 0U; i < 3U; ++i) {
        uint8_t found = 0U;
        for (j = 0U; j < 3U; ++j) {
            if (out->raw_batch1[j] == out->raw_batch2[i]) {
                out->storage_batch2_rings[i] = out->proc_storage_batch1[j];
                found = 1U;
                break;
            }
        }
        if (found == 0U) {
            memset(out, 0, sizeof(*out));
            return 0U;
        }
    }

    out->code_text[0]  = (char)('0' + out->raw_batch1[0]);
    out->code_text[1]  = (char)('0' + out->raw_batch1[1]);
    out->code_text[2]  = (char)('0' + out->raw_batch1[2]);
    out->code_text[3]  = '+';
    out->code_text[4]  = (char)('0' + out->proc_storage_batch1[0]);
    out->code_text[5]  = (char)('0' + out->proc_storage_batch1[1]);
    out->code_text[6]  = (char)('0' + out->proc_storage_batch1[2]);
    out->code_text[7]  = '+';
    out->code_text[8]  = (char)('0' + out->raw_batch2[0]);
    out->code_text[9]  = (char)('0' + out->raw_batch2[1]);
    out->code_text[10] = (char)('0' + out->raw_batch2[2]);
    out->code_text[11] = '+';
    out->code_text[12] = (char)('0' + out->proc_batch2[0]);
    out->code_text[13] = (char)('0' + out->proc_batch2[1]);
    out->code_text[14] = (char)('0' + out->proc_batch2[2]);
    out->code_text[15] = '\0';

    out->valid = 1U;
    return 1U;
}

uint8_t task2027_parse_qr_string(const char *qr_str, task2027_mission_t *out)
{
    uint16_t groups[4] = {0U, 0U, 0U, 0U};
    size_t idx = 0U;
    uint8_t g;

    if (out == NULL) {
        return 0U;
    }
    memset(out, 0, sizeof(*out));
    if (qr_str == NULL) {
        return 0U;
    }

    /* 允许尾部换行/回车或空白，严格要求前15个字符为 xxx+xxx+xxx+xxx */
    for (g = 0U; g < 4U; ++g) {
        uint16_t val = 0U;
        uint8_t d;
        for (d = 0U; d < 3U; ++d) {
            char ch = qr_str[idx++];
            if (ch < '0' || ch > '9') {
                return 0U;
            }
            val = (uint16_t)(val * 10U + (uint16_t)(ch - '0'));
        }
        groups[g] = val;
        if (g < 3U) {
            if (qr_str[idx++] != '+') {
                return 0U;
            }
        }
    }

    while (qr_str[idx] != '\0') {
        char ch = qr_str[idx++];
        if (ch != '\r' && ch != '\n' && ch != ' ' && ch != '\t') {
            return 0U;
        }
    }

    return task2027_parse_groups(groups, out);
}

void task2027_record_grab(task2027_mission_t *mission, uint8_t success)
{
    if (mission == NULL) {
        return;
    }
    if (mission->grab_total_count < 255U) {
        mission->grab_total_count++;
    }
    if (success != 0U && mission->grab_ok_count < 255U) {
        mission->grab_ok_count++;
    }
}

void task2027_record_place(task2027_mission_t *mission, uint8_t success)
{
    if (mission == NULL) {
        return;
    }
    if (mission->place_total_count < 255U) {
        mission->place_total_count++;
    }
    if (success != 0U && mission->place_ok_count < 255U) {
        mission->place_ok_count++;
    }
}

int32_t task2027_format_hmi_task_code(const task2027_mission_t *mission,
                                      const char *widget,
                                      char *out_buf,
                                      size_t buf_len)
{
    int written;
    if (mission == NULL || mission->valid == 0U ||
        widget == NULL || out_buf == NULL || buf_len == 0U) {
        return -1;
    }
    /* 两行完整显示 4 组任务码：例如 t0.txt="452+321+\r254+312" */
    written = snprintf(out_buf,
                       buf_len,
                       "%s=\"%03u+%03u+\\r%03u+%03u\"",
                       widget,
                       (unsigned)mission->raw_groups[0],
                       (unsigned)mission->raw_groups[1],
                       (unsigned)mission->raw_groups[2],
                       (unsigned)mission->raw_groups[3]);
    if (written < 0 || (size_t)written >= buf_len) {
        return -1;
    }
    return (int32_t)written;
}

int32_t task2027_format_hmi_summary(const task2027_mission_t *mission,
                                    const char *widget,
                                    char *out_buf,
                                    size_t buf_len)
{
    int written;
    if (mission == NULL || widget == NULL || out_buf == NULL || buf_len == 0U) {
        return -1;
    }
    written = snprintf(out_buf,
                       buf_len,
                       "%s=\"GRAB:%u/%u\\rPLACE:%u/%u\"",
                       widget,
                       (unsigned)mission->grab_ok_count,
                       (unsigned)mission->grab_total_count,
                       (unsigned)mission->place_ok_count,
                       (unsigned)mission->place_total_count);
    if (written < 0 || (size_t)written >= buf_len) {
        return -1;
    }
    return (int32_t)written;
}
