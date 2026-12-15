#include "task_2027.h"

#include <stdio.h>
#include <string.h>

#define TASK2027_GROUP_COUNT      4
#define TASK2027_ITEMS_PER_BATCH  3
#define TASK2027_MAX_COLOR_ID     TASK2027_COLOR_LIGHT_BLUE
#define TASK2027_MAX_RING_ID      3
#define TASK2027_MIN_GROUP_VAL    100U
#define TASK2027_MAX_GROUP_VAL    999U
#define TASK2027_DECIMAL_BASE     10
#define TASK2027_COUNTER_MAX      255

static bool task_decode_triplet(uint16_t code,
                                uint8_t max_val,
                                uint8_t out_digits[TASK2027_ITEMS_PER_BATCH])
{
    if (code < TASK2027_MIN_GROUP_VAL || code > TASK2027_MAX_GROUP_VAL) {
        return false;
    }

    uint16_t d0 = code / 100U;
    uint16_t d1 = (code / 10U) % 10U;
    uint16_t d2 = code % 10U;

    if (d0 < 1U || d0 > max_val ||
        d1 < 1U || d1 > max_val ||
        d2 < 1U || d2 > max_val) {
        return false;
    }
    if (d0 == d1 || d0 == d2 || d1 == d2) {
        return false;
    }

    out_digits[0] = (uint8_t)d0;
    out_digits[1] = (uint8_t)d1;
    out_digits[2] = (uint8_t)d2;
    return true;
}

static bool task_same_color_set(const uint8_t a[TASK2027_ITEMS_PER_BATCH],
                                const uint8_t b[TASK2027_ITEMS_PER_BATCH])
{
    uint8_t mask_a = (uint8_t)((1U << a[0]) | (1U << a[1]) | (1U << a[2]));
    uint8_t mask_b = (uint8_t)((1U << b[0]) | (1U << b[1]) | (1U << b[2]));
    return mask_a == mask_b;
}

static void task_build_code_text(task2027_mission_t *out)
{
    const uint8_t *groups[TASK2027_GROUP_COUNT] = {
        out->raw_batch1,
        out->proc_storage_batch1,
        out->raw_batch2,
        out->proc_batch2
    };
    size_t pos = 0;

    for (size_t g = 0; g < TASK2027_GROUP_COUNT; ++g) {
        for (size_t d = 0; d < TASK2027_ITEMS_PER_BATCH; ++d) {
            out->code_text[pos++] = (char)('0' + groups[g][d]);
        }
        if (g + 1 < TASK2027_GROUP_COUNT) {
            out->code_text[pos++] = '+';
        }
    }
    out->code_text[pos] = '\0';
}

bool task2027_parse_groups(const uint16_t groups[TASK2027_GROUP_COUNT], task2027_mission_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (groups == NULL) {
        return false;
    }

    if (!task_decode_triplet(groups[0], TASK2027_MAX_COLOR_ID, out->raw_batch1) ||
        !task_decode_triplet(groups[1], TASK2027_MAX_RING_ID, out->proc_storage_batch1) ||
        !task_decode_triplet(groups[2], TASK2027_MAX_COLOR_ID, out->raw_batch2) ||
        !task_decode_triplet(groups[3], TASK2027_MAX_RING_ID, out->proc_batch2)) {
        memset(out, 0, sizeof(*out));
        return false;
    }

    if (!task_same_color_set(out->raw_batch1, out->raw_batch2)) {
        memset(out, 0, sizeof(*out));
        return false;
    }

    for (size_t i = 0; i < TASK2027_GROUP_COUNT; ++i) {
        out->raw_groups[i] = groups[i];
    }

    /* 记录第一圈结束后暂存区 1/2/3 号圆环底层的物料颜色 */
    for (size_t i = 0; i < TASK2027_ITEMS_PER_BATCH; ++i) {
        uint8_t ring_idx = (uint8_t)(out->proc_storage_batch1[i] - 1);
        out->storage_ring_color[ring_idx] = out->raw_batch1[i];
    }

    /* 第二圈按颜色反查第一圈放置的圆环，保证同色叠放 */
    for (size_t i = 0; i < TASK2027_ITEMS_PER_BATCH; ++i) {
        bool found = false;
        for (size_t j = 0; j < TASK2027_ITEMS_PER_BATCH; ++j) {
            if (out->raw_batch1[j] == out->raw_batch2[i]) {
                out->storage_batch2_rings[i] = out->proc_storage_batch1[j];
                found = true;
                break;
            }
        }
        if (!found) {
            memset(out, 0, sizeof(*out));
            return false;
        }
    }

    task_build_code_text(out);
    out->valid = true;
    return true;
}

bool task2027_parse_qr_string(const char *qr_str, task2027_mission_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (qr_str == NULL) {
        return false;
    }

    /* 严格要求前 15 个字符为 "xxx+xxx+xxx+xxx"，尾部只允许空白或换行 */
    uint16_t groups[TASK2027_GROUP_COUNT] = {0};
    size_t idx = 0;

    for (size_t g = 0; g < TASK2027_GROUP_COUNT; ++g) {
        uint16_t val = 0;
        for (size_t d = 0; d < TASK2027_ITEMS_PER_BATCH; ++d) {
            char ch = qr_str[idx++];
            if (ch < '0' || ch > '9') {
                return false;
            }
            val = (uint16_t)(val * TASK2027_DECIMAL_BASE + (ch - '0'));
        }
        groups[g] = val;
        if (g + 1 < TASK2027_GROUP_COUNT && qr_str[idx++] != '+') {
            return false;
        }
    }

    while (qr_str[idx] != '\0') {
        char ch = qr_str[idx++];
        if (ch != '\r' && ch != '\n' && ch != ' ' && ch != '\t') {
            return false;
        }
    }

    return task2027_parse_groups(groups, out);
}

void task2027_record_grab(task2027_mission_t *mission, bool success)
{
    if (mission == NULL) {
        return;
    }
    if (mission->grab_total_count < TASK2027_COUNTER_MAX) {
        mission->grab_total_count++;
    }
    if (success && mission->grab_ok_count < TASK2027_COUNTER_MAX) {
        mission->grab_ok_count++;
    }
}

void task2027_record_place(task2027_mission_t *mission, bool success)
{
    if (mission == NULL) {
        return;
    }
    if (mission->place_total_count < TASK2027_COUNTER_MAX) {
        mission->place_total_count++;
    }
    if (success && mission->place_ok_count < TASK2027_COUNTER_MAX) {
        mission->place_ok_count++;
    }
}

int32_t task2027_format_hmi_task_code(const task2027_mission_t *mission,
                                      const char *widget,
                                      char *out_buf,
                                      size_t buf_len)
{
    if (mission == NULL || !mission->valid ||
        widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }

    int written = snprintf(out_buf,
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
    if (mission == NULL || widget == NULL || out_buf == NULL || buf_len == 0) {
        return -1;
    }

    int written = snprintf(out_buf,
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
