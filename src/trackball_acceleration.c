/* SPDX-License-Identifier: MIT */
#define DT_DRV_COMPAT roba_trackball_acceleration

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/sys/util.h>
#include <drivers/input_processor.h>
#include <stdint.h>
#include <stdlib.h>

struct accel_config {
    int32_t low_gain;
    int32_t high_gain;
    int32_t low_speed;
    int32_t high_speed;
};

struct accel_data {
    int64_t last_packet_ms;
    int32_t gain;
    int32_t pending_x;
    int32_t remainder_x;
    int32_t remainder_y;
    bool have_packet;
};

static int32_t gain_for_speed(const struct accel_config *cfg, int32_t speed) {
    int32_t range = cfg->high_speed - cfg->low_speed;
    int32_t t = CLAMP(speed - cfg->low_speed, 0, range);
    // Delay acceleration until faster movement; preserve both endpoint gains.
    // Use 64-bit intermediates so tuning the speed range cannot overflow.
    return cfg->low_gain +
           (int32_t)((int64_t)(cfg->high_gain - cfg->low_gain) * t * t /
                     ((int64_t)range * range));
}

static int32_t scale(int32_t value, int32_t gain, int32_t *remainder) {
    if (value == 0) {
        return 0;
    }
    // Do not carry fractional motion across a direction reversal.
    if ((*remainder < 0 && value > 0) || (*remainder > 0 && value < 0)) {
        *remainder = 0;
    }
    int32_t total = value * gain + *remainder;
    int32_t scaled = total / 100;
    *remainder = total % 100;
    return CLAMP(scaled, INT16_MIN, INT16_MAX);
}

static int accel_handle_event(const struct device *dev, struct input_event *event,
                              uint32_t param1, uint32_t param2,
                              struct zmk_input_processor_state *state) {
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);
    const struct accel_config *cfg = dev->config;
    struct accel_data *data = dev->data;

    // The PMW3610 emits X followed by Y (sync). Wheel reports bypass acceleration.
    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        if (event->type == INPUT_EV_REL &&
            (event->code == INPUT_REL_WHEEL || event->code == INPUT_REL_HWHEEL)) {
            data->have_packet = false;
            data->pending_x = data->remainder_x = data->remainder_y = 0;
        }
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int64_t now = k_uptime_get();
    int64_t elapsed = now - data->last_packet_ms;
    if (event->code == INPUT_REL_X && (!data->have_packet || elapsed > 40)) {
        data->gain = cfg->low_gain;
        data->pending_x = data->remainder_x = data->remainder_y = 0;
    }

    // Apply one shared gain to both axes; update from the complete raw vector
    // for the next packet to avoid diagonal distortion or buffering HID events.
    int32_t raw = event->value;
    if (event->code == INPUT_REL_X) {
        data->pending_x = raw;
        event->value = scale(raw, data->gain, &data->remainder_x);
    } else {
        event->value = scale(raw, data->gain, &data->remainder_y);
        int32_t x = abs(data->pending_x);
        int32_t y = abs(raw);
        // Integer approximation of Euclidean magnitude.
        int32_t magnitude = MAX(x, y) + MIN(x, y) * 3 / 8;
        int32_t dt = data->have_packet && elapsed <= 40 ? CLAMP(elapsed, 4, 32) : 8;
        int32_t speed = magnitude * 8 / dt;
        data->gain = gain_for_speed(cfg, speed);
        data->pending_x = 0;
        data->last_packet_ms = now;
        data->have_packet = true;
    }
    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api accel_api = {
    .handle_event = accel_handle_event,
};

#define ACCEL_INST(n)                                                              \
    BUILD_ASSERT(DT_INST_PROP(n, high_speed) > DT_INST_PROP(n, low_speed));         \
    BUILD_ASSERT(DT_INST_PROP(n, high_gain) >= DT_INST_PROP(n, low_gain));           \
    static const struct accel_config cfg_##n = {                                   \
        .low_gain = DT_INST_PROP(n, low_gain),                                     \
        .high_gain = DT_INST_PROP(n, high_gain),                                   \
        .low_speed = DT_INST_PROP(n, low_speed),                                   \
        .high_speed = DT_INST_PROP(n, high_speed),                                 \
    };                                                                             \
    static struct accel_data data_##n;                                            \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, &data_##n, &cfg_##n, POST_KERNEL,          \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &accel_api);

DT_INST_FOREACH_STATUS_OKAY(ACCEL_INST)
