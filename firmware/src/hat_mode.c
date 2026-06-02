/**
 * hat_mode.c — Hat Mode: All-Digital GPIO Monitoring
 *
 * GPIO0-GPIO22 and GPIO26-GPIO29 are read as digital snapshot bits.
 * GPIO26-GPIO28 are external digital inputs here, not ADC channels.
 * GPIO29 remains in the stable snapshot schema but is internal on Pico 2.
 * PIO provides high-speed parallel sampling into DMA buffers.
 */

#include "hat_mode.h"
#include "config.h"
#include "digital_stream.h"
#include "pin_monitor.h"
#include "status_led.h"
#include "usb_comm.h"
#include "pico/stdlib.h"
#include "pico/time.h"
#include <string.h>

static uint32_t hat_pin_mask = HAT_DIGITAL_MASK;
static uint8_t hat_stream_mode = DIGITAL_STREAM_RAW;
static uint32_t hat_edge_offsets[PIN_BUFFER_SIZE];
static uint32_t hat_edge_snapshots[PIN_BUFFER_SIZE];
static uint32_t hat_previous_snapshots[PIN_BUFFER_SIZE];

typedef struct {
    bool enabled;
    uint8_t pin;
    uint8_t edge;
    uint32_t pre_trigger_us;
    uint32_t post_trigger_us;
    uint32_t timeout_ms;
} hat_digital_trigger_config_t;

static hat_digital_trigger_config_t hat_trigger_config = {
    .enabled = false,
    .pin = 0,
    .edge = TRIGGER_RISING,
    .pre_trigger_us = 0,
    .post_trigger_us = 1000,
    .timeout_ms = 1000,
};

static bool hat_mode_valid_pin_mask(uint32_t pin_mask) {
    return pin_mask != 0 && (pin_mask & ~HAT_DIGITAL_MASK) == 0;
}

static bool hat_mode_valid_trigger_pin(uint8_t pin) {
    return pin < GPIO_COUNT && ((1u << pin) & HAT_DIGITAL_MASK) != 0;
}

static void hat_mode_send_pin_samples(const uint32_t *snapshots,
                                      uint32_t sample_count,
                                      uint64_t start_time_ps,
                                      uint64_t sample_interval_ps) {
    digital_stream_send_batches(hat_stream_mode,
                                start_time_ps,
                                sample_interval_ps,
                                hat_pin_mask,
                                snapshots,
                                sample_count,
                                hat_edge_offsets,
                                hat_edge_snapshots);
}

static bool hat_mode_send_ready_buffer(uint32_t *snapshot_buf) {
    uint64_t start_time_ps;
    uint64_t sample_interval_ps;
    uint32_t count = pin_monitor_read(snapshot_buf,
                                      PIN_BUFFER_SIZE,
                                      &start_time_ps,
                                      &sample_interval_ps);

    if (count == 0) {
        return false;
    }

    hat_mode_send_pin_samples(snapshot_buf, count, start_time_ps, sample_interval_ps);
    return true;
}

static void hat_mode_flush_ready_buffers(uint32_t *snapshot_buf) {
    while (hat_mode_send_ready_buffer(snapshot_buf)) {
    }
}

static void hat_mode_send_partial_buffer(uint32_t *snapshot_buf) {
    uint64_t start_time_ps;
    uint64_t sample_interval_ps;
    uint32_t count = pin_monitor_read_partial(snapshot_buf,
                                              PIN_BUFFER_SIZE,
                                              &start_time_ps,
                                              &sample_interval_ps);

    if (count > 0) {
        hat_mode_send_pin_samples(snapshot_buf, count, start_time_ps, sample_interval_ps);
    }
}

static void hat_mode_report_overruns(void) {
    uint32_t overrun_count = pin_monitor_take_overrun_count();

    if (overrun_count > 0) {
        usb_comm_send_overflow_report("Pin",
                                      overrun_count,
                                      overrun_count * PIN_BUFFER_SIZE);
        status_led_signal_overflow();
    }
}

static bool hat_mode_us_to_samples(uint32_t duration_us,
                                   uint64_t sample_interval_ps,
                                   uint32_t *sample_count) {
    uint64_t duration_ps;
    uint64_t samples;

    if (sample_interval_ps == 0 || sample_count == NULL) {
        return false;
    }

    if (duration_us == 0) {
        *sample_count = 0;
        return true;
    }

    duration_ps = (uint64_t)duration_us * 1000000u;
    samples = (duration_ps + sample_interval_ps - 1u) / sample_interval_ps;
    if (samples > UINT32_MAX) {
        return false;
    }

    *sample_count = (uint32_t)samples;
    return true;
}

static bool hat_mode_prepare_trigger(uint32_t *pre_samples,
                                     uint32_t *post_samples,
                                     uint64_t *sample_interval_ps) {
    uint64_t interval_ps;

    if (pre_samples == NULL || post_samples == NULL || sample_interval_ps == NULL) {
        return false;
    }

    if (!hat_mode_valid_trigger_pin(hat_trigger_config.pin) ||
        hat_trigger_config.edge < TRIGGER_RISING ||
        hat_trigger_config.edge > TRIGGER_BOTH ||
        hat_trigger_config.post_trigger_us == 0 ||
        hat_trigger_config.timeout_ms == 0) {
        return false;
    }

    interval_ps = pin_monitor_sample_interval_ps();
    if (!hat_mode_us_to_samples(hat_trigger_config.pre_trigger_us,
                                interval_ps,
                                pre_samples) ||
        !hat_mode_us_to_samples(hat_trigger_config.post_trigger_us,
                                interval_ps,
                                post_samples)) {
        return false;
    }

    if (*post_samples == 0 ||
        *pre_samples > HAT_TRIGGER_MAX_PRE_SAMPLES ||
        *post_samples > HAT_TRIGGER_MAX_POST_SAMPLES) {
        return false;
    }

    *sample_interval_ps = interval_ps;
    return true;
}

static bool hat_mode_trigger_matches(uint32_t previous_snapshot, uint32_t current_snapshot) {
    uint32_t trigger_mask = 1u << hat_trigger_config.pin;
    bool previous_high = (previous_snapshot & trigger_mask) != 0;
    bool current_high = (current_snapshot & trigger_mask) != 0;

    switch (hat_trigger_config.edge) {
    case TRIGGER_RISING:
        return !previous_high && current_high;
    case TRIGGER_FALLING:
        return previous_high && !current_high;
    case TRIGGER_BOTH:
        return previous_high != current_high;
    default:
        return false;
    }
}

static bool hat_mode_find_trigger_sample(const uint32_t *snapshots,
                                         uint32_t sample_count,
                                         bool *have_last_snapshot,
                                         uint32_t *last_snapshot,
                                         uint32_t *trigger_offset) {
    if (snapshots == NULL || have_last_snapshot == NULL ||
        last_snapshot == NULL || trigger_offset == NULL) {
        return false;
    }

    for (uint32_t index = 0; index < sample_count; index++) {
        uint32_t current_snapshot = snapshots[index];

        if (*have_last_snapshot && hat_mode_trigger_matches(*last_snapshot, current_snapshot)) {
            *trigger_offset = index;
            *last_snapshot = current_snapshot;
            return true;
        }

        *last_snapshot = current_snapshot;
        *have_last_snapshot = true;
    }

    return false;
}

static uint64_t hat_mode_send_buffer_window(const uint32_t *snapshots,
                                            uint32_t sample_count,
                                            uint64_t buffer_start_sample,
                                            uint64_t buffer_start_time_ps,
                                            uint64_t sample_interval_ps,
                                            uint64_t window_start_sample,
                                            uint64_t window_end_sample) {
    uint64_t buffer_end_sample = buffer_start_sample + sample_count;
    uint64_t start_sample = window_start_sample > buffer_start_sample
        ? window_start_sample
        : buffer_start_sample;
    uint64_t end_sample = window_end_sample < buffer_end_sample
        ? window_end_sample
        : buffer_end_sample;
    uint32_t sample_offset;
    uint32_t send_count;
    uint64_t start_time_ps;

    if (snapshots == NULL || end_sample <= start_sample) {
        return start_sample;
    }

    sample_offset = (uint32_t)(start_sample - buffer_start_sample);
    send_count = (uint32_t)(end_sample - start_sample);
    start_time_ps = buffer_start_time_ps + ((uint64_t)sample_offset * sample_interval_ps);
    hat_mode_send_pin_samples(&snapshots[sample_offset],
                              send_count,
                              start_time_ps,
                              sample_interval_ps);
    return end_sample;
}

static uint32_t hat_mode_wait_us_for_samples(uint64_t sample_count,
                                             uint64_t sample_interval_ps) {
    uint64_t total_ps = sample_count * sample_interval_ps;
    uint64_t wait_us = (total_ps + 999999u) / 1000000u;

    if (wait_us > UINT32_MAX) {
        return UINT32_MAX;
    }

    return (uint32_t)wait_us;
}

static void hat_mode_save_previous_buffer(const uint32_t *snapshots, uint32_t sample_count) {
    if (snapshots == NULL || sample_count == 0) {
        return;
    }

    if (sample_count > PIN_BUFFER_SIZE) {
        sample_count = PIN_BUFFER_SIZE;
    }

    memcpy(hat_previous_snapshots, snapshots, sample_count * sizeof(uint32_t));
}

bool hat_mode_apply_config(const uint8_t *payload, uint16_t length) {
    if (length >= 1) {
        switch (payload[0]) {
        case CFG_HAT_PIN_DIVIDER:
            if (length >= (uint16_t)(1 + sizeof(float))) {
                float divider;

                memcpy(&divider, &payload[1], sizeof(float));
                pin_monitor_set_divider(divider);
                return true;
            }
            return false;

        case CFG_HAT_PIN_MASK:
            if (length >= (uint16_t)(1 + sizeof(uint32_t))) {
                uint32_t pin_mask;

                memcpy(&pin_mask, &payload[1], sizeof(uint32_t));
                if (!hat_mode_valid_pin_mask(pin_mask)) {
                    return false;
                }

                hat_pin_mask = pin_mask;
                return pin_monitor_set_mask(hat_pin_mask);
            }
            return false;

        case CFG_HAT_STREAM_MODE:
            if (length >= 2 && payload[1] <= DIGITAL_STREAM_PACKED) {
                hat_stream_mode = payload[1];
                return true;
            }
            return false;

        case CFG_HAT_PIN_RATE:
            if (length >= (uint16_t)(1 + sizeof(uint32_t))) {
                uint32_t sample_rate_hz;

                memcpy(&sample_rate_hz, &payload[1], sizeof(uint32_t));
                pin_monitor_set_sample_rate(sample_rate_hz);
                return sample_rate_hz > 0;
            }
            return false;

        case CFG_HAT_DIGITAL_TRIGGER:
            if (length >= 17) {
                bool enabled = payload[1] != 0;
                uint8_t pin = payload[2];
                uint8_t edge = payload[3];
                uint32_t pre_trigger_us;
                uint32_t post_trigger_us;
                uint32_t timeout_ms;

                if (!enabled) {
                    hat_trigger_config.enabled = false;
                    return true;
                }

                memcpy(&pre_trigger_us, &payload[5], sizeof(uint32_t));
                memcpy(&post_trigger_us, &payload[9], sizeof(uint32_t));
                memcpy(&timeout_ms, &payload[13], sizeof(uint32_t));

                if (!hat_mode_valid_trigger_pin(pin) ||
                    edge < TRIGGER_RISING || edge > TRIGGER_BOTH ||
                    post_trigger_us == 0 || timeout_ms == 0) {
                    return false;
                }

                hat_trigger_config.enabled = true;
                hat_trigger_config.pin = pin;
                hat_trigger_config.edge = edge;
                hat_trigger_config.pre_trigger_us = pre_trigger_us;
                hat_trigger_config.post_trigger_us = post_trigger_us;
                hat_trigger_config.timeout_ms = timeout_ms;
                return true;
            }
            return false;

        default:
            break;
        }
    }

    if (length == sizeof(float)) {
        float divider;
        memcpy(&divider, payload, sizeof(float));
        pin_monitor_set_divider(divider);
        return true;
    }

    return false;
}

void hat_mode_init(void) {
    pin_monitor_init(hat_pin_mask);
}

static int hat_mode_run_triggered(void) {
    uint32_t snapshot_buf[PIN_BUFFER_SIZE];
    uint8_t cmd_buf[PROTO_MAX_COMMAND_PAYLOAD];
    uint8_t cmd_type;
    uint16_t cmd_len;
    uint32_t pre_samples;
    uint32_t post_samples;
    uint64_t sample_interval_ps;
    absolute_time_t trigger_deadline;
    bool have_last_snapshot = false;
    bool have_previous_buffer = false;
    uint32_t last_snapshot = 0;
    uint32_t previous_count = 0;
    uint64_t previous_start_sample = 0;
    uint64_t previous_start_time_ps = 0;
    uint64_t next_sample_index = 0;
    uint64_t capture_end_sample = 0;
    uint64_t captured_until_sample = 0;

    if (!hat_mode_prepare_trigger(&pre_samples, &post_samples, &sample_interval_ps)) {
        usb_comm_send_error(STATUS_ERROR, "Invalid hat digital trigger configuration");
        return -1;
    }

    trigger_deadline = make_timeout_time_ms(hat_trigger_config.timeout_ms);
    pin_monitor_start();

    while (true) {
        uint64_t buffer_start_time_ps;
        uint64_t buffer_interval_ps;
        uint32_t count;
        uint64_t buffer_start_sample;
        uint64_t buffer_end_sample;

        usb_comm_task();
        status_led_update();

        if (usb_comm_receive_command(&cmd_type, cmd_buf, &cmd_len, sizeof(cmd_buf))) {
            switch (cmd_type) {
            case CMD_STOP:
                pin_monitor_stop();
                hat_mode_report_overruns();
                usb_comm_send_status(STATUS_OK);
                return -1;

            case CMD_MODE:
                pin_monitor_stop();
                hat_mode_report_overruns();
                if (cmd_len >= 1 && cmd_buf[0] <= MODE_OSCILLOSCOPE) {
                    usb_comm_send_status(STATUS_OK);
                    return cmd_buf[0];
                }
                usb_comm_send_error(STATUS_ERROR, "Invalid mode");
                return -1;

            case CMD_CONFIG:
                if (hat_mode_apply_config(cmd_buf, cmd_len)) {
                    usb_comm_send_status(STATUS_OK);
                } else {
                    usb_comm_send_error(STATUS_ERROR, "Invalid hat configuration");
                }
                break;

            default:
                break;
            }
        }

        if (absolute_time_diff_us(get_absolute_time(), trigger_deadline) <= 0) {
            pin_monitor_stop();
            hat_mode_report_overruns();
            usb_comm_send_error(STATUS_ERROR, "Hat digital trigger timeout");
            return -1;
        }

        count = pin_monitor_read(snapshot_buf,
                                 PIN_BUFFER_SIZE,
                                 &buffer_start_time_ps,
                                 &buffer_interval_ps);
        if (count == 0) {
            hat_mode_report_overruns();
            continue;
        }

        buffer_start_sample = next_sample_index;
        buffer_end_sample = buffer_start_sample + count;
        next_sample_index = buffer_end_sample;
        sample_interval_ps = buffer_interval_ps;

        {
            uint32_t trigger_offset;
            uint64_t trigger_sample;
            uint64_t capture_start_sample;
            uint64_t future_start_sample;
            uint64_t wait_samples;
            uint64_t future_start_time_ps;
            uint64_t future_interval_ps;

            if (!hat_mode_find_trigger_sample(snapshot_buf,
                                              count,
                                              &have_last_snapshot,
                                              &last_snapshot,
                                              &trigger_offset)) {
                hat_mode_save_previous_buffer(snapshot_buf, count);
                previous_count = count;
                previous_start_sample = buffer_start_sample;
                previous_start_time_ps = buffer_start_time_ps;
                have_previous_buffer = true;
                hat_mode_report_overruns();
                continue;
            }

            trigger_sample = buffer_start_sample + trigger_offset;
            capture_start_sample = trigger_sample > pre_samples
                ? trigger_sample - pre_samples
                : 0;
            capture_end_sample = trigger_sample + post_samples;

            if (capture_end_sample > buffer_end_sample) {
                uint32_t wait_us;

                wait_samples = capture_end_sample - buffer_end_sample;
                wait_us = hat_mode_wait_us_for_samples(wait_samples, sample_interval_ps);
                if (wait_us > 0) {
                    sleep_us(wait_us + 2u);
                }
            }

            pin_monitor_stop();
            captured_until_sample = capture_start_sample;

            if (have_previous_buffer) {
                captured_until_sample = hat_mode_send_buffer_window(hat_previous_snapshots,
                                                                    previous_count,
                                                                    previous_start_sample,
                                                                    previous_start_time_ps,
                                                                    sample_interval_ps,
                                                                    capture_start_sample,
                                                                    capture_end_sample);
            }

            captured_until_sample = hat_mode_send_buffer_window(snapshot_buf,
                                                                count,
                                                                buffer_start_sample,
                                                                buffer_start_time_ps,
                                                                sample_interval_ps,
                                                                capture_start_sample,
                                                                capture_end_sample);

            future_start_sample = buffer_end_sample;
            while (true) {
                count = pin_monitor_read(snapshot_buf,
                                         PIN_BUFFER_SIZE,
                                         &future_start_time_ps,
                                         &future_interval_ps);
                if (count == 0) {
                    break;
                }

                captured_until_sample = hat_mode_send_buffer_window(snapshot_buf,
                                                                    count,
                                                                    future_start_sample,
                                                                    future_start_time_ps,
                                                                    future_interval_ps,
                                                                    capture_start_sample,
                                                                    capture_end_sample);
                future_start_sample += count;
            }

            count = pin_monitor_read_partial(snapshot_buf,
                                             PIN_BUFFER_SIZE,
                                             &future_start_time_ps,
                                             &future_interval_ps);
            if (count > 0) {
                captured_until_sample = hat_mode_send_buffer_window(snapshot_buf,
                                                                    count,
                                                                    future_start_sample,
                                                                    future_start_time_ps,
                                                                    future_interval_ps,
                                                                    capture_start_sample,
                                                                    capture_end_sample);
            }

            hat_mode_report_overruns();
            if (captured_until_sample >= capture_end_sample) {
                usb_comm_send_status(STATUS_OK);
            } else {
                usb_comm_send_error(STATUS_ERROR, "Hat digital trigger capture incomplete");
            }
            return -1;
        }
    }
}

int hat_mode_run(void) {
    uint32_t snapshot_buf[PIN_BUFFER_SIZE];
    uint8_t cmd_buf[PROTO_MAX_COMMAND_PAYLOAD];
    uint8_t cmd_type;
    uint16_t cmd_len;

    if (hat_trigger_config.enabled) {
        return hat_mode_run_triggered();
    }

    pin_monitor_start();

    while (true) {
        usb_comm_task();
        status_led_update();

        /* Check for commands */
        if (usb_comm_receive_command(&cmd_type, cmd_buf, &cmd_len, sizeof(cmd_buf))) {
            switch (cmd_type) {
            case CMD_STOP:
                pin_monitor_stop();
                hat_mode_flush_ready_buffers(snapshot_buf);
                hat_mode_send_partial_buffer(snapshot_buf);
                hat_mode_report_overruns();
                usb_comm_send_status(STATUS_OK);
                return -1;

            case CMD_MODE:
                pin_monitor_stop();
                hat_mode_flush_ready_buffers(snapshot_buf);
                hat_mode_send_partial_buffer(snapshot_buf);
                hat_mode_report_overruns();
                if (cmd_len >= 1 && cmd_buf[0] <= MODE_OSCILLOSCOPE) {
                    usb_comm_send_status(STATUS_OK);
                    return cmd_buf[0];
                }
                usb_comm_send_error(STATUS_ERROR, "Invalid mode");
                return -1;

            case CMD_CONFIG:
                if (hat_mode_apply_config(cmd_buf, cmd_len)) {
                    usb_comm_send_status(STATUS_OK);
                } else {
                    usb_comm_send_error(STATUS_ERROR, "Invalid hat configuration");
                }
                break;

            default:
                break;
            }
        }

        /* Stream pin data when available */
        hat_mode_send_ready_buffer(snapshot_buf);
        hat_mode_report_overruns();

    }

    return -1;
}

void hat_mode_stop(void) {
    pin_monitor_stop();
}
