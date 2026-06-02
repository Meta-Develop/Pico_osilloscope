/**
 * osc_mode.c — Oscilloscope Mode: 3ch External Analog + Digital
 *
 * ADC0-ADC2 (GPIO26-GPIO28): 12-bit analog sampling via DMA
 * GPIO0-22: digital logic channels via PIO
 * Supports edge-based triggering on ADC channels.
 */

#include "osc_mode.h"
#include "config.h"
#include "adc_sampler.h"
#include "digital_stream.h"
#include "pin_monitor.h"
#include "status_led.h"
#include "usb_comm.h"
#include "pico/stdlib.h"
#include <string.h>

/* Trigger state */
static uint8_t trigger_channel = 0;
static uint8_t trigger_mode = TRIGGER_NONE;
static uint16_t trigger_level = ADC_MAX_VALUE / 2;
static uint16_t last_adc_value = 0;
static bool trigger_baseline_valid = false;
static bool triggered = false;
static bool osc_digital_enabled = true;
static uint32_t osc_pin_mask = OSC_DIGITAL_MASK;
static uint8_t osc_stream_mode = DIGITAL_STREAM_RAW;
static uint32_t osc_edge_offsets[PIN_BUFFER_SIZE];
static uint32_t osc_edge_snapshots[PIN_BUFFER_SIZE];

static bool osc_mode_valid_pin_mask(uint32_t pin_mask) {
    return pin_mask != 0 && (pin_mask & ~OSC_DIGITAL_MASK) == 0;
}

static void osc_mode_reset_trigger_state(void) {
    triggered = false;
    trigger_baseline_valid = false;
    last_adc_value = 0;
}

static void osc_mode_send_trigger_event(uint16_t value) {
    uint8_t trig_payload[4];

    trig_payload[0] = trigger_channel;
    trig_payload[1] = trigger_mode;
    trig_payload[2] = (uint8_t)(value & 0xFF);
    trig_payload[3] = (uint8_t)((value >> 8) & 0xFF);
    usb_comm_send_frame(MSG_TRIGGER, trig_payload, sizeof(trig_payload));
}

static bool osc_mode_check_trigger_sample(uint16_t value) {
    bool trig = false;

    if (trigger_mode == TRIGGER_NONE) {
        return false;
    }

    if (!trigger_baseline_valid) {
        last_adc_value = value;
        trigger_baseline_valid = true;
        return false;
    }

    switch (trigger_mode) {
    case TRIGGER_RISING:
        trig = (last_adc_value < trigger_level && value >= trigger_level);
        break;
    case TRIGGER_FALLING:
        trig = (last_adc_value >= trigger_level && value < trigger_level);
        break;
    case TRIGGER_BOTH:
        trig = ((last_adc_value < trigger_level && value >= trigger_level) ||
                (last_adc_value >= trigger_level && value < trigger_level));
        break;
    default:
        break;
    }

    last_adc_value = value;
    return trig;
}

static void osc_mode_scan_trigger_samples(const uint16_t *samples,
                                          uint32_t sample_count,
                                          uint8_t channel_count) {
    if (trigger_mode == TRIGGER_NONE || triggered || samples == NULL ||
        channel_count == 0 || trigger_channel >= channel_count) {
        return;
    }

    for (uint32_t index = trigger_channel; index < sample_count; index += channel_count) {
        if (osc_mode_check_trigger_sample(samples[index])) {
            triggered = true;
            osc_mode_send_trigger_event(samples[index]);
            break;
        }
    }
}

static void osc_mode_send_adc_samples(uint64_t start_time_ps,
                                      uint64_t sample_interval_ps,
                                      uint16_t *samples,
                                      uint32_t sample_count) {
    uint8_t channel_count = adc_sampler_channel_count();

    osc_mode_scan_trigger_samples(samples, sample_count, channel_count);
    usb_comm_send_adc_batches(start_time_ps,
                              sample_interval_ps,
                              channel_count,
                              samples,
                              sample_count);
}

static bool osc_mode_send_adc_ready_buffer(uint16_t *adc_buf) {
    uint64_t adc_start_time_ps;
    uint64_t adc_interval_ps;
    uint32_t adc_count = adc_sampler_read(adc_buf,
                                          ADC_BUFFER_SIZE,
                                          &adc_start_time_ps,
                                          &adc_interval_ps);

    if (adc_count == 0) {
        return false;
    }

    osc_mode_send_adc_samples(adc_start_time_ps, adc_interval_ps, adc_buf, adc_count);
    return true;
}

static void osc_mode_flush_adc_ready_buffers(uint16_t *adc_buf) {
    while (osc_mode_send_adc_ready_buffer(adc_buf)) {
    }
}

static void osc_mode_send_adc_partial_buffer(uint16_t *adc_buf) {
    uint64_t adc_start_time_ps;
    uint64_t adc_interval_ps;
    uint32_t adc_count = adc_sampler_read_partial(adc_buf,
                                                  ADC_BUFFER_SIZE,
                                                  &adc_start_time_ps,
                                                  &adc_interval_ps);

    if (adc_count > 0) {
        osc_mode_send_adc_samples(adc_start_time_ps, adc_interval_ps, adc_buf, adc_count);
    }
}

static void osc_mode_report_adc_overruns(void) {
    uint32_t adc_overrun_count = adc_sampler_take_overrun_count();

    if (adc_overrun_count > 0) {
        usb_comm_send_overflow_report("ADC",
                                      adc_overrun_count,
                                      adc_overrun_count * ADC_BUFFER_SIZE);
        status_led_signal_overflow();
    }
}

static void osc_mode_send_pin_samples(const uint32_t *snapshots,
                                      uint32_t sample_count,
                                      uint64_t start_time_ps,
                                      uint64_t sample_interval_ps) {
    digital_stream_send_batches(osc_stream_mode,
                                start_time_ps,
                                sample_interval_ps,
                                osc_pin_mask,
                                snapshots,
                                sample_count,
                                osc_edge_offsets,
                                osc_edge_snapshots);
}

static bool osc_mode_send_pin_ready_buffer(uint32_t *pin_buf) {
    uint64_t pin_start_time_ps;
    uint64_t pin_interval_ps;
    uint32_t pin_count = pin_monitor_read(pin_buf,
                                          PIN_BUFFER_SIZE,
                                          &pin_start_time_ps,
                                          &pin_interval_ps);

    if (pin_count == 0) {
        return false;
    }

    osc_mode_send_pin_samples(pin_buf, pin_count, pin_start_time_ps, pin_interval_ps);
    return true;
}

static void osc_mode_flush_pin_ready_buffers(uint32_t *pin_buf) {
    while (osc_mode_send_pin_ready_buffer(pin_buf)) {
    }
}

static void osc_mode_send_pin_partial_buffer(uint32_t *pin_buf) {
    uint64_t pin_start_time_ps;
    uint64_t pin_interval_ps;
    uint32_t pin_count = pin_monitor_read_partial(pin_buf,
                                                  PIN_BUFFER_SIZE,
                                                  &pin_start_time_ps,
                                                  &pin_interval_ps);

    if (pin_count > 0) {
        osc_mode_send_pin_samples(pin_buf, pin_count, pin_start_time_ps, pin_interval_ps);
    }
}

static void osc_mode_report_pin_overruns(void) {
    uint32_t pin_overrun_count = pin_monitor_take_overrun_count();

    if (pin_overrun_count > 0) {
        usb_comm_send_overflow_report("Pin",
                                      pin_overrun_count,
                                      pin_overrun_count * PIN_BUFFER_SIZE);
        status_led_signal_overflow();
    }
}

bool osc_mode_apply_trigger_config(const uint8_t *payload, uint16_t length) {
    uint16_t level;

    if (length < 4) {
        return false;
    }

    level = payload[2] | ((uint16_t)payload[3] << 8);

    if (payload[0] >= ADC_CHANNELS || payload[1] > TRIGGER_BOTH || level > ADC_MAX_VALUE) {
        return false;
    }

    trigger_channel = payload[0];
    trigger_mode = payload[1];
    trigger_level = level;
    osc_mode_reset_trigger_state();
    return true;
}

bool osc_mode_apply_config(const uint8_t *payload, uint16_t length) {
    if (length < 1) {
        return false;
    }

    switch (payload[0]) {
    case CFG_OSC_ADC_DIVIDER:
        if (length == 2) {
            break;
        }

        if (length < 3) {
            return false;
        }

        adc_sampler_set_divider(payload[1] | ((uint16_t)payload[2] << 8));
        return true;

    case CFG_OSC_DIGITAL_ENABLE: {
        if (length == 2) {
            break;
        }

        if (length < 3) {
            return false;
        }

        bool enable = payload[1] != 0;

        if (enable != osc_digital_enabled) {
            osc_digital_enabled = enable;

            if (adc_sampler_is_running()) {
                if (osc_digital_enabled) {
                    pin_monitor_start();
                } else if (pin_monitor_is_running()) {
                    pin_monitor_stop();
                }
            }
        }

        return true;
    }

    case CFG_OSC_PIN_DIVIDER: {
        if (length < (uint16_t)(1 + sizeof(float))) {
            return false;
        }

        float divider;
        memcpy(&divider, &payload[1], sizeof(float));
        pin_monitor_set_divider(divider);
        return true;
    }

    case CFG_OSC_PIN_RATE: {
        if (length < (uint16_t)(1 + sizeof(uint32_t))) {
            return false;
        }

        uint32_t sample_rate_hz;
        memcpy(&sample_rate_hz, &payload[1], sizeof(uint32_t));
        if (sample_rate_hz == 0) {
            return false;
        }

        pin_monitor_set_sample_rate(sample_rate_hz);
        return true;
    }

    case CFG_OSC_PIN_MASK: {
        if (length < (uint16_t)(1 + sizeof(uint32_t))) {
            return false;
        }

        uint32_t pin_mask;
        memcpy(&pin_mask, &payload[1], sizeof(uint32_t));
        if (!osc_mode_valid_pin_mask(pin_mask)) {
            return false;
        }

        osc_pin_mask = pin_mask;
        return pin_monitor_set_mask(osc_pin_mask);
    }

    case CFG_OSC_STREAM_MODE:
        if (length >= 2 && payload[1] <= DIGITAL_STREAM_PACKED) {
            osc_stream_mode = payload[1];
            return true;
        }
        return false;

    case CFG_OSC_ADC_RATE: {
        if (length < (uint16_t)(1 + sizeof(uint32_t))) {
            return false;
        }

        uint32_t sample_rate_hz;
        memcpy(&sample_rate_hz, &payload[1], sizeof(uint32_t));
        if (sample_rate_hz == 0) {
            return false;
        }

        adc_sampler_set_sample_rate(sample_rate_hz);
        return true;
    }

    default:
        break;
    }

    if (length == 2) {
        uint16_t divider = payload[0] | ((uint16_t)payload[1] << 8);
        adc_sampler_set_divider(divider);
        return true;
    }

    return false;
}

void osc_mode_init(void) {
    /* External ADC0-ADC2 enabled. ADC3 is Pico 2 internal VSYS/3. */
    adc_sampler_init(ADC_CHANNEL_MASK);

    /* Digital channels: GPIO0-22 */
    pin_monitor_init(osc_pin_mask);

    osc_mode_reset_trigger_state();
}

int osc_mode_run(void) {
    uint16_t adc_buf[ADC_BUFFER_SIZE];
    uint32_t pin_buf[PIN_BUFFER_SIZE];
    uint8_t cmd_buf[PROTO_MAX_COMMAND_PAYLOAD];
    uint8_t cmd_type;
    uint16_t cmd_len;

    osc_mode_reset_trigger_state();
    adc_sampler_start();
    if (osc_digital_enabled) {
        pin_monitor_start();
    }

    while (true) {
        usb_comm_task();
        status_led_update();

        /* Check for commands */
        if (usb_comm_receive_command(&cmd_type, cmd_buf, &cmd_len, sizeof(cmd_buf))) {
            switch (cmd_type) {
            case CMD_STOP:
                adc_sampler_stop();
                pin_monitor_stop();
                osc_mode_flush_adc_ready_buffers(adc_buf);
                osc_mode_send_adc_partial_buffer(adc_buf);
                osc_mode_report_adc_overruns();
                osc_mode_flush_pin_ready_buffers(pin_buf);
                osc_mode_send_pin_partial_buffer(pin_buf);
                osc_mode_report_pin_overruns();
                usb_comm_send_status(STATUS_OK);
                return -1;

            case CMD_MODE:
                adc_sampler_stop();
                pin_monitor_stop();
                osc_mode_flush_adc_ready_buffers(adc_buf);
                osc_mode_send_adc_partial_buffer(adc_buf);
                osc_mode_report_adc_overruns();
                osc_mode_flush_pin_ready_buffers(pin_buf);
                osc_mode_send_pin_partial_buffer(pin_buf);
                osc_mode_report_pin_overruns();
                if (cmd_len >= 1 && cmd_buf[0] <= MODE_OSCILLOSCOPE) {
                    usb_comm_send_status(STATUS_OK);
                    return cmd_buf[0];
                }
                usb_comm_send_error(STATUS_ERROR, "Invalid mode");
                return -1;

            case CMD_TRIGGER:
                if (osc_mode_apply_trigger_config(cmd_buf, cmd_len)) {
                    usb_comm_send_status(STATUS_OK);
                } else {
                    usb_comm_send_error(STATUS_ERROR, "Invalid trigger configuration");
                }
                break;

            case CMD_CONFIG:
                if (osc_mode_apply_config(cmd_buf, cmd_len)) {
                    usb_comm_send_status(STATUS_OK);
                } else {
                    usb_comm_send_error(STATUS_ERROR, "Invalid oscilloscope configuration");
                }
                break;

            default:
                break;
            }
        }

        /* Stream ADC data */
        osc_mode_send_adc_ready_buffer(adc_buf);
        osc_mode_report_adc_overruns();

        /* Stream digital pin data */
        if (osc_digital_enabled && pin_monitor_is_running()) {
            osc_mode_send_pin_ready_buffer(pin_buf);
        }
        osc_mode_report_pin_overruns();

    }

    return -1;
}

void osc_mode_stop(void) {
    adc_sampler_stop();
    pin_monitor_stop();
}
