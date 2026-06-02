/**
 * pin_monitor.c — PIO-Based GPIO Pin Monitor
 *
 * Uses PIO to sample the configured GPIO input span in parallel at high speed.
 * DMA transfers snapshots to memory buffer for processing.
 */

#include "pin_monitor.h"
#include "config.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

/* PIO program: read the configured GPIO input span and push to FIFO. */
static uint16_t pin_sample_program[] = { 0, 0 };

static struct pio_program pin_sample_program_struct = {
    .instructions = pin_sample_program,
    .length = 2,
    .origin = -1,
};

static PIO pio = pio0;
static uint sm = 0;
static uint program_offset = 0;
static int dma_chan = -1;
static bool initialized = false;
static uint32_t pin_mask_config;
static bool running = false;
static float clock_divider = 1.0f;

/* DMA ring buffers */
static uint32_t __attribute__((aligned(PIN_BUFFER_SIZE * sizeof(uint32_t))))
    pin_buffers[PIN_BUFFER_COUNT][PIN_BUFFER_SIZE];
static uint32_t *dma_target_buffer = pin_buffers[0];
static volatile uint32_t dma_target_index = 0;
static uint64_t dma_target_start_ps = 0;
static volatile uint32_t read_index = 0;
static volatile uint32_t queued_count = 0;
static volatile uint64_t buffer_start_ps[PIN_BUFFER_COUNT];
static volatile uint32_t *partial_buffer = pin_buffers[0];
static volatile uint64_t partial_start_ps = 0;
static volatile uint32_t partial_count = 0;
static volatile uint32_t overrun_count = 0;

#define PIN_MONITOR_MAX_CLOCK_DIVIDER 65535.0f

uint64_t pin_monitor_sample_interval_ps(void) {
    uint32_t system_clock_hz = clock_get_hz(clk_sys);

    if (system_clock_hz == 0) {
        system_clock_hz = SYSTEM_CLOCK_HZ;
    }

    double rate_hz = (double)system_clock_hz /
                     ((double)PIO_SAMPLE_LOOP_CYCLES * (double)clock_divider);

    if (rate_hz < 1.0) {
        rate_hz = 1.0;
    }

    return (uint64_t)((1000000000000.0 / rate_hz) + 0.5);
}

static void pin_monitor_configure_inputs(uint32_t pin_mask) {
    for (uint i = 0; i < GPIO_COUNT; i++) {
        if (pin_mask & (1u << i)) {
            pio_gpio_init(pio, i);
            gpio_set_dir(i, GPIO_IN);
            gpio_disable_pulls(i);
        }
    }
}

static void pin_monitor_configure_sm(void) {
    pio_sm_set_enabled(pio, sm, false);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_restart(pio, sm);

    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, program_offset, program_offset + 1);
    sm_config_set_in_pins(&c, PIO_SAMPLE_PIN_BASE);
    sm_config_set_in_shift(&c, false, false, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, clock_divider);

    pio_sm_init(pio, sm, program_offset, &c);
}

static void pin_monitor_capture_partial_buffer(void) {
    uint32_t remaining;
    uint32_t written;

    if (dma_chan < 0) {
        partial_count = 0;
        return;
    }

    remaining = dma_hw->ch[dma_chan].transfer_count;
    written = (remaining <= PIN_BUFFER_SIZE) ? (PIN_BUFFER_SIZE - remaining) : 0;
    dma_channel_abort(dma_chan);

    while (!pio_sm_is_rx_fifo_empty(pio, sm) && written < PIN_BUFFER_SIZE) {
        dma_target_buffer[written++] = pio->rxf[sm];
    }

    partial_buffer = dma_target_buffer;
    partial_start_ps = dma_target_start_ps;
    partial_count = written;
}

/* DMA completion interrupt handler */
static void dma_irq_handler(void) {
    if (dma_chan >= 0 && (dma_hw->ints0 & (1u << dma_chan))) {
        uint64_t batch_start_ps = dma_target_start_ps;

        dma_hw->ints0 = (1u << dma_chan);

        if (queued_count >= (PIN_BUFFER_COUNT - 1u)) {
            read_index = (read_index + 1u) % PIN_BUFFER_COUNT;
            queued_count--;
            overrun_count++;
        }

        buffer_start_ps[dma_target_index] = batch_start_ps;
        queued_count++;

        dma_target_index = (dma_target_index + 1u) % PIN_BUFFER_COUNT;
        dma_target_buffer = pin_buffers[dma_target_index];
        dma_target_start_ps = batch_start_ps +
            ((uint64_t)PIN_BUFFER_SIZE * pin_monitor_sample_interval_ps());
        dma_channel_transfer_to_buffer_now(dma_chan, dma_target_buffer, PIN_BUFFER_SIZE);
    }
}

void pin_monitor_init(uint32_t pin_mask) {
    pin_mask_config = pin_mask;

    pin_monitor_configure_inputs(pin_mask_config);

    if (!initialized) {
        pin_sample_program[0] = pio_encode_in(pio_pins, 32);
        pin_sample_program[1] = pio_encode_push(false, true);
        program_offset = pio_add_program(pio, &pin_sample_program_struct);

        dma_chan = dma_claim_unused_channel(true);
        dma_channel_config dc = dma_channel_get_default_config(dma_chan);
        channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
        channel_config_set_read_increment(&dc, false);
        channel_config_set_write_increment(&dc, true);
        channel_config_set_dreq(&dc, pio_get_dreq(pio, sm, false));

        dma_channel_configure(
            dma_chan,
            &dc,
            pin_buffers[0],
            &pio->rxf[sm],
            PIN_BUFFER_SIZE,
            false
        );

        dma_channel_set_irq0_enabled(dma_chan, true);
        irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
        irq_set_enabled(DMA_IRQ_0, true);
        initialized = true;
    }

    pin_monitor_configure_sm();
}

void pin_monitor_start(void) {
    if (!initialized || running) return;

    queued_count = 0;
    read_index = 0;
    dma_target_index = 0;
    dma_target_buffer = pin_buffers[0];
    dma_target_start_ps = 0;
    partial_buffer = pin_buffers[0];
    partial_start_ps = 0;
    partial_count = 0;
    overrun_count = 0;

    pio_sm_clear_fifos(pio, sm);
    pio_sm_restart(pio, sm);
    dma_channel_abort(dma_chan);

    /* Start DMA before enabling the state machine. */
    dma_channel_transfer_to_buffer_now(dma_chan, dma_target_buffer, PIN_BUFFER_SIZE);

    pio_sm_set_enabled(pio, sm, true);
    running = true;
}

void pin_monitor_stop(void) {
    if (!running) return;

    pio_sm_set_enabled(pio, sm, false);
    pin_monitor_capture_partial_buffer();
    pio_sm_clear_fifos(pio, sm);
    running = false;
}

uint32_t pin_monitor_read_once(void) {
    return gpio_get_all();
}

uint32_t pin_monitor_available(void) {
    return queued_count * PIN_BUFFER_SIZE;
}

uint32_t pin_monitor_take_overrun_count(void) {
    uint32_t irq_state = save_and_disable_interrupts();
    uint32_t count = overrun_count;

    overrun_count = 0;
    restore_interrupts(irq_state);

    return count;
}

uint32_t pin_monitor_read_partial(uint32_t *buffer,
                                  uint32_t count,
                                  uint64_t *start_time_ps,
                                  uint64_t *sample_interval_ps) {
    uint32_t available;
    uint32_t to_read;
    const uint32_t *source;
    uint64_t batch_start_ps;
    uint32_t irq_state;

    irq_state = save_and_disable_interrupts();

    if (partial_count == 0) {
        restore_interrupts(irq_state);
        return 0;
    }

    available = partial_count;
    to_read = (count < available) ? count : available;
    source = (const uint32_t *)partial_buffer;
    batch_start_ps = partial_start_ps;

    partial_count = 0;
    restore_interrupts(irq_state);

    for (uint32_t index = 0; index < to_read; index++) {
        buffer[index] = source[index] & pin_mask_config;
    }

    if (start_time_ps != NULL) {
        *start_time_ps = batch_start_ps;
    }

    if (sample_interval_ps != NULL) {
        *sample_interval_ps = pin_monitor_sample_interval_ps();
    }

    return to_read;
}

uint32_t pin_monitor_read(uint32_t *buffer,
                          uint32_t count,
                          uint64_t *start_time_ps,
                          uint64_t *sample_interval_ps) {
    uint32_t available;
    uint32_t to_read;
    const uint32_t *source;
    uint64_t batch_start_ps;
    uint32_t irq_state;

    irq_state = save_and_disable_interrupts();

    if (queued_count == 0) {
        restore_interrupts(irq_state);
        return 0;
    }

    available = PIN_BUFFER_SIZE;
    to_read = (count < available) ? count : available;
    source = (const uint32_t *)pin_buffers[read_index];
    batch_start_ps = buffer_start_ps[read_index];

    read_index = (read_index + 1u) % PIN_BUFFER_COUNT;
    queued_count--;
    restore_interrupts(irq_state);

    for (uint32_t i = 0; i < to_read; i++) {
        buffer[i] = source[i] & pin_mask_config;
    }

    if (start_time_ps != NULL) {
        *start_time_ps = batch_start_ps;
    }

    if (sample_interval_ps != NULL) {
        *sample_interval_ps = pin_monitor_sample_interval_ps();
    }

    return to_read;
}

bool pin_monitor_is_running(void) {
    return running;
}

bool pin_monitor_set_mask(uint32_t pin_mask) {
    if (pin_mask == 0) {
        return false;
    }

    pin_mask_config = pin_mask;
    pin_monitor_configure_inputs(pin_mask_config);
    return true;
}

uint32_t pin_monitor_get_mask(void) {
    return pin_mask_config;
}

void pin_monitor_set_divider(float divider) {
    if (divider < 1.0f) {
        divider = 1.0f;
    }
    if (divider > PIN_MONITOR_MAX_CLOCK_DIVIDER) {
        divider = PIN_MONITOR_MAX_CLOCK_DIVIDER;
    }

    clock_divider = divider;

    if (initialized) {
        pio_sm_set_clkdiv(pio, sm, clock_divider);
    }
}

void pin_monitor_set_sample_rate(uint32_t sample_rate_hz) {
    uint32_t system_clock_hz = clock_get_hz(clk_sys);
    double divider;

    if (sample_rate_hz == 0) {
        return;
    }

    if (system_clock_hz == 0) {
        system_clock_hz = SYSTEM_CLOCK_HZ;
    }

    divider = (double)system_clock_hz /
              ((double)PIO_SAMPLE_LOOP_CYCLES * (double)sample_rate_hz);
    pin_monitor_set_divider((float)divider);
}
