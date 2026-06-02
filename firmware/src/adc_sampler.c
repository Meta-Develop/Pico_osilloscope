/**
 * adc_sampler.c — External ADC Sampler
 *
 * DMA-based continuous ADC sampling with ping-pong buffer scheme.
 * Round-robin across enabled external channels.
 */

#include "adc_sampler.h"
#include "config.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include <string.h>

static int dma_chan = -1;
static bool initialized = false;
static uint8_t active_channels = 0;
static uint8_t channel_mask_config = 0;
static bool running = false;
static float clock_divider = 0.0f;

/* DMA ring buffers */
static uint16_t __attribute__((aligned(4)))
    adc_buffers[ADC_BUFFER_COUNT][ADC_BUFFER_SIZE];
static uint16_t *dma_target_buffer = adc_buffers[0];
static volatile uint32_t dma_target_index = 0;
static uint64_t dma_target_start_ps = 0;
static volatile uint32_t read_index = 0;
static volatile uint32_t queued_count = 0;
static volatile uint64_t buffer_start_ps[ADC_BUFFER_COUNT];
static volatile uint16_t *partial_buf = adc_buffers[0];
static volatile uint64_t partial_start_ps = 0;
static volatile uint32_t partial_samples_ready = 0;
static volatile uint32_t overrun_count = 0;

#define ADC_SAMPLER_MAX_CLOCK_DIVIDER 65535.0f

uint64_t adc_sampler_sample_interval_ps(void) {
    uint32_t adc_clock_hz = clock_get_hz(clk_adc);
    double sample_period_cycles;

    if (adc_clock_hz == 0) {
        adc_clock_hz = ADC_CLOCK_HZ;
    }

    sample_period_cycles = 1.0 + (double)clock_divider;
    if (sample_period_cycles < (double)ADC_CONVERSION_CLOCKS) {
        sample_period_cycles = (double)ADC_CONVERSION_CLOCKS;
    }

    double rate_hz = (double)adc_clock_hz / sample_period_cycles;

    if (rate_hz < 1.0) {
        rate_hz = 1.0;
    }

    return (uint64_t)((1000000000000.0 / rate_hz) + 0.5);
}

static uint8_t first_active_channel(void) {
    for (uint8_t ch = 0; ch < ADC_CHANNELS; ch++) {
        if (channel_mask_config & (1u << ch)) {
            return ch;
        }
    }

    return 0;
}

static void adc_dma_irq_handler(void) {
    if (dma_chan >= 0 && (dma_hw->ints1 & (1u << dma_chan))) {
        uint64_t batch_start_ps = dma_target_start_ps;

        dma_hw->ints1 = (1u << dma_chan);

        if (queued_count >= (ADC_BUFFER_COUNT - 1u)) {
            read_index = (read_index + 1u) % ADC_BUFFER_COUNT;
            queued_count--;
            overrun_count++;
        }

        buffer_start_ps[dma_target_index] = batch_start_ps;
        queued_count++;

        dma_target_index = (dma_target_index + 1u) % ADC_BUFFER_COUNT;
        dma_target_buffer = adc_buffers[dma_target_index];
        dma_target_start_ps = batch_start_ps +
            ((uint64_t)ADC_BUFFER_SIZE * adc_sampler_sample_interval_ps());
        dma_channel_transfer_to_buffer_now(dma_chan, dma_target_buffer, ADC_BUFFER_SIZE);
    }
}

static void adc_sampler_capture_partial_buffer(void) {
    uint32_t remaining;
    uint32_t written;

    if (dma_chan < 0) {
        partial_samples_ready = 0;
        return;
    }

    remaining = dma_hw->ch[dma_chan].transfer_count;
    written = (remaining <= ADC_BUFFER_SIZE) ? (ADC_BUFFER_SIZE - remaining) : 0;
    dma_channel_abort(dma_chan);

    while (adc_fifo_get_level() > 0 && written < ADC_BUFFER_SIZE) {
        dma_target_buffer[written++] = adc_fifo_get();
    }

    partial_buf = dma_target_buffer;
    partial_start_ps = dma_target_start_ps;
    partial_samples_ready = written;
}

void adc_sampler_init(uint8_t channel_mask) {
    channel_mask_config = channel_mask & ADC_CHANNEL_MASK;

    adc_init();

    /* Count and configure active channels */
    active_channels = 0;
    for (uint8_t ch = 0; ch < ADC_CHANNELS; ch++) {
        if (channel_mask_config & (1u << ch)) {
            adc_gpio_init(GPIO_ADC_START + ch);
            active_channels++;
        }
    }

    if (active_channels == 0) {
        return;
    }

    adc_select_input(first_active_channel());

    /* Configure round-robin if multiple channels */
    if (active_channels > 1) {
        adc_set_round_robin(channel_mask_config);
    } else {
        adc_set_round_robin(0);
    }

    /* Free-running mode */
    adc_fifo_setup(
        true,   /* Enable FIFO */
        true,   /* Enable DMA request */
        1,      /* DREQ threshold */
        false,  /* No error bit */
        false   /* No byte shift (keep 12-bit) */
    );

    adc_set_clkdiv(clock_divider);

    if (!initialized) {
        dma_chan = dma_claim_unused_channel(true);
        dma_channel_config dc = dma_channel_get_default_config(dma_chan);
        channel_config_set_transfer_data_size(&dc, DMA_SIZE_16);
        channel_config_set_read_increment(&dc, false);
        channel_config_set_write_increment(&dc, true);
        channel_config_set_dreq(&dc, DREQ_ADC);

        dma_channel_configure(
            dma_chan,
            &dc,
            adc_buffers[0],
            &adc_hw->fifo,
            ADC_BUFFER_SIZE,
            false
        );

        dma_channel_set_irq1_enabled(dma_chan, true);
        irq_set_exclusive_handler(DMA_IRQ_1, adc_dma_irq_handler);
        irq_set_enabled(DMA_IRQ_1, true);
        initialized = true;
    }
}

void adc_sampler_start(void) {
    if (!initialized || running || active_channels == 0) return;

    queued_count = 0;
    read_index = 0;
    dma_target_index = 0;
    dma_target_buffer = adc_buffers[0];
    dma_target_start_ps = 0;
    partial_buf = adc_buffers[0];
    partial_start_ps = 0;
    partial_samples_ready = 0;
    overrun_count = 0;

    adc_fifo_drain();
    dma_channel_abort(dma_chan);

    dma_channel_transfer_to_buffer_now(dma_chan, dma_target_buffer, ADC_BUFFER_SIZE);

    adc_run(true);
    running = true;
}

void adc_sampler_stop(void) {
    if (!running) return;

    adc_run(false);
    while (!(adc_hw->cs & ADC_CS_READY_BITS)) {
        tight_loop_contents();
    }
    adc_sampler_capture_partial_buffer();
    adc_fifo_drain();
    running = false;
}

uint32_t adc_sampler_available(void) {
    return queued_count * ADC_BUFFER_SIZE;
}

uint32_t adc_sampler_take_overrun_count(void) {
    uint32_t irq_state = save_and_disable_interrupts();
    uint32_t count = overrun_count;

    overrun_count = 0;
    restore_interrupts(irq_state);

    return count;
}

uint32_t adc_sampler_read_partial(uint16_t *buffer,
                                  uint32_t count,
                                  uint64_t *start_time_ps,
                                  uint64_t *sample_interval_ps) {
    uint32_t available;
    uint32_t to_read;
    const uint16_t *source;
    uint64_t batch_start_ps;
    uint32_t irq_state;

    irq_state = save_and_disable_interrupts();

    if (partial_samples_ready == 0) {
        restore_interrupts(irq_state);
        return 0;
    }

    available = partial_samples_ready;
    to_read = (count < available) ? count : available;
    source = (const uint16_t *)partial_buf;
    batch_start_ps = partial_start_ps;

    partial_samples_ready = 0;
    restore_interrupts(irq_state);

    memcpy(buffer, source, to_read * sizeof(uint16_t));

    if (start_time_ps != NULL) {
        *start_time_ps = batch_start_ps;
    }

    if (sample_interval_ps != NULL) {
        *sample_interval_ps = adc_sampler_sample_interval_ps();
    }

    return to_read;
}

uint32_t adc_sampler_read(uint16_t *buffer,
                          uint32_t count,
                          uint64_t *start_time_ps,
                          uint64_t *sample_interval_ps) {
    uint32_t available;
    uint32_t to_read;
    const uint16_t *source;
    uint64_t batch_start_ps;
    uint32_t irq_state;

    irq_state = save_and_disable_interrupts();

    if (queued_count == 0) {
        restore_interrupts(irq_state);
        return 0;
    }

    available = ADC_BUFFER_SIZE;
    to_read = (count < available) ? count : available;
    source = (const uint16_t *)adc_buffers[read_index];
    batch_start_ps = buffer_start_ps[read_index];

    read_index = (read_index + 1u) % ADC_BUFFER_COUNT;
    queued_count--;
    restore_interrupts(irq_state);

    memcpy(buffer, source, to_read * sizeof(uint16_t));

    if (start_time_ps != NULL) {
        *start_time_ps = batch_start_ps;
    }

    if (sample_interval_ps != NULL) {
        *sample_interval_ps = adc_sampler_sample_interval_ps();
    }

    return to_read;
}

void adc_sampler_set_divider(uint16_t divider) {
    clock_divider = (float)divider;
    if (clock_divider > ADC_SAMPLER_MAX_CLOCK_DIVIDER) {
        clock_divider = ADC_SAMPLER_MAX_CLOCK_DIVIDER;
    }

    if (initialized) {
        adc_set_clkdiv(clock_divider);
    }
}

void adc_sampler_set_sample_rate(uint32_t sample_rate_hz) {
    uint32_t adc_clock_hz = clock_get_hz(clk_adc);
    double divider;

    if (sample_rate_hz == 0) {
        return;
    }

    if (sample_rate_hz > ADC_MAX_SAMPLE_RATE) {
        sample_rate_hz = ADC_MAX_SAMPLE_RATE;
    }

    if (adc_clock_hz == 0) {
        adc_clock_hz = ADC_CLOCK_HZ;
    }

    divider = ((double)adc_clock_hz / (double)sample_rate_hz) - 1.0;
    if (divider < 0.0) {
        divider = 0.0;
    }

    clock_divider = (float)divider;
    if (clock_divider > ADC_SAMPLER_MAX_CLOCK_DIVIDER) {
        clock_divider = ADC_SAMPLER_MAX_CLOCK_DIVIDER;
    }

    if (initialized) {
        adc_set_clkdiv(clock_divider);
    }
}

uint8_t adc_sampler_channel_count(void) {
    return active_channels;
}

bool adc_sampler_is_running(void) {
    return running;
}
