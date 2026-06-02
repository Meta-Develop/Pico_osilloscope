/**
 * config.h — Pico Oscilloscope Configuration
 *
 * Pin mapping, protocol constants, and hardware configuration
 * for both Hat Mode and Oscilloscope Mode.
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ---------- Operating Modes ---------- */
#define MODE_HAT          0   /* All GPIO as digital logic */
#define MODE_OSCILLOSCOPE 1   /* 3ch external ADC + remaining digital */

/* ---------- GPIO Configuration ---------- */
#define GPIO_COUNT        30  /* GPIO0-GPIO29 */
#define GPIO_LED          25  /* Onboard LED */
#define GPIO_ADC_START    26  /* First external ADC-capable GPIO */
#define GPIO_ADC_END      28  /* Last external ADC-capable GPIO */
#define GPIO_ADC_VSYS     29  /* Internal VSYS/3 ADC input on Pico 2 */

/* GPIO23 and GPIO24 are not exposed on Pico 2 */
#define GPIO_NOT_EXPOSED_0 23
#define GPIO_NOT_EXPOSED_1 24

/* Hat mode keeps the existing GPIO0-GPIO29 digital output schema. */
/* GPIO29 is internal on Pico 2 and is not an oscilloscope analog probe. */
/* Oscilloscope mode digital: GPIO0-22 */
#define HAT_DIGITAL_MASK  0x3C7FFFFF  /* GPIO0-22, GPIO26-29 (bit mask) */
#define OSC_DIGITAL_MASK  0x007FFFFF  /* GPIO0-22 (bit mask) */

/* ---------- Clock Configuration ---------- */
#define SYSTEM_CLOCK_HZ   150000000u /* Default RP2350 system clock */
#define ADC_CLOCK_HZ      48000000u  /* Default ADC clock */
#define ADC_CONVERSION_CLOCKS 96u
#define PIO_SAMPLE_LOOP_CYCLES 2u

/* ---------- ADC Configuration ---------- */
#define ADC_CHANNELS      3   /* External ADC0-ADC2 (GPIO26-GPIO28) */
#define ADC_CHANNEL_MASK  0x07u
#define ADC_RESOLUTION    12  /* 12-bit */
#define ADC_MAX_VALUE     4095
#define ADC_VREF          3.3f
#define ADC_MAX_SAMPLE_RATE 500000  /* 500 ksps shared */

/* Default sample rate per external channel */
#define ADC_DEFAULT_RATE  (ADC_MAX_SAMPLE_RATE / ADC_CHANNELS)

/* ---------- Sampling Buffers ---------- */
#define ADC_BUFFER_SIZE   4092   /* Samples per ADC buffer; divisible by ADC_CHANNELS */
#define PIN_BUFFER_SIZE   4096   /* GPIO snapshots per buffer */
#define USB_TX_BUFFER_SIZE 8192  /* USB CDC TX FIFO bytes */

/* DMA ring buffers */
#define ADC_BUFFER_COUNT  4
#define PIN_BUFFER_COUNT  8

/* ---------- PIO Configuration ---------- */
/* PIO0: primary digital sampling */
/* PIO1: secondary / oscilloscope digital */
#define PIO_SAMPLE_PIN_BASE  0   /* Start sampling from GPIO0 */
#define PIO_SAMPLE_PIN_COUNT 30  /* Sample GPIO0-29 */

/* ---------- Communication Protocol ---------- */
#define PROTO_SYNC        0xAA

/* Message types: Pico -> PC */
#define MSG_PIN_DATA      0x01  /* GPIO pin state snapshots */
#define MSG_ADC_DATA      0x02  /* ADC sample data */
#define MSG_TRIGGER       0x03  /* Trigger event */
#define MSG_PIN_BATCH     0x04  /* Timestamped GPIO snapshot batch */
#define MSG_ADC_BATCH     0x05  /* Timestamped ADC sample batch */
#define MSG_PIN_EDGE_BATCH 0x06 /* Timestamped GPIO edge batch */
#define MSG_PIN_PACKED_BATCH 0x07 /* Timestamped bit-packed GPIO snapshot batch */
#define MSG_STATUS        0x20  /* Status response */
#define MSG_ERROR         0xFF  /* Error */

/* Command types: PC -> Pico */
#define CMD_CONFIG        0x10  /* Configuration */
#define CMD_START         0x11  /* Start sampling */
#define CMD_STOP          0x12  /* Stop sampling */
#define CMD_MODE          0x13  /* Switch mode */
#define CMD_TRIGGER       0x14  /* Configure trigger */

/* Configuration item identifiers for CMD_CONFIG */
#define CFG_HAT_PIN_DIVIDER     0x01  /* [id][float32 divider] */
#define CFG_HAT_PIN_MASK        0x02  /* [id][uint32 pin mask LE] */
#define CFG_HAT_STREAM_MODE     0x03  /* [id][uint8 stream mode] */
/* [id][enable][pin][edge][reserved][pre_us][post_us][timeout_ms] */
#define CFG_HAT_DIGITAL_TRIGGER 0x04
#define CFG_HAT_PIN_RATE        0x05  /* [id][uint32 snapshot_rate_hz LE] */
#define CFG_OSC_ADC_DIVIDER     0x10  /* [id][uint16 divider LE] */
#define CFG_OSC_DIGITAL_ENABLE  0x11  /* [id][enable][reserved] */
#define CFG_OSC_PIN_DIVIDER     0x12  /* [id][float32 divider] */
#define CFG_OSC_PIN_MASK        0x13  /* [id][uint32 pin mask LE] */
#define CFG_OSC_STREAM_MODE     0x14  /* [id][uint8 stream mode] */
#define CFG_OSC_PIN_RATE        0x15  /* [id][uint32 snapshot_rate_hz LE] */
#define CFG_OSC_ADC_RATE        0x16  /* [id][uint32 aggregate_sample_rate_hz LE] */

/* Digital stream mode values */
#define DIGITAL_STREAM_RAW      0x00
#define DIGITAL_STREAM_EDGE     0x01
#define DIGITAL_STREAM_PACKED   0x02

/* Protocol limits */
#define PROTO_MAX_PAYLOAD 8192
#define PROTO_MAX_COMMAND_PAYLOAD 256
#define PROTO_HEADER_SIZE 4     /* SYNC + TYPE + LENGTH(2) */
#define PROTO_CRC_SIZE    1
#define PROTO_ADC_BATCH_OVERHEAD 20
#define PROTO_PIN_BATCH_OVERHEAD 24
#define PROTO_PIN_EDGE_BATCH_OVERHEAD 24
#define PROTO_PIN_PACKED_BATCH_OVERHEAD 24
#define USB_STREAM_CHUNK_TARGET_PS 1000000000ull

/* ---------- CRC-8 MAXIM ---------- */
#define CRC8_POLY         0x31
#define CRC8_INIT         0x00

/* ---------- Trigger Configuration ---------- */
#define TRIGGER_NONE      0
#define TRIGGER_RISING    1
#define TRIGGER_FALLING   2
#define TRIGGER_BOTH      3

#define HAT_TRIGGER_MAX_PRE_SAMPLES    PIN_BUFFER_SIZE
#define HAT_TRIGGER_MAX_POST_SAMPLES   (PIN_BUFFER_SIZE * 8u)

/* ---------- Status Codes ---------- */
#define STATUS_OK         0x00
#define STATUS_BUSY       0x01
#define STATUS_ERROR      0x02
#define STATUS_OVERFLOW   0x03

/* ---------- Timing ---------- */
#define LED_BLINK_MS      500   /* Status LED blink interval */
#define USB_POLL_MS       1     /* USB polling interval */
#define USB_WRITE_TIMEOUT_MS 1000

#endif /* CONFIG_H */
