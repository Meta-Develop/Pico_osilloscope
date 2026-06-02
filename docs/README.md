# Documentation

Additional documentation for the Pico Oscilloscope project.

## Reference

- [Raspberry Pi Pico 2 Datasheet](https://datasheets.raspberrypi.com/pico/pico-2-datasheet.pdf)
- [RP2350 Datasheet](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf)
- [Pico SDK Documentation](https://www.raspberrypi.com/documentation/microcontrollers/c_sdk.html)
- [PIO Programming Guide](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf#section_pio)

## Modes

### Hat Mode

External target GPIO pins are monitored as digital logic. PIO state machines
sample pins simultaneously for high-speed capture. GPIO26-GPIO28 are explicitly
used as digital inputs, not ADC. GPIO29 is an internal Pico 2 board signal, not
an external target pin. Ideal for monitoring another Pico's bus signals, SPI,
I2C, UART, etc.

### Oscilloscope Mode

3-channel 12-bit external analog sampling via ADC0-ADC2 (GPIO26-GPIO28)
using DMA for continuous capture at up to 500 ksps. ADC3 on GPIO29 is Pico 2
internal VSYS/3 measurement and is not part of the default external
oscilloscope capture. Remaining GPIO0-22 serve as digital logic channels.
Supports edge-based triggering on any external ADC channel.
