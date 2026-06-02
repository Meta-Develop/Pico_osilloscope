# Hardware

Hat board design files for the Pico Oscilloscope.

## Overview

The hat board stacks directly on a target Raspberry Pi Pico 2, routing the available
external GPIO signals to the oscilloscope Pico 2 for monitoring.

## Design Files

*(KiCad design files will be added in a future phase)*

## Pin Header Layout

The hat connects the oscilloscope Pico's available external GPIO signals one-to-one
with the target Pico signals exposed on the 40-pin headers. GPIO29 is internal on
Pico 2 and is not routed as an external target header pin. See `README.md` in the
project root for the complete pin mapping.

## Signal Considerations

- All signals are 3.3V CMOS logic
- No level shifting needed for Pico-to-Pico monitoring
- For higher voltage targets, voltage dividers should be added to the hat PCB
- Maximum input voltage: 3.6V (absolute maximum for RP2350)
