"""
main.py — Pico Oscilloscope CLI

Command-line interface for the Pico Oscilloscope.
Supports capture, monitoring, CSV export, and JSON status output.

Usage:
    python main.py status --port COM3
    python main.py capture --port COM3 --mode hat --duration 5 --output data.csv
    python main.py monitor --port COM3 --mode hat
    python main.py config --port COM3 --mode oscilloscope --trigger rising --channel 0 --level 2048
"""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import signal
import sys
import time
from datetime import datetime
from protocol_analyzer import (
    DigitalCapture,
    decode_dshot,
    decode_i2c,
    decode_spi,
    decode_uart,
    format_active_pin_summary,
    load_capture_csv,
    summarize_active_pins,
)
from serial_reader import (
    SerialReader,
    MODE_HAT,
    MODE_OSCILLOSCOPE,
    MSG_PIN_DATA,
    MSG_ADC_DATA,
    MSG_TRIGGER,
    MSG_PIN_BATCH,
    MSG_PIN_EDGE_BATCH,
    MSG_PIN_PACKED_BATCH,
    MSG_ADC_BATCH,
    MSG_STATUS,
    MSG_ERROR,
    STATUS_OK,
    STATUS_OVERFLOW,
    DIGITAL_STREAM_RAW,
    DIGITAL_STREAM_EDGE,
    DIGITAL_STREAM_PACKED,
    TRIGGER_NONE,
    TRIGGER_RISING,
    TRIGGER_FALLING,
    TRIGGER_BOTH,
)

# GPIO pin names for display
HAT_PIN_COUNT = 30
ADC_CHANNELS = 3
ADC_GPIO_START = 26
ADC_MAX_VALUE = 4095
TIME_SCALE_PS = 1_000_000_000_000
OSC_DIGITAL_PIN_MASK = (1 << 23) - 1
HAT_DIGITAL_PIN_MASK = OSC_DIGITAL_PIN_MASK | 0x3C000000
DIGITAL_EXPORT_FULL = "full"
DIGITAL_EXPORT_EDGE = "edge"
DIGITAL_CAPTURE_HEURISTIC_RAW_BYTES_PER_SAMPLE = 4
DIGITAL_CAPTURE_HEURISTIC_WARNING_RAW_BYTES = 4 * 1024 * 1024
DIGITAL_CAPTURE_HEURISTIC_WARNING_SAMPLES = 250_000
DIGITAL_CAPTURE_SHORT_SPAN_WARNING_RATIO = 0.75
DIGITAL_CAPTURE_SHORT_SPAN_WARNING_MIN_PS = 5_000_000_000
DIGITAL_STREAM_BUDGET_BYTES_PER_SECOND = 800_000.0
DIGITAL_STREAM_MAX_AUTO_RATE_HZ = 3_000_000
DIGITAL_STREAM_EDGE_AUTO_RATE_HZ = 3_000_000
ADC_STREAM_BYTES_PER_SAMPLE = 2.0
OSC_DEFAULT_ADC_SAMPLE_RATE_HZ = 200_000
OSC_STREAM_AUTO_BUDGET_BYTES_PER_SECOND = 700_000.0
OSC_STREAM_WARNING_BUDGET_BYTES_PER_SECOND = 900_000.0
OSC_DIGITAL_STREAM_MAX_AUTO_RATE_HZ = 100_000
OSC_DIGITAL_STREAM_MIN_AUTO_RATE_HZ = 10_000
DIGITAL_STREAM_CHOICES = {
    "raw": DIGITAL_STREAM_RAW,
    "edge": DIGITAL_STREAM_EDGE,
    "packed": DIGITAL_STREAM_PACKED,
}
DIGITAL_TRIGGER_EDGE_CHOICES = {
    "rising": TRIGGER_RISING,
    "falling": TRIGGER_FALLING,
    "both": TRIGGER_BOTH,
}
OSC_TRIGGER_MODE_CHOICES = DIGITAL_TRIGGER_EDGE_CHOICES
DEFAULT_HAT_TRIGGER_EDGE = "rising"
DEFAULT_HAT_PRE_TRIGGER_US = 0
DEFAULT_HAT_POST_TRIGGER_US = 1000
DEFAULT_HAT_TRIGGER_TIMEOUT_MS = 1000
HAT_TRIGGER_BASE_SAMPLE_RATE_HZ = 180_000_000.0
HAT_TRIGGER_MAX_PRE_SAMPLES = 4096
HAT_TRIGGER_MAX_POST_SAMPLES = 4096 * 8

# Interrupt flag for clean shutdown
running = True


def signal_handler(sig, frame):
    global running
    running = False


signal.signal(signal.SIGINT, signal_handler)


def batch_timestamp_seconds(start_time_ps: int, index: int, interval_ps: int) -> float:
    """Convert a batch-relative timestamp to seconds."""
    return (start_time_ps + index * interval_ps) / 1_000_000_000_000.0


def seconds_to_picoseconds(seconds: float) -> int:
    """Convert seconds to picoseconds."""
    return int(round(seconds * TIME_SCALE_PS))


def picoseconds_to_seconds(timestamp_ps: int) -> float:
    """Convert picoseconds to seconds."""
    return timestamp_ps / TIME_SCALE_PS


def entry_timestamp_ps(entry: dict) -> int:
    """Return the exact timestamp for a capture entry."""
    if "timestamp_ps" in entry:
        return int(entry["timestamp_ps"])
    return seconds_to_picoseconds(float(entry["timestamp"]))


def pin_entry_raw_sample_index(entry: dict) -> int:
    """Return the raw sample index for a digital capture entry."""
    if "raw_sample_index" in entry:
        return int(entry["raw_sample_index"])
    if "sample_index" in entry:
        return int(entry["sample_index"])
    return int(entry["index"])


def compress_pin_data(pin_data: list[dict]) -> list[dict]:
    """Collapse digital samples to the first row plus rows where GPIO state changes."""
    compressed: list[dict] = []
    previous_snapshot = None
    previous_timestamp_ps = None
    previous_raw_sample_index = None

    for entry in pin_data:
        snapshot = entry["gpio_raw"]
        raw_sample_index = pin_entry_raw_sample_index(entry)
        timestamp_ps = entry_timestamp_ps(entry)

        if previous_snapshot is not None and snapshot == previous_snapshot:
            continue

        delta_samples = 0 if previous_raw_sample_index is None else raw_sample_index - previous_raw_sample_index
        delta_time_ps = 0 if previous_timestamp_ps is None else timestamp_ps - previous_timestamp_ps
        changed_mask = 0 if previous_snapshot is None else snapshot ^ previous_snapshot

        compressed.append({
            "index": len(compressed),
            "raw_sample_index": raw_sample_index,
            "timestamp": picoseconds_to_seconds(timestamp_ps),
            "timestamp_ps": timestamp_ps,
            "delta_samples": delta_samples,
            "delta_time_ps": delta_time_ps,
            "gpio_raw": snapshot,
            "changed_mask": changed_mask,
        })

        previous_snapshot = snapshot
        previous_timestamp_ps = timestamp_ps
        previous_raw_sample_index = raw_sample_index

    return compressed


def format_duration_ps(duration_ps: int) -> str:
    """Format a picosecond duration using a readable unit."""
    absolute_ps = abs(duration_ps)

    if absolute_ps >= 1_000_000_000_000:
        return f"{duration_ps / 1_000_000_000_000:.6f}s"
    if absolute_ps >= 1_000_000_000:
        return f"{duration_ps / 1_000_000_000:.3f}ms"
    if absolute_ps >= 1_000_000:
        return f"{duration_ps / 1_000_000:.3f}us"
    if absolute_ps >= 1_000:
        return f"{duration_ps / 1_000:.3f}ns"
    return f"{duration_ps}ps"


def capture_entries_span_ps(entries: list[dict]) -> int:
    """Return the measured span covered by a capture stream."""
    if len(entries) < 2:
        return 0
    return max(0, entry_timestamp_ps(entries[-1]) - entry_timestamp_ps(entries[0]))


def format_byte_count(byte_count: int) -> str:
    """Format a byte count using a readable binary unit."""
    size = float(byte_count)
    for unit in ("B", "KiB", "MiB", "GiB"):
        if abs(size) < 1024.0 or unit == "GiB":
            if unit == "B":
                return f"{int(size)}{unit}"
            return f"{size:.1f}{unit}"
        size /= 1024.0
    return f"{int(byte_count)}B"


def parse_sample_rate(value: str) -> int:
    """Parse a positive sample rate with optional k or m suffix."""
    text = value.strip().lower()
    multiplier = 1.0

    if text.endswith("ksps"):
        text = text[:-4]
        multiplier = 1_000.0
    elif text.endswith("msps"):
        text = text[:-4]
        multiplier = 1_000_000.0
    elif text.endswith("khz"):
        text = text[:-3]
        multiplier = 1_000.0
    elif text.endswith("mhz"):
        text = text[:-3]
        multiplier = 1_000_000.0
    elif text.endswith("k"):
        text = text[:-1]
        multiplier = 1_000.0
    elif text.endswith("m"):
        text = text[:-1]
        multiplier = 1_000_000.0

    try:
        rate = int(round(float(text) * multiplier))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid sample rate: {value}") from exc

    if rate <= 0:
        raise argparse.ArgumentTypeError("sample rate must be greater than zero")
    return rate


def format_sample_rate(sample_rate_hz: int) -> str:
    """Format a sample rate using compact units."""
    if sample_rate_hz >= 1_000_000:
        return f"{sample_rate_hz / 1_000_000:.3f}MS/s"
    if sample_rate_hz >= 1_000:
        return f"{sample_rate_hz / 1_000:.3f}kS/s"
    return f"{sample_rate_hz}S/s"


def pin_count_from_mask(pin_mask: int) -> int:
    """Return the number of enabled GPIO bits."""
    return pin_mask.bit_count()


def digital_bytes_per_sample(stream_mode: int, pin_mask: int) -> float:
    """Estimate USB payload bytes per digital sample."""
    if stream_mode == DIGITAL_STREAM_PACKED:
        return max(pin_count_from_mask(pin_mask) / 8.0, 1.0 / 8.0)
    return DIGITAL_CAPTURE_HEURISTIC_RAW_BYTES_PER_SAMPLE


def auto_digital_sample_rate(
    stream_mode: int,
    pin_mask: int,
    budget_bytes_per_second: float = DIGITAL_STREAM_BUDGET_BYTES_PER_SECOND,
    max_rate_hz: int = DIGITAL_STREAM_MAX_AUTO_RATE_HZ,
    min_rate_hz: int = 1,
) -> int:
    """Choose a conservative digital sample rate for sustained USB streaming."""
    if stream_mode == DIGITAL_STREAM_EDGE:
        return DIGITAL_STREAM_EDGE_AUTO_RATE_HZ

    bytes_per_sample = digital_bytes_per_sample(stream_mode, pin_mask)
    sample_rate = int(max(0.0, budget_bytes_per_second) / bytes_per_sample)
    return max(min_rate_hz, min(sample_rate, max_rate_hz))


def default_osc_adc_sample_rate(args) -> int:
    """Return the oscilloscope ADC rate used by capture/monitor commands."""
    return args.adc_rate if args.adc_rate is not None else OSC_DEFAULT_ADC_SAMPLE_RATE_HZ


def auto_osc_digital_sample_rate(stream_mode: int, pin_mask: int, adc_sample_rate_hz: int) -> int:
    """Choose a digital rate that shares USB bandwidth with oscilloscope ADC data."""
    if stream_mode == DIGITAL_STREAM_EDGE:
        return DIGITAL_STREAM_EDGE_AUTO_RATE_HZ

    remaining_budget = (
        OSC_STREAM_AUTO_BUDGET_BYTES_PER_SECOND
        - adc_sample_rate_hz * ADC_STREAM_BYTES_PER_SAMPLE
    )
    minimum_budget = digital_bytes_per_sample(stream_mode, pin_mask) * OSC_DIGITAL_STREAM_MIN_AUTO_RATE_HZ
    return auto_digital_sample_rate(
        stream_mode,
        pin_mask,
        budget_bytes_per_second=max(remaining_budget, minimum_budget),
        max_rate_hz=OSC_DIGITAL_STREAM_MAX_AUTO_RATE_HZ,
        min_rate_hz=OSC_DIGITAL_STREAM_MIN_AUTO_RATE_HZ,
    )


def estimate_stream_payload_rate(
    adc_sample_rate_hz: int | None,
    digital_sample_rate_hz: int | None,
    stream_mode: int,
    pin_mask: int,
) -> float:
    """Estimate sustained USB payload bytes per second for configured streams."""
    estimated_rate = 0.0
    if adc_sample_rate_hz is not None:
        estimated_rate += adc_sample_rate_hz * ADC_STREAM_BYTES_PER_SAMPLE
    if digital_sample_rate_hz is not None and stream_mode != DIGITAL_STREAM_EDGE:
        estimated_rate += digital_sample_rate_hz * digital_bytes_per_sample(stream_mode, pin_mask)
    return estimated_rate


def maybe_warn_stream_transport_budget(
    adc_sample_rate_hz: int | None,
    digital_sample_rate_hz: int | None,
    stream_mode: int,
    pin_mask: int,
) -> None:
    """Warn when the requested sustained stream is likely to outrun USB CDC."""
    estimated_payload_rate = estimate_stream_payload_rate(
        adc_sample_rate_hz,
        digital_sample_rate_hz,
        stream_mode,
        pin_mask,
    )
    if estimated_payload_rate <= OSC_STREAM_WARNING_BUDGET_BYTES_PER_SECOND:
        return

    print(
        "Warning: requested stream rate may exceed sustained USB throughput: "
        f"estimated_payload~={format_byte_count(int(estimated_payload_rate))}/s "
        f"budget~={format_byte_count(int(OSC_STREAM_WARNING_BUDGET_BYTES_PER_SECOND))}/s",
        file=sys.stderr,
    )


def resolve_capture_digital_stream_mode(args) -> int:
    """Return the device-side digital stream mode for capture."""
    if getattr(args, "digital_stream", None) is not None:
        return DIGITAL_STREAM_CHOICES[args.digital_stream]
    if args.digital_export == DIGITAL_EXPORT_EDGE:
        return DIGITAL_STREAM_EDGE
    return DIGITAL_STREAM_PACKED


def ensure_rate_options_compatible(args) -> None:
    """Reject ambiguous sample-rate options."""
    pin_rate = getattr(args, "pin_rate", None)
    pin_divider = getattr(args, "pin_divider", None)
    if pin_rate is not None and pin_divider is not None:
        raise ValueError("use either --pin-rate or --pin-divider, not both")


def build_digital_capture_from_entries(pin_data: list[dict]) -> DigitalCapture:
    """Build a DigitalCapture from in-memory digital samples."""
    return DigitalCapture(
        timestamps_ps=[entry_timestamp_ps(entry) for entry in pin_data],
        snapshots=[entry["gpio_raw"] for entry in pin_data],
        pin_count=HAT_PIN_COUNT,
        sample_indexes=[pin_entry_raw_sample_index(entry) for entry in pin_data],
    )


def emit_active_pin_summary(capture: DigitalCapture) -> None:
    """Print the active-pin summary to stderr."""
    print(format_active_pin_summary(summarize_active_pins(capture)), file=sys.stderr)


def maybe_warn_pre_capture_digital_overflow(
    duration_s: float,
    sample_rate_hz: int,
    bytes_per_sample: float,
) -> None:
    """Warn when the requested digital capture is heuristically likely to overflow."""
    if duration_s <= 0 or sample_rate_hz <= 0 or bytes_per_sample <= 0:
        return

    estimated_samples = max(0, int(round(duration_s * sample_rate_hz)))
    estimated_raw_bytes = int(round(estimated_samples * bytes_per_sample))

    if (
        estimated_raw_bytes < DIGITAL_CAPTURE_HEURISTIC_WARNING_RAW_BYTES
        and estimated_samples < DIGITAL_CAPTURE_HEURISTIC_WARNING_SAMPLES
    ):
        return

    print(
        "Warning: heuristic digital overflow risk: "
        f"requested={duration_s:.3f}s sample_rate={format_sample_rate(sample_rate_hz)} "
        f"estimated_samples~={estimated_samples:,} "
        f"estimated_raw~={format_byte_count(estimated_raw_bytes)} "
        "(heuristic only; actual coverage depends on device buffering and transport)",
        file=sys.stderr,
    )


def allowed_digital_pin_mask(mode: int) -> int:
    """Return the valid digital pin mask for the selected mode."""
    return HAT_DIGITAL_PIN_MASK if mode == MODE_HAT else OSC_DIGITAL_PIN_MASK


def parse_pin_selection(
    pins_spec: str | None,
    pin_mask_text: str | None,
    allowed_mask: int,
) -> int | None:
    """Parse either a comma-separated GPIO list or a raw bitmask."""
    if pins_spec and pin_mask_text:
        raise ValueError("use either --pins or --pin-mask, not both")

    if pin_mask_text:
        try:
            pin_mask = int(pin_mask_text, 0)
        except ValueError as exc:
            raise ValueError(f"invalid --pin-mask value: {pin_mask_text}") from exc
    elif pins_spec:
        pin_mask = 0
        for token in pins_spec.split(","):
            token = token.strip()
            if not token:
                continue

            if "-" in token:
                start_text, end_text = token.split("-", 1)
                try:
                    start_pin = int(start_text)
                    end_pin = int(end_text)
                except ValueError as exc:
                    raise ValueError(f"invalid GPIO range: {token}") from exc
                if end_pin < start_pin:
                    raise ValueError(f"invalid GPIO range: {token}")
                for pin in range(start_pin, end_pin + 1):
                    if pin < 0 or pin >= HAT_PIN_COUNT:
                        raise ValueError(f"GPIO pin out of range: {pin}")
                    pin_mask |= 1 << pin
            else:
                try:
                    pin = int(token)
                except ValueError as exc:
                    raise ValueError(f"invalid GPIO pin: {token}") from exc
                if pin < 0 or pin >= HAT_PIN_COUNT:
                    raise ValueError(f"GPIO pin out of range: {pin}")
                pin_mask |= 1 << pin
    else:
        return None

    if pin_mask == 0:
        raise ValueError("digital pin selection must not be empty")
    if pin_mask & ~allowed_mask:
        raise ValueError(
            f"digital pin selection 0x{pin_mask:08X} is outside the mode's valid GPIO set"
        )
    return pin_mask


def configure_runtime_digital_pin_mask(reader: SerialReader, mode: int, pin_mask: int) -> bool:
    """Send the mode-specific digital pin mask to the device."""
    if mode == MODE_HAT:
        return reader.configure_hat_pin_mask(pin_mask)
    return reader.configure_osc_digital_pin_mask(pin_mask)


def configure_runtime_digital_stream_mode(
    reader: SerialReader,
    mode: int,
    stream_mode: int,
) -> bool:
    """Send the mode-specific digital stream mode to the device."""
    if mode == MODE_HAT:
        return reader.configure_hat_stream_mode(stream_mode)
    return reader.configure_osc_digital_stream_mode(stream_mode)


def configure_runtime_digital_rate(reader: SerialReader, mode: int, sample_rate_hz: int) -> bool:
    """Send the mode-specific digital sample rate to the device."""
    if mode == MODE_HAT:
        return reader.configure_hat_rate(sample_rate_hz)
    return reader.configure_osc_digital_rate(sample_rate_hz)


def hat_trigger_args_used(args) -> bool:
    """Return True when any hat-trigger CLI option was provided."""
    return any(
        getattr(args, name, None) is not None
        for name in (
            "hat_trigger_pin",
            "hat_trigger_edge",
            "hat_pre_trigger_us",
            "hat_post_trigger_us",
            "hat_trigger_timeout_ms",
        )
    )


def hat_trigger_effective_pin_divider(pin_divider: float | None) -> float:
    """Return the effective divider after applying the device's minimum clamp."""
    if pin_divider is None:
        return 1.0
    return max(pin_divider, 1.0)


def hat_trigger_effective_sample_rate_hz(args, default_sample_rate_hz: int | None = None) -> float:
    """Return the host-side estimate of the hat trigger sample rate."""
    pin_rate = getattr(args, "pin_rate", None)
    if pin_rate is not None:
        return float(pin_rate)
    if getattr(args, "pin_divider", None) is None and default_sample_rate_hz is not None:
        return float(default_sample_rate_hz)
    return HAT_TRIGGER_BASE_SAMPLE_RATE_HZ / hat_trigger_effective_pin_divider(
        getattr(args, "pin_divider", None)
    )


def hat_trigger_duration_us_to_samples(
    duration_us: int,
    args,
    default_sample_rate_hz: int | None = None,
) -> int:
    """Convert a trigger window duration to the device-side sample count."""
    if duration_us <= 0:
        return 0

    sample_rate_hz = hat_trigger_effective_sample_rate_hz(args, default_sample_rate_hz)
    return int(math.ceil((duration_us / 1_000_000.0) * sample_rate_hz))


def parse_hat_digital_trigger_args(
    args,
    mode: int,
    selected_pin_mask: int | None = None,
    default_sample_rate_hz: int | None = None,
) -> tuple[int, int, int, int, int] | None:
    """Validate hat digital trigger CLI options and return the firmware payload fields."""
    trigger_requested = hat_trigger_args_used(args)
    trigger_pin = getattr(args, "hat_trigger_pin", None)
    if trigger_pin is None:
        if trigger_requested:
            raise ValueError("hat digital trigger options require --hat-trigger-pin")
        return None

    if mode != MODE_HAT:
        raise ValueError("hat digital trigger requires --mode hat")
    if trigger_pin < 0 or trigger_pin >= HAT_PIN_COUNT:
        raise ValueError(f"hat trigger GPIO pin out of range: {trigger_pin}")
    if (1 << trigger_pin) & ~HAT_DIGITAL_PIN_MASK:
        raise ValueError(f"hat trigger GPIO pin is unavailable in hat mode: {trigger_pin}")
    if selected_pin_mask is not None and (selected_pin_mask & (1 << trigger_pin)) == 0:
        raise ValueError("hat trigger GPIO pin must be included in the selected digital pins")

    edge_name = getattr(args, "hat_trigger_edge", None) or DEFAULT_HAT_TRIGGER_EDGE
    pre_trigger_us = getattr(args, "hat_pre_trigger_us", None)
    post_trigger_us = getattr(args, "hat_post_trigger_us", None)
    timeout_ms = getattr(args, "hat_trigger_timeout_ms", None)

    if pre_trigger_us is None:
        pre_trigger_us = DEFAULT_HAT_PRE_TRIGGER_US
    if post_trigger_us is None:
        post_trigger_us = DEFAULT_HAT_POST_TRIGGER_US
    if timeout_ms is None:
        timeout_ms = DEFAULT_HAT_TRIGGER_TIMEOUT_MS

    if pre_trigger_us < 0:
        raise ValueError("--hat-pre-trigger-us must be zero or greater")
    if post_trigger_us <= 0:
        raise ValueError("--hat-post-trigger-us must be greater than zero")
    if timeout_ms <= 0:
        raise ValueError("--hat-trigger-timeout-ms must be greater than zero")

    effective_sample_rate_hz = hat_trigger_effective_sample_rate_hz(args, default_sample_rate_hz)
    pre_samples = hat_trigger_duration_us_to_samples(pre_trigger_us, args, default_sample_rate_hz)
    post_samples = hat_trigger_duration_us_to_samples(post_trigger_us, args, default_sample_rate_hz)

    if pre_samples > HAT_TRIGGER_MAX_PRE_SAMPLES:
        raise ValueError(
            f"--hat-pre-trigger-us={pre_trigger_us} exceeds the device pre-trigger buffer at "
            f"sample_rate={format_sample_rate(int(effective_sample_rate_hz))} "
            f"(requires {pre_samples} samples, "
            f"max {HAT_TRIGGER_MAX_PRE_SAMPLES})"
        )
    if post_samples > HAT_TRIGGER_MAX_POST_SAMPLES:
        raise ValueError(
            f"--hat-post-trigger-us={post_trigger_us} exceeds the device post-trigger buffer at "
            f"sample_rate={format_sample_rate(int(effective_sample_rate_hz))} "
            f"(requires {post_samples} samples, "
            f"max {HAT_TRIGGER_MAX_POST_SAMPLES})"
        )

    return (
        trigger_pin,
        DIGITAL_TRIGGER_EDGE_CHOICES[edge_name],
        pre_trigger_us,
        post_trigger_us,
        timeout_ms,
    )


def parse_osc_trigger_args(args, mode: int | None) -> tuple[int, int, int] | None:
    """Validate oscilloscope trigger options and return firmware payload fields."""
    trigger_name = getattr(args, "trigger", None)
    if not trigger_name or trigger_name == "none":
        return None

    if mode is not None and mode != MODE_OSCILLOSCOPE:
        raise ValueError("oscilloscope trigger requires --mode oscilloscope")

    channel = int(getattr(args, "channel", 0))
    level = int(getattr(args, "level", ADC_MAX_VALUE // 2))

    if channel < 0 or channel >= ADC_CHANNELS:
        raise ValueError(
            f"oscilloscope trigger channel must be between 0 and {ADC_CHANNELS - 1}"
        )
    if level < 0 or level > ADC_MAX_VALUE:
        raise ValueError(f"oscilloscope trigger level must be between 0 and {ADC_MAX_VALUE}")

    return channel, OSC_TRIGGER_MODE_CHOICES[trigger_name], level


def consume_capture_frame(
    msg_type: int,
    payload: bytes,
    pin_data: list[dict],
    adc_data: list[dict],
    counters: dict[str, int],
    pin_stats: dict,
    adc_stats: dict,
    legacy_timestamp_ps: int | None = None,
) -> bool:
    """Decode one capture frame into the in-memory pin and ADC entry lists."""
    if msg_type == MSG_PIN_DATA:
        snapshots = SerialReader.decode_pin_data(payload)
        timestamp_ps = legacy_timestamp_ps or 0
        for snap in snapshots:
            pin_data.append({
                "index": counters["sample_index"],
                "raw_sample_index": counters["pin_raw_sample_index"],
                "timestamp": picoseconds_to_seconds(timestamp_ps),
                "timestamp_ps": timestamp_ps,
                "gpio_raw": snap,
            })
            counters["sample_index"] += 1
            counters["pin_raw_sample_index"] += 1
        return True

    if msg_type == MSG_PIN_BATCH:
        batch = SerialReader.decode_pin_batch(payload)
        if batch is None:
            return True

        track_batch_gap(pin_stats, batch.start_time_ps, batch.sample_interval_ps, batch.sample_count)

        for offset, snap in enumerate(batch.snapshots):
            entry_timestamp_ps = batch.start_time_ps + offset * batch.sample_interval_ps
            pin_data.append({
                "index": counters["sample_index"],
                "raw_sample_index": counters["pin_raw_sample_index"] + offset,
                "timestamp": picoseconds_to_seconds(entry_timestamp_ps),
                "timestamp_ps": entry_timestamp_ps,
                "gpio_raw": snap,
            })
            counters["sample_index"] += 1

        counters["pin_raw_sample_index"] += batch.sample_count
        return True

    if msg_type == MSG_PIN_PACKED_BATCH:
        batch = SerialReader.decode_pin_packed_batch(payload)
        if batch is None:
            return True

        track_batch_gap(pin_stats, batch.start_time_ps, batch.sample_interval_ps, batch.sample_count)

        for offset, snap in enumerate(batch.snapshots):
            entry_timestamp_ps = batch.start_time_ps + offset * batch.sample_interval_ps
            pin_data.append({
                "index": counters["sample_index"],
                "raw_sample_index": counters["pin_raw_sample_index"] + offset,
                "timestamp": picoseconds_to_seconds(entry_timestamp_ps),
                "timestamp_ps": entry_timestamp_ps,
                "gpio_raw": snap,
            })
            counters["sample_index"] += 1

        counters["pin_raw_sample_index"] += batch.sample_count
        return True

    if msg_type == MSG_PIN_EDGE_BATCH:
        batch = SerialReader.decode_pin_edge_batch(payload)
        if batch is None:
            return True

        track_batch_gap(pin_stats, batch.start_time_ps, batch.sample_interval_ps, batch.raw_sample_count)

        for sample_offset, snap in zip(batch.sample_offsets, batch.snapshots):
            entry_timestamp_ps = batch.start_time_ps + sample_offset * batch.sample_interval_ps
            pin_data.append({
                "index": counters["sample_index"],
                "raw_sample_index": counters["pin_raw_sample_index"] + sample_offset,
                "timestamp": picoseconds_to_seconds(entry_timestamp_ps),
                "timestamp_ps": entry_timestamp_ps,
                "gpio_raw": snap,
            })
            counters["sample_index"] += 1

        counters["pin_raw_sample_index"] += batch.raw_sample_count
        return True

    if msg_type == MSG_ADC_DATA:
        samples = SerialReader.decode_adc_data(payload)
        timestamp_ps = legacy_timestamp_ps or 0
        for index, value in enumerate(samples):
            channel = index % ADC_CHANNELS
            adc_data.append({
                "index": counters["sample_index"],
                "timestamp": picoseconds_to_seconds(timestamp_ps),
                "timestamp_ps": timestamp_ps,
                "channel": channel,
                "raw": value,
                "voltage": SerialReader.adc_to_voltage(value),
            })
            counters["sample_index"] += 1
        return True

    if msg_type == MSG_ADC_BATCH:
        batch = SerialReader.decode_adc_batch(payload)
        if batch is None:
            return True

        track_batch_gap(adc_stats, batch.start_time_ps, batch.sample_interval_ps, batch.sample_count)

        for index, value in enumerate(batch.samples):
            channel = index % max(batch.channel_count, 1)
            entry_timestamp_ps = batch.start_time_ps + index * batch.sample_interval_ps
            adc_data.append({
                "index": counters["sample_index"],
                "timestamp": picoseconds_to_seconds(entry_timestamp_ps),
                "timestamp_ps": entry_timestamp_ps,
                "channel": channel,
                "raw": value,
                "voltage": SerialReader.adc_to_voltage(value),
            })
            counters["sample_index"] += 1
        return True

    return False


def drain_capture_frames_after_stop(
    reader: SerialReader,
    pin_data: list[dict],
    adc_data: list[dict],
    counters: dict[str, int],
    pin_stats: dict,
    adc_stats: dict,
    device_messages: set[str],
    device_state: dict,
    capture_start_time: float,
    drain_timeout: float = 0.25,
) -> None:
    """Consume any queued or late stop-time frames after CMD_STOP returns."""
    deadline = time.monotonic() + drain_timeout

    while time.monotonic() < deadline:
        result = reader.receive_frame(timeout=min(0.05, max(deadline - time.monotonic(), 0.01)))
        if result is None:
            continue

        msg_type, payload = result
        if handle_device_message(msg_type, payload, device_messages, device_state):
            continue

        consume_capture_frame(
            msg_type,
            payload,
            pin_data,
            adc_data,
            counters,
            pin_stats,
            adc_stats,
            legacy_timestamp_ps=seconds_to_picoseconds(time.time() - capture_start_time),
        )


def new_batch_stream_stats(name: str) -> dict:
    """Create overflow and batch-gap tracking state for one stream."""
    return {
        "name": name,
        "batch_count": 0,
        "previous_batch_end_ps": None,
        "previous_interval_ps": None,
        "previous_batch_size": None,
        "estimated_missing_samples": 0,
        "estimated_missing_batches": 0.0,
        "first_batch_start_ps": None,
        "last_batch_end_ps": None,
    }


def track_batch_gap(stats: dict, start_ps: int, interval_ps: int, sample_count: int) -> None:
    """Estimate missing samples between two received batches using timestamps."""
    stats["batch_count"] += 1

    batch_end_ps = start_ps + max(sample_count, 0) * max(interval_ps, 0)
    previous_batch_end_ps = stats["previous_batch_end_ps"]
    previous_interval_ps = stats["previous_interval_ps"]
    previous_batch_size = stats["previous_batch_size"]

    if stats["first_batch_start_ps"] is None:
        stats["first_batch_start_ps"] = start_ps

    if previous_batch_end_ps is not None:
        gap_ps = start_ps - previous_batch_end_ps
        reference_interval_ps = previous_interval_ps or interval_ps
        if reference_interval_ps and gap_ps > max(reference_interval_ps // 2, 1):
            missing_samples = int(round(gap_ps / reference_interval_ps))
            if missing_samples > 0:
                stats["estimated_missing_samples"] += missing_samples

                reference_batch_size = previous_batch_size or sample_count
                if reference_batch_size:
                    stats["estimated_missing_batches"] += missing_samples / reference_batch_size

    stats["previous_batch_end_ps"] = batch_end_ps
    stats["previous_interval_ps"] = interval_ps if interval_ps > 0 else previous_interval_ps
    stats["previous_batch_size"] = sample_count if sample_count > 0 else previous_batch_size
    stats["last_batch_end_ps"] = batch_end_ps


def empty_overflow_detail() -> dict:
    """Create an accumulator for firmware-reported overflow details."""
    return {
        "messages": 0,
        "dropped_batches": 0,
        "lost_samples": 0,
    }


def overflow_stream_name(message: str) -> str | None:
    """Map an overflow message to the host stream name."""
    lowered = message.lower()
    if "pin" in lowered:
        return "digital"
    if "adc" in lowered:
        return "analog"
    return None


def parse_overflow_details(message: str) -> dict[str, int]:
    """Extract structured key=value counts from a firmware overflow message."""
    details: dict[str, int] = {}
    for key, value in re.findall(r"([a-z_]+)=(\d+)", message.lower()):
        details[key] = int(value)
    return details


def print_capture_summary(
    mode: int,
    duration_s: float,
    output: str | None,
    digital_requested: bool,
    pin_data: list[dict],
    adc_data: list[dict],
    pin_stats: dict,
    adc_stats: dict,
    overflow_details: dict[str, dict],
    warn_on_short_digital_span: bool = True,
) -> None:
    """Print measured capture span and overflow estimates to stderr."""
    requested_duration_ps = seconds_to_picoseconds(duration_s)
    destination = output or "stdout"
    if digital_requested and pin_stats["first_batch_start_ps"] is not None:
        digital_span_ps = max(0, pin_stats["last_batch_end_ps"] - pin_stats["first_batch_start_ps"])
    else:
        digital_span_ps = capture_entries_span_ps(pin_data) if digital_requested else 0
    print(
        f"Capture complete: requested={format_duration_ps(requested_duration_ps)} output={destination}",
        file=sys.stderr,
    )

    if mode == MODE_HAT:
        print(
            f"Digital stream: samples={len(pin_data)} span={format_duration_ps(digital_span_ps)} "
            f"batches={pin_stats['batch_count']}",
            file=sys.stderr,
        )
    else:
        print(
            f"Analog stream: samples={len(adc_data)} span={format_duration_ps(capture_entries_span_ps(adc_data))} "
            f"batches={adc_stats['batch_count']}",
            file=sys.stderr,
        )
        if digital_requested:
            print(
                f"Digital stream: samples={len(pin_data)} span={format_duration_ps(digital_span_ps)} "
                f"batches={pin_stats['batch_count']}",
                file=sys.stderr,
            )

    if warn_on_short_digital_span and digital_requested and requested_duration_ps > 0:
        shortfall_ps = max(0, requested_duration_ps - digital_span_ps)
        if (
            shortfall_ps >= DIGITAL_CAPTURE_SHORT_SPAN_WARNING_MIN_PS
            and digital_span_ps < int(requested_duration_ps * DIGITAL_CAPTURE_SHORT_SPAN_WARNING_RATIO)
        ):
            print(
                "Warning: realized digital coverage was much shorter than requested: "
                f"requested={format_duration_ps(requested_duration_ps)} "
                f"span={format_duration_ps(digital_span_ps)} "
                f"shortfall={format_duration_ps(shortfall_ps)}",
                file=sys.stderr,
            )

    for stats in (pin_stats, adc_stats):
        sample_count = len(pin_data) if stats["name"] == "digital" else len(adc_data)
        actual_details = overflow_details.get(stats["name"], empty_overflow_detail())
        actual_messages = actual_details.get("messages", 0)
        actual_dropped_batches = actual_details.get("dropped_batches", 0)
        actual_lost_samples = actual_details.get("lost_samples", 0)
        estimated_missing_samples = stats["estimated_missing_samples"]
        estimated_missing_batches = stats["estimated_missing_batches"]
        if actual_messages or actual_lost_samples:
            total_samples = sample_count + actual_lost_samples
            coverage_loss = (actual_lost_samples / total_samples) if total_samples > 0 else 0.0
            details = [
                f"Overflow summary ({stats['name']}): messages={actual_messages}",
                f"dropped_batches={actual_dropped_batches}",
                f"lost_samples={actual_lost_samples}",
            ]
            if total_samples > 0:
                details.append(f"coverage_loss~={coverage_loss * 100:.2f}%")
            print(", ".join(details), file=sys.stderr)
            continue

        total_samples = sample_count + estimated_missing_samples
        coverage_loss = (estimated_missing_samples / total_samples) if total_samples > 0 else 0.0
        if estimated_missing_samples:
            details = [
                f"Overflow summary ({stats['name']}): estimated_missing_samples={estimated_missing_samples}",
            ]
            if estimated_missing_batches:
                details.append(f"estimated_dropped_batches~={estimated_missing_batches:.2f}")
            if total_samples > 0:
                details.append(f"estimated_coverage_loss~={coverage_loss * 100:.2f}%")
            print(", ".join(details), file=sys.stderr)


def handle_device_message(
    msg_type: int,
    payload: bytes,
    seen_messages: set[str],
    device_state: dict | None = None,
) -> bool:
    """Print device warnings and errors to stderr.

    Returns:
        True if the frame was consumed as a status or error message.
    """
    if msg_type == MSG_STATUS and payload and payload[0] == STATUS_OVERFLOW:
        key = "status:overflow"
        if device_state is not None:
            overflow_messages = device_state.setdefault("overflow_messages", [])
            overflow_messages.append("Capture overflow")
        if key not in seen_messages:
            print("Warning: device reported capture overflow", file=sys.stderr)
            seen_messages.add(key)
        return True

    if msg_type == MSG_ERROR:
        error_code = payload[0] if payload else 0
        message = payload[1:].decode("utf-8", errors="replace") if len(payload) > 1 else ""

        if error_code == STATUS_OVERFLOW:
            overflow_message = message or "Capture overflow"
            if device_state is not None:
                overflow_messages = device_state.setdefault("overflow_messages", [])
                overflow_messages.append(overflow_message)
                overflow_details = device_state.setdefault(
                    "overflow_details",
                    {
                        "digital": empty_overflow_detail(),
                        "analog": empty_overflow_detail(),
                    },
                )
                stream_name = overflow_stream_name(overflow_message)
                if stream_name is not None:
                    stream_details = overflow_details.setdefault(stream_name, empty_overflow_detail())
                    stream_details["messages"] += 1
                    parsed_details = parse_overflow_details(overflow_message)
                    stream_details["dropped_batches"] += parsed_details.get("dropped_batches", 0)
                    stream_details["lost_samples"] += parsed_details.get("lost_samples", 0)

            key = f"overflow:{overflow_message}"
            if key not in seen_messages:
                print(f"Warning: device reported capture overflow: {overflow_message}", file=sys.stderr)
                seen_messages.add(key)
            return True

        key = f"error:{error_code}:{message}"
        if key not in seen_messages:
            if message:
                print(f"Warning: device error {error_code}: {message}", file=sys.stderr)
            else:
                print(f"Warning: device error {error_code}", file=sys.stderr)
            seen_messages.add(key)
        return True

    return False


def format_protocol_event(event) -> str:
    """Format a decoded protocol event for text output."""
    timestamp_s = picoseconds_to_seconds(event.timestamp_ps)
    return f"{timestamp_s:.12f}s {event.summary}"


def require_port(args) -> str:
    """Return the configured serial port or exit with a usage error."""
    if args.port:
        return args.port

    print("Error: --port is required for this command", file=sys.stderr)
    sys.exit(2)


def format_pin_state(snapshot: int, pin_count: int = HAT_PIN_COUNT) -> str:
    """Format a GPIO snapshot as a binary string."""
    return "".join(
        str((snapshot >> i) & 1) for i in range(pin_count - 1, -1, -1)
    )


def pin_snapshot_to_dict(snapshot: int) -> dict:
    """Convert GPIO snapshot to dict of pin: state."""
    result = {}
    for i in range(HAT_PIN_COUNT):
        result[f"GPIO{i}"] = (snapshot >> i) & 1
    return result


def cmd_status(args):
    """Print device status as JSON."""
    port = require_port(args)
    reader = SerialReader(port)
    if not reader.connect():
        print(json.dumps({"status": "error", "message": "Connection failed"}))
        sys.exit(1)

    info = {
        "status": "connected",
        "port": port,
        "timestamp": datetime.now().isoformat(),
    }
    print(json.dumps(info))
    reader.disconnect()


def cmd_capture(args):
    """Capture data for a specified duration and save to CSV."""
    mode = MODE_HAT if args.mode == "hat" else MODE_OSCILLOSCOPE
    duration = args.duration
    output = args.output
    port = require_port(args)
    digital_requested = mode == MODE_HAT or (mode == MODE_OSCILLOSCOPE and args.digital == "on")

    try:
        ensure_rate_options_compatible(args)
        selected_pin_mask = parse_pin_selection(
            args.pins,
            args.pin_mask,
            allowed_digital_pin_mask(mode),
        )
        active_pin_mask = selected_pin_mask or allowed_digital_pin_mask(mode)
        capture_stream_mode = resolve_capture_digital_stream_mode(args)
        adc_sample_rate_hz = default_osc_adc_sample_rate(args) if mode == MODE_OSCILLOSCOPE else None
        default_digital_sample_rate_hz = None
        if digital_requested and args.pin_rate is None and args.pin_divider is None:
            if mode == MODE_OSCILLOSCOPE and adc_sample_rate_hz is not None:
                default_digital_sample_rate_hz = auto_osc_digital_sample_rate(
                    capture_stream_mode,
                    active_pin_mask,
                    adc_sample_rate_hz,
                )
            else:
                default_digital_sample_rate_hz = auto_digital_sample_rate(
                    capture_stream_mode,
                    active_pin_mask,
                )
        hat_digital_trigger = parse_hat_digital_trigger_args(
            args,
            mode,
            selected_pin_mask,
            default_digital_sample_rate_hz,
        )
        osc_trigger = parse_osc_trigger_args(args, mode)
    except ValueError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(2)

    hat_digital_trigger_enabled = hat_digital_trigger is not None
    digital_sample_rate_hz = None
    if digital_requested:
        if args.pin_rate is not None:
            digital_sample_rate_hz = args.pin_rate
        elif args.pin_divider is None:
            digital_sample_rate_hz = default_digital_sample_rate_hz

    if not digital_requested and selected_pin_mask is not None:
        print("Error: digital pin selection requires digital capture to be enabled", file=sys.stderr)
        sys.exit(2)
    if mode != MODE_OSCILLOSCOPE and args.adc_rate is not None:
        print("Error: --adc-rate requires --mode oscilloscope", file=sys.stderr)
        sys.exit(2)
    if (
        not digital_requested
        and (getattr(args, "digital_stream", None) is not None or args.digital_export != DIGITAL_EXPORT_FULL)
    ):
        print("Error: digital stream options require digital capture to be enabled", file=sys.stderr)
        sys.exit(2)

    reader = SerialReader(port)
    if not reader.connect():
        print("Error: Connection failed", file=sys.stderr)
        sys.exit(1)

    # Set mode
    if not reader.set_mode(mode):
        print("Error: Failed to set mode", file=sys.stderr)
        reader.disconnect()
        sys.exit(1)

    # Configure trigger if in oscilloscope mode
    if osc_trigger is not None:
        trigger_channel, trigger_mode, trigger_level = osc_trigger
        if not reader.configure_trigger(trigger_channel, trigger_mode, trigger_level):
            print("Error: Failed to configure oscilloscope trigger", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if mode == MODE_OSCILLOSCOPE:
        reader.configure_digital_enabled(args.digital == "on")
        if adc_sample_rate_hz is not None and not reader.configure_adc_rate(adc_sample_rate_hz):
            print("Error: Failed to configure ADC sample rate", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if digital_requested and selected_pin_mask is not None:
        if not configure_runtime_digital_pin_mask(reader, mode, selected_pin_mask):
            print("Error: Failed to configure digital pin mask", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if digital_requested:
        if not configure_runtime_digital_stream_mode(reader, mode, capture_stream_mode):
            print("Error: Failed to configure digital stream mode", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if digital_requested and digital_sample_rate_hz is not None:
        if not configure_runtime_digital_rate(reader, mode, digital_sample_rate_hz):
            print("Error: Failed to configure digital sample rate", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)
    elif digital_requested and args.pin_divider is not None:
        if mode == MODE_HAT:
            if not reader.configure_hat_divider(args.pin_divider):
                print("Error: Failed to configure hat-mode digital divider", file=sys.stderr)
                reader.disconnect()
                sys.exit(1)
        elif not reader.configure_osc_digital_divider(args.pin_divider):
            print("Error: Failed to configure oscilloscope digital divider", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if mode == MODE_HAT:
        if hat_digital_trigger_enabled:
            (
                trigger_pin,
                trigger_edge,
                pre_trigger_us,
                post_trigger_us,
                timeout_ms,
            ) = hat_digital_trigger
            if not reader.configure_hat_digital_trigger(
                True,
                trigger_pin,
                trigger_edge,
                pre_trigger_us,
                post_trigger_us,
                timeout_ms,
            ):
                print("Error: Failed to configure hat-mode digital trigger", file=sys.stderr)
                reader.disconnect()
                sys.exit(1)
        elif not reader.configure_hat_digital_trigger(False, 0, TRIGGER_NONE, 0, 1, 1):
            print("Error: Failed to disable hat-mode digital trigger", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if digital_requested:
        estimated_rate_hz = digital_sample_rate_hz
        if estimated_rate_hz is None and args.pin_divider is not None:
            estimated_rate_hz = int(HAT_TRIGGER_BASE_SAMPLE_RATE_HZ / max(args.pin_divider, 1.0))
        if estimated_rate_hz is not None:
            maybe_warn_pre_capture_digital_overflow(
                duration,
                estimated_rate_hz,
                digital_bytes_per_sample(capture_stream_mode, active_pin_mask),
            )

    if mode == MODE_OSCILLOSCOPE:
        maybe_warn_stream_transport_budget(
            adc_sample_rate_hz,
            digital_sample_rate_hz if digital_requested else None,
            capture_stream_mode,
            active_pin_mask,
        )

    # Start sampling
    if not reader.start_sampling():
        print("Error: Failed to start sampling", file=sys.stderr)
        reader.disconnect()
        sys.exit(1)

    # Collect data
    pin_data = []
    adc_data = []
    start_time = time.time()
    counters = {
        "sample_index": 0,
        "pin_raw_sample_index": 0,
    }
    device_messages: set[str] = set()
    device_state: dict = {
        "overflow_messages": [],
        "overflow_details": {
            "digital": empty_overflow_detail(),
            "analog": empty_overflow_detail(),
        },
    }
    pin_stats = new_batch_stream_stats("digital")
    adc_stats = new_batch_stream_stats("analog")
    device_completed_capture = False

    while running:
        remaining_duration = duration - (time.time() - start_time)
        if remaining_duration <= 0:
            break

        result = reader.receive_frame(timeout=min(0.05, max(remaining_duration, 0.001)))
        if result is None:
            continue

        msg_type, payload = result
        if (
            hat_digital_trigger_enabled
            and msg_type == MSG_STATUS
            and payload
            and payload[0] == STATUS_OK
        ):
            device_completed_capture = True
            break
        if (
            hat_digital_trigger_enabled
            and msg_type == MSG_ERROR
            and payload
            and payload[0] != STATUS_OVERFLOW
        ):
            handle_device_message(msg_type, payload, device_messages, device_state)
            device_completed_capture = True
            break
        if handle_device_message(msg_type, payload, device_messages, device_state):
            continue

        consume_capture_frame(
            msg_type,
            payload,
            pin_data,
            adc_data,
            counters,
            pin_stats,
            adc_stats,
            legacy_timestamp_ps=seconds_to_picoseconds(time.time() - start_time),
        )

    # Stop
    if not device_completed_capture and not reader.stop_sampling():
        print("Warning: failed to confirm stop command", file=sys.stderr)
    drain_capture_frames_after_stop(
        reader,
        pin_data,
        adc_data,
        counters,
        pin_stats,
        adc_stats,
        device_messages,
        device_state,
        start_time,
    )
    reader.disconnect()

    # Write CSV
    if output:
        digital_output = _write_capture_csv(
            output,
            mode,
            pin_data,
            adc_data,
            args.digital_export,
            write_osc_digital=digital_requested,
        )
        if digital_output:
            print(
                f"Captured {len(adc_data)} analog samples to {output}; "
                f"{len(pin_data)} digital samples to {digital_output}"
            )
        else:
            print(f"Captured {counters['sample_index']} samples to {output}")
    else:
        # Write to stdout
        _write_capture_stdout(
            mode,
            pin_data,
            adc_data,
            args.digital_export,
            include_osc_digital=digital_requested,
        )

    if digital_requested:
        emit_active_pin_summary(build_digital_capture_from_entries(pin_data))

    print_capture_summary(
        mode,
        duration_s=duration,
        output=output,
        digital_requested=digital_requested,
        pin_data=pin_data,
        adc_data=adc_data,
        pin_stats=pin_stats,
        adc_stats=adc_stats,
        overflow_details=device_state.get("overflow_details", {}),
        warn_on_short_digital_span=not hat_digital_trigger_enabled,
    )


def osc_digital_output_path(path: str) -> str:
    """Return the sibling CSV path for oscilloscope digital samples."""
    output_path = Path(path)
    suffix = output_path.suffix or ".csv"
    return str(output_path.with_name(f"{output_path.stem}.digital{suffix}"))


def _digital_capture_entries(pin_data: list, digital_export: str) -> list:
    """Return the digital entries to export for the selected digital style."""
    if digital_export == DIGITAL_EXPORT_EDGE:
        return compress_pin_data(pin_data)
    return pin_data


def _digital_capture_header(digital_export: str, include_gpio_columns: bool) -> list[str]:
    """Return the digital capture CSV header."""
    if digital_export == DIGITAL_EXPORT_EDGE:
        header = [
            "index",
            "raw_sample_index",
            "delta_samples",
            "timestamp",
            "timestamp_ps",
            "delta_time_ps",
            "gpio_raw",
            "changed_mask",
        ]
    else:
        header = ["index", "raw_sample_index", "timestamp", "timestamp_ps", "gpio_raw"]

    if include_gpio_columns:
        header.extend(f"GPIO{i}" for i in range(HAT_PIN_COUNT))
    return header


def _digital_capture_row(
    entry: dict,
    digital_export: str,
    include_gpio_columns: bool,
) -> list:
    """Return one digital capture CSV row."""
    timestamp_ps = entry_timestamp_ps(entry)
    timestamp_s = picoseconds_to_seconds(timestamp_ps)
    snapshot = entry["gpio_raw"]

    if digital_export == DIGITAL_EXPORT_EDGE:
        row = [
            entry["index"],
            pin_entry_raw_sample_index(entry),
            entry["delta_samples"],
            f"{timestamp_s:.12f}",
            timestamp_ps,
            entry["delta_time_ps"],
            f"0x{snapshot:08X}",
            f"0x{entry['changed_mask']:08X}",
        ]
    else:
        row = [
            entry["index"],
            pin_entry_raw_sample_index(entry),
            f"{timestamp_s:.12f}",
            timestamp_ps,
            f"0x{snapshot:08X}",
        ]

    if include_gpio_columns:
        row.extend((snapshot >> pin) & 1 for pin in range(HAT_PIN_COUNT))
    return row


def _write_digital_capture_rows(
    writer: csv.writer,
    pin_data: list,
    digital_export: str,
    include_gpio_columns: bool,
) -> None:
    """Write digital capture rows to an open CSV writer."""
    writer.writerow(_digital_capture_header(digital_export, include_gpio_columns))
    for entry in _digital_capture_entries(pin_data, digital_export):
        writer.writerow(_digital_capture_row(entry, digital_export, include_gpio_columns))


def _write_digital_capture_csv(path: str, pin_data: list, digital_export: str) -> None:
    """Write digital capture samples to a CSV file."""
    with open(path, "w", newline="") as output_file:
        writer = csv.writer(output_file)
        _write_digital_capture_rows(writer, pin_data, digital_export, include_gpio_columns=True)


def _write_analog_capture_rows(writer: csv.writer, adc_data: list) -> None:
    """Write oscilloscope analog samples using the stable analog CSV schema."""
    writer.writerow(["index", "timestamp", "timestamp_ps", "channel", "raw", "voltage"])
    for entry in adc_data:
        timestamp_ps = entry_timestamp_ps(entry)
        timestamp_s = picoseconds_to_seconds(timestamp_ps)
        writer.writerow([
            entry["index"],
            f"{timestamp_s:.12f}",
            timestamp_ps,
            entry["channel"],
            entry["raw"],
            f"{entry['voltage']:.4f}",
        ])


def _write_capture_csv(
    path: str,
    mode: int,
    pin_data: list,
    adc_data: list,
    digital_export: str = DIGITAL_EXPORT_FULL,
    write_osc_digital: bool = False,
) -> str | None:
    """Write captured data to CSV and return any sibling digital CSV path."""
    with open(path, "w", newline="") as output_file:
        writer = csv.writer(output_file)
        if mode == MODE_HAT:
            _write_digital_capture_rows(writer, pin_data, digital_export, include_gpio_columns=True)
            return None

        _write_analog_capture_rows(writer, adc_data)

    if mode == MODE_OSCILLOSCOPE and write_osc_digital:
        digital_path = osc_digital_output_path(path)
        _write_digital_capture_csv(digital_path, pin_data, digital_export)
        return digital_path

    return None


def _write_osc_mixed_stdout(
    writer: csv.writer,
    pin_data: list,
    adc_data: list,
    digital_export: str,
) -> None:
    """Write analog and digital oscilloscope capture rows to one parseable CSV stream."""
    header = [
        "stream",
        "index",
        "raw_sample_index",
        "timestamp",
        "timestamp_ps",
        "channel",
        "raw",
        "voltage",
        "gpio_raw",
        "changed_mask",
        "delta_samples",
        "delta_time_ps",
    ]
    header.extend(f"GPIO{i}" for i in range(HAT_PIN_COUNT))
    writer.writerow(header)

    combined_rows = []
    for entry in adc_data:
        combined_rows.append((entry_timestamp_ps(entry), 0, entry["index"], "analog", entry))
    for entry in _digital_capture_entries(pin_data, digital_export):
        combined_rows.append((entry_timestamp_ps(entry), 1, entry["index"], "digital", entry))

    for _, _, _, stream_name, entry in sorted(combined_rows):
        timestamp_ps = entry_timestamp_ps(entry)
        timestamp_s = picoseconds_to_seconds(timestamp_ps)

        if stream_name == "analog":
            row = [
                "analog",
                entry["index"],
                "",
                f"{timestamp_s:.12f}",
                timestamp_ps,
                entry["channel"],
                entry["raw"],
                f"{entry['voltage']:.4f}",
                "",
                "",
                "",
                "",
            ]
            row.extend("" for _ in range(HAT_PIN_COUNT))
            writer.writerow(row)
            continue

        snapshot = entry["gpio_raw"]
        row = [
            "digital",
            entry["index"],
            pin_entry_raw_sample_index(entry),
            f"{timestamp_s:.12f}",
            timestamp_ps,
            "",
            "",
            "",
            f"0x{snapshot:08X}",
            f"0x{entry['changed_mask']:08X}" if digital_export == DIGITAL_EXPORT_EDGE else "",
            entry["delta_samples"] if digital_export == DIGITAL_EXPORT_EDGE else "",
            entry["delta_time_ps"] if digital_export == DIGITAL_EXPORT_EDGE else "",
        ]
        row.extend((snapshot >> pin) & 1 for pin in range(HAT_PIN_COUNT))
        writer.writerow(row)


def _write_capture_stdout(
    mode: int,
    pin_data: list,
    adc_data: list,
    digital_export: str = DIGITAL_EXPORT_FULL,
    include_osc_digital: bool = False,
):
    """Write captured data to stdout in CSV format."""
    writer = csv.writer(sys.stdout)
    if mode == MODE_HAT:
        _write_digital_capture_rows(writer, pin_data, digital_export, include_gpio_columns=False)
    elif include_osc_digital:
        _write_osc_mixed_stdout(writer, pin_data, adc_data, digital_export)
    else:
        _write_analog_capture_rows(writer, adc_data)


def cmd_monitor(args):
    """Live monitoring mode — prints data to stdout continuously."""
    mode = MODE_HAT if args.mode == "hat" else MODE_OSCILLOSCOPE
    port = require_port(args)
    digital_requested = mode == MODE_HAT or (mode == MODE_OSCILLOSCOPE and args.digital == "on")

    try:
        ensure_rate_options_compatible(args)
        selected_pin_mask = parse_pin_selection(
            args.pins,
            args.pin_mask,
            allowed_digital_pin_mask(mode),
        )
    except ValueError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(2)

    active_pin_mask = selected_pin_mask or allowed_digital_pin_mask(mode)
    stream_mode = (
        DIGITAL_STREAM_CHOICES[args.digital_stream]
        if args.digital_stream is not None
        else DIGITAL_STREAM_PACKED
    )
    adc_sample_rate_hz = default_osc_adc_sample_rate(args) if mode == MODE_OSCILLOSCOPE else None
    digital_sample_rate_hz = None
    if digital_requested:
        if args.pin_rate is not None:
            digital_sample_rate_hz = args.pin_rate
        elif args.pin_divider is None:
            if mode == MODE_OSCILLOSCOPE and adc_sample_rate_hz is not None:
                digital_sample_rate_hz = auto_osc_digital_sample_rate(
                    stream_mode,
                    active_pin_mask,
                    adc_sample_rate_hz,
                )
            else:
                digital_sample_rate_hz = auto_digital_sample_rate(stream_mode, active_pin_mask)

    if not digital_requested and selected_pin_mask is not None:
        print("Error: digital pin selection requires digital capture to be enabled", file=sys.stderr)
        sys.exit(2)
    if mode != MODE_OSCILLOSCOPE and args.adc_rate is not None:
        print("Error: --adc-rate requires --mode oscilloscope", file=sys.stderr)
        sys.exit(2)
    if not digital_requested and args.digital_stream is not None and stream_mode != DIGITAL_STREAM_RAW:
        print("Error: digital streaming requires digital capture to be enabled", file=sys.stderr)
        sys.exit(2)

    reader = SerialReader(port)
    if not reader.connect():
        print("Error: Connection failed", file=sys.stderr)
        sys.exit(1)

    if not reader.set_mode(mode):
        print("Error: Failed to set mode", file=sys.stderr)
        reader.disconnect()
        sys.exit(1)

    if mode == MODE_OSCILLOSCOPE:
        reader.configure_digital_enabled(args.digital == "on")
        if adc_sample_rate_hz is not None and not reader.configure_adc_rate(adc_sample_rate_hz):
            print("Error: Failed to configure ADC sample rate", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)
    elif not reader.configure_hat_digital_trigger(False, 0, TRIGGER_NONE, 0, 1, 1):
        print("Error: Failed to disable hat-mode digital trigger", file=sys.stderr)
        reader.disconnect()
        sys.exit(1)

    if digital_requested and selected_pin_mask is not None:
        if not configure_runtime_digital_pin_mask(reader, mode, selected_pin_mask):
            print("Error: Failed to configure digital pin mask", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if digital_requested:
        if not configure_runtime_digital_stream_mode(reader, mode, stream_mode):
            print("Error: Failed to configure digital stream mode", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if digital_requested and digital_sample_rate_hz is not None:
        if not configure_runtime_digital_rate(reader, mode, digital_sample_rate_hz):
            print("Error: Failed to configure digital sample rate", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)
    elif digital_requested and args.pin_divider is not None:
        if mode == MODE_HAT:
            if not reader.configure_hat_divider(args.pin_divider):
                print("Error: Failed to configure hat-mode digital divider", file=sys.stderr)
                reader.disconnect()
                sys.exit(1)
        elif not reader.configure_osc_digital_divider(args.pin_divider):
            print("Error: Failed to configure oscilloscope digital divider", file=sys.stderr)
            reader.disconnect()
            sys.exit(1)

    if mode == MODE_OSCILLOSCOPE:
        maybe_warn_stream_transport_budget(
            adc_sample_rate_hz,
            digital_sample_rate_hz if digital_requested else None,
            stream_mode,
            active_pin_mask,
        )

    if not reader.start_sampling():
        print("Error: Failed to start sampling", file=sys.stderr)
        reader.disconnect()
        sys.exit(1)

    device_messages: set[str] = set()

    try:
        while running:
            result = reader.receive_frame(timeout=0.1)
            if result is None:
                continue

            msg_type, payload = result


            if handle_device_message(msg_type, payload, device_messages):
                continue

            if args.format == "json":
                _print_json(msg_type, payload)
            else:
                _print_text(msg_type, payload, mode)

    finally:
        reader.stop_sampling()
        reader.disconnect()


def _print_json(msg_type: int, payload: bytes):
    """Print frame data as JSON (one object per line)."""
    ts = datetime.now().isoformat()

    if msg_type == MSG_PIN_DATA:
        snapshots = SerialReader.decode_pin_data(payload)
        for snap in snapshots:
            obj = {"type": "pin", "timestamp": ts, "gpio_raw": snap,
                   "pins": pin_snapshot_to_dict(snap)}
            print(json.dumps(obj), flush=True)

    elif msg_type == MSG_ADC_DATA:
        samples = SerialReader.decode_adc_data(payload)
        for i, val in enumerate(samples):
            ch = i % ADC_CHANNELS
            obj = {"type": "adc", "timestamp": ts, "channel": ch,
                   "raw": val, "voltage": round(SerialReader.adc_to_voltage(val), 4)}
            print(json.dumps(obj), flush=True)

    elif msg_type == MSG_PIN_BATCH:
        batch = SerialReader.decode_pin_batch(payload)
        if batch is not None:
            obj = {
                "type": "pin_batch",
                "timestamp": ts,
                "start_time_ps": batch.start_time_ps,
                "sample_interval_ps": batch.sample_interval_ps,
                "sample_count": batch.sample_count,
                "pin_mask": batch.pin_mask,
                "snapshots": batch.snapshots,
            }
            print(json.dumps(obj), flush=True)

    elif msg_type == MSG_PIN_EDGE_BATCH:
        batch = SerialReader.decode_pin_edge_batch(payload)
        if batch is not None:
            obj = {
                "type": "pin_edge_batch",
                "timestamp": ts,
                "start_time_ps": batch.start_time_ps,
                "sample_interval_ps": batch.sample_interval_ps,
                "sample_count": batch.sample_count,
                "raw_sample_count": batch.raw_sample_count,
                "pin_mask": batch.pin_mask,
                "sample_offsets": batch.sample_offsets,
                "snapshots": batch.snapshots,
            }
            print(json.dumps(obj), flush=True)

    elif msg_type == MSG_PIN_PACKED_BATCH:
        batch = SerialReader.decode_pin_packed_batch(payload)
        if batch is not None:
            obj = {
                "type": "pin_packed_batch",
                "timestamp": ts,
                "start_time_ps": batch.start_time_ps,
                "sample_interval_ps": batch.sample_interval_ps,
                "sample_count": batch.sample_count,
                "pin_mask": batch.pin_mask,
                "pin_count": batch.pin_count,
                "snapshots": batch.snapshots,
            }
            print(json.dumps(obj), flush=True)

    elif msg_type == MSG_ADC_BATCH:
        batch = SerialReader.decode_adc_batch(payload)
        if batch is not None:
            obj = {
                "type": "adc_batch",
                "timestamp": ts,
                "start_time_ps": batch.start_time_ps,
                "sample_interval_ps": batch.sample_interval_ps,
                "sample_count": batch.sample_count,
                "channel_count": batch.channel_count,
                "samples": batch.samples,
            }
            print(json.dumps(obj), flush=True)

    elif msg_type == MSG_TRIGGER:
        print(json.dumps({"type": "trigger", "timestamp": ts}), flush=True)


def _print_text(msg_type: int, payload: bytes, mode: int):
    """Print frame data as human-readable text."""
    if msg_type == MSG_PIN_DATA:
        snapshots = SerialReader.decode_pin_data(payload)
        for snap in snapshots:
            print(f"PIN 0x{snap:08X} {format_pin_state(snap)}", flush=True)

    elif msg_type == MSG_ADC_DATA:
        samples = SerialReader.decode_adc_data(payload)
        for i, val in enumerate(samples):
            ch = i % ADC_CHANNELS
            voltage = SerialReader.adc_to_voltage(val)
            print(f"ADC CH{ch} {val:4d} {voltage:.3f}V", flush=True)

    elif msg_type == MSG_PIN_BATCH:
        batch = SerialReader.decode_pin_batch(payload)
        if batch is not None:
            start_s = batch.start_time_ps / 1_000_000_000_000.0
            print(
                f"PIN_BATCH count={batch.sample_count} start={start_s:.6f}s "
                f"interval_ps={batch.sample_interval_ps}",
                flush=True,
            )

    elif msg_type == MSG_PIN_EDGE_BATCH:
        batch = SerialReader.decode_pin_edge_batch(payload)
        if batch is not None:
            start_s = batch.start_time_ps / 1_000_000_000_000.0
            print(
                f"PIN_EDGE_BATCH edges={batch.sample_count} raw_samples={batch.raw_sample_count} "
                f"start={start_s:.6f}s interval_ps={batch.sample_interval_ps}",
                flush=True,
            )

    elif msg_type == MSG_PIN_PACKED_BATCH:
        batch = SerialReader.decode_pin_packed_batch(payload)
        if batch is not None:
            start_s = batch.start_time_ps / 1_000_000_000_000.0
            print(
                f"PIN_PACKED_BATCH count={batch.sample_count} pins={batch.pin_count} "
                f"start={start_s:.6f}s interval_ps={batch.sample_interval_ps}",
                flush=True,
            )

    elif msg_type == MSG_ADC_BATCH:
        batch = SerialReader.decode_adc_batch(payload)
        if batch is not None:
            start_s = batch.start_time_ps / 1_000_000_000_000.0
            print(
                f"ADC_BATCH count={batch.sample_count} channels={batch.channel_count} "
                f"start={start_s:.6f}s interval_ps={batch.sample_interval_ps}",
                flush=True,
            )

    elif msg_type == MSG_TRIGGER:
        print("TRIGGER", flush=True)


def cmd_config(args):
    """Send configuration commands to the Pico."""
    port = require_port(args)
    reader = SerialReader(port)
    if not reader.connect():
        print(json.dumps({"status": "error", "message": "Connection failed"}))
        sys.exit(1)

    success = True
    mode = None

    try:
        ensure_rate_options_compatible(args)
    except ValueError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        success = False

    if args.mode:
        mode = MODE_HAT if args.mode == "hat" else MODE_OSCILLOSCOPE
        if not reader.set_mode(mode):
            success = False

    if args.pin_divider is not None and args.pin_rate is None:
        if mode is None:
            print("Error: --pin-divider requires --mode", file=sys.stderr)
            success = False
        elif mode == MODE_HAT:
            if not reader.configure_hat_divider(args.pin_divider):
                success = False
        elif not reader.configure_osc_digital_divider(args.pin_divider):
            success = False

    if args.pin_rate is not None:
        if mode is None:
            print("Error: --pin-rate requires --mode", file=sys.stderr)
            success = False
        elif not configure_runtime_digital_rate(reader, mode, args.pin_rate):
            success = False

    if args.adc_rate is not None:
        if mode is None or mode != MODE_OSCILLOSCOPE:
            print("Error: --adc-rate requires --mode oscilloscope", file=sys.stderr)
            success = False
        elif not reader.configure_adc_rate(args.adc_rate):
            success = False

    if args.pins or args.pin_mask:
        if mode is None:
            print("Error: digital pin selection requires --mode", file=sys.stderr)
            success = False
        else:
            try:
                pin_mask = parse_pin_selection(args.pins, args.pin_mask, allowed_digital_pin_mask(mode))
            except ValueError as exc:
                print(f"Error: {exc}", file=sys.stderr)
                success = False
            else:
                if pin_mask is not None and not configure_runtime_digital_pin_mask(reader, mode, pin_mask):
                    success = False

    if args.digital_stream:
        if mode is None:
            print("Error: --digital-stream requires --mode", file=sys.stderr)
            success = False
        elif not configure_runtime_digital_stream_mode(
            reader,
            mode,
            DIGITAL_STREAM_CHOICES[args.digital_stream],
        ):
            success = False

    hat_trigger_requested = args.hat_trigger_disable or hat_trigger_args_used(args)
    if hat_trigger_requested:
        if mode is None or mode != MODE_HAT:
            print("Error: hat digital trigger options require --mode hat", file=sys.stderr)
            success = False
        elif args.hat_trigger_disable:
            if hat_trigger_args_used(args):
                print(
                    "Error: use either --hat-trigger-disable or --hat-trigger-pin with trigger settings",
                    file=sys.stderr,
                )
                success = False
            elif not reader.configure_hat_digital_trigger(False, 0, TRIGGER_NONE, 0, 1, 1):
                success = False
        else:
            try:
                hat_digital_trigger = parse_hat_digital_trigger_args(args, mode)
            except ValueError as exc:
                print(f"Error: {exc}", file=sys.stderr)
                success = False
            else:
                if hat_digital_trigger is None:
                    print("Error: --hat-trigger-pin is required to enable hat digital trigger", file=sys.stderr)
                    success = False
                else:
                    (
                        trigger_pin,
                        trigger_edge,
                        pre_trigger_us,
                        post_trigger_us,
                        timeout_ms,
                    ) = hat_digital_trigger
                    if not reader.configure_hat_digital_trigger(
                        True,
                        trigger_pin,
                        trigger_edge,
                        pre_trigger_us,
                        post_trigger_us,
                        timeout_ms,
                    ):
                        success = False

    if success and args.trigger and args.trigger != "none":
        try:
            osc_trigger = parse_osc_trigger_args(args, mode)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            success = False
        else:
            if osc_trigger is not None:
                trigger_channel, trigger_mode, trigger_level = osc_trigger
                if not reader.configure_trigger(trigger_channel, trigger_mode, trigger_level):
                    print("Error: Failed to configure oscilloscope trigger", file=sys.stderr)
                    success = False

    if success and args.digital is not None:
        if not reader.configure_digital_enabled(args.digital == "on"):
            success = False

    result = {"status": "ok" if success else "error"}
    print(json.dumps(result))
    reader.disconnect()
    if not success:
        sys.exit(1)


def cmd_protocol(args):
    """Decode protocol traffic from a digital capture CSV."""
    input_path = Path(args.input)
    if not input_path.is_file():
        print(f"Error: Capture file not found: {input_path}", file=sys.stderr)
        sys.exit(1)

    diagnostics: list[str] = []

    try:
        capture = load_capture_csv(str(input_path))
        emit_active_pin_summary(capture)

        if args.decoder == "uart":
            if args.data_pin is None or args.baud is None:
                raise ValueError("UART decoding requires --data-pin and --baud")

            events = decode_uart(
                capture,
                data_pin=args.data_pin,
                baud=args.baud,
                data_bits=args.data_bits,
                parity=args.parity,
                stop_bits=args.stop_bits,
                invert=args.invert,
            )
        elif args.decoder == "i2c":
            if args.scl_pin is None or args.sda_pin is None:
                raise ValueError("I2C decoding requires --scl-pin and --sda-pin")

            events = decode_i2c(capture, scl_pin=args.scl_pin, sda_pin=args.sda_pin)
        elif args.decoder == "dshot":
            if args.data_pin is None:
                raise ValueError("DShot decoding requires --data-pin")

            events = decode_dshot(
                capture,
                data_pin=args.data_pin,
                dshot_rate=args.dshot_rate,
                bidirectional=args.bidirectional,
                pole_count=args.pole_count,
                diagnostics=diagnostics,
            )
        else:
            if args.clock_pin is None:
                raise ValueError("SPI decoding requires --clock-pin")
            if args.mosi_pin is None and args.miso_pin is None:
                raise ValueError("SPI decoding requires --mosi-pin and/or --miso-pin")

            events = decode_spi(
                capture,
                clock_pin=args.clock_pin,
                mosi_pin=args.mosi_pin,
                miso_pin=args.miso_pin,
                cs_pin=args.cs_pin,
                mode=args.spi_mode,
                bits_per_word=args.bits_per_word,
                bit_order=args.bit_order,
                cs_active=args.cs_active,
            )
    except (OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)

    if args.format == "json":
        for event in events:
            print(json.dumps(event.to_dict()), flush=True)
    else:
        for event in events:
            print(format_protocol_event(event), flush=True)

    if not events:
        for diagnostic in diagnostics:
            print(f"Diagnostic: {diagnostic}", file=sys.stderr)
        print("No protocol events decoded", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(
        prog="pico_oscilloscope",
        description="Pico Oscilloscope — CLI for capture and monitoring",
    )
    parser.add_argument("--port", "-p", help="Serial port (e.g., COM3, /dev/ttyACM0)")

    subparsers = parser.add_subparsers(dest="command", required=True)

    # status
    sub_status = subparsers.add_parser("status", help="Get device status (JSON)")

    # capture
    sub_capture = subparsers.add_parser("capture", help="Capture data to CSV")
    sub_capture.add_argument("--mode", "-m", choices=["hat", "oscilloscope"], default="hat",
                             help="Operating mode")
    sub_capture.add_argument("--duration", "-d", type=float, default=5.0,
                             help="Capture duration in seconds")
    sub_capture.add_argument("--output", "-o", type=str, default=None,
                             help="Output CSV file (stdout if omitted)")
    sub_capture.add_argument("--trigger", "-t", choices=["none", "rising", "falling", "both"],
                             default="none", help="Trigger mode (osc mode only)")
    sub_capture.add_argument("--channel", "-c", type=int, default=0,
                             help=f"Trigger channel (0-{ADC_CHANNELS - 1})")
    sub_capture.add_argument("--level", "-l", type=int, default=2048,
                             help=f"Trigger level (0-{ADC_MAX_VALUE})")
    sub_capture.add_argument("--digital", choices=["on", "off"], default="on",
                             help="Enable or disable oscilloscope-mode digital capture")
    sub_capture.add_argument("--pin-divider", type=float, default=None,
                             help="Digital PIO clock divider (1.0 = fastest)")
    sub_capture.add_argument("--pin-rate", type=parse_sample_rate,
                             help="Digital GPIO snapshot rate, for example 100k or 2M")
    sub_capture.add_argument("--adc-rate", type=parse_sample_rate,
                             help="Oscilloscope aggregate ADC sample rate (default: 200k), for example 400k")
    sub_capture.add_argument("--pins", type=str,
                             help="Comma-separated GPIO list or ranges for digital capture (for example 0,1,4-6)")
    sub_capture.add_argument("--pin-mask", type=str,
                             help="Raw digital pin mask (for example 0x0000003F)")
    sub_capture.add_argument("--digital-export", choices=[DIGITAL_EXPORT_FULL, DIGITAL_EXPORT_EDGE],
                             default=DIGITAL_EXPORT_FULL,
                             help="Digital export style; 'edge' also enables device-side edge streaming")
    sub_capture.add_argument("--digital-stream", choices=sorted(DIGITAL_STREAM_CHOICES),
                             default=None,
                             help="Device-side digital stream mode (default: packed, or edge for edge export)")
    sub_capture.add_argument("--hat-trigger-pin", "--digital-trigger-pin", dest="hat_trigger_pin", type=int,
                             help="Hat-mode GPIO pin used as the digital trigger")
    sub_capture.add_argument("--hat-trigger-edge", "--digital-trigger-edge", dest="hat_trigger_edge",
                             choices=sorted(DIGITAL_TRIGGER_EDGE_CHOICES),
                             help="Hat-mode digital trigger edge (default: rising)")
    sub_capture.add_argument("--hat-pre-trigger-us", "--digital-pre-trigger-us", dest="hat_pre_trigger_us",
                             type=int,
                             help="Hat-mode pre-trigger window in microseconds")
    sub_capture.add_argument("--hat-post-trigger-us", "--digital-post-trigger-us", dest="hat_post_trigger_us",
                             type=int,
                             help="Hat-mode post-trigger window in microseconds")
    sub_capture.add_argument("--hat-trigger-timeout-ms", "--digital-trigger-timeout-ms",
                             dest="hat_trigger_timeout_ms", type=int,
                             help="Hat-mode trigger timeout in milliseconds")

    # monitor
    sub_monitor = subparsers.add_parser("monitor", help="Live monitoring (continuous)")
    sub_monitor.add_argument("--mode", "-m", choices=["hat", "oscilloscope"], default="hat",
                             help="Operating mode")
    sub_monitor.add_argument("--format", "-f", choices=["text", "json"], default="text",
                             help="Output format")
    sub_monitor.add_argument("--digital", choices=["on", "off"], default="on",
                             help="Enable or disable oscilloscope-mode digital capture")
    sub_monitor.add_argument("--pin-divider", type=float, default=None,
                             help="Digital PIO clock divider (1.0 = fastest)")
    sub_monitor.add_argument("--pin-rate", type=parse_sample_rate,
                             help="Digital GPIO snapshot rate, for example 100k or 2M")
    sub_monitor.add_argument("--adc-rate", type=parse_sample_rate,
                             help="Oscilloscope aggregate ADC sample rate (default: 200k), for example 400k")
    sub_monitor.add_argument("--pins", type=str,
                             help="Comma-separated GPIO list or ranges for digital capture (for example 0,1,4-6)")
    sub_monitor.add_argument("--pin-mask", type=str,
                             help="Raw digital pin mask (for example 0x0000003F)")
    sub_monitor.add_argument("--digital-stream", choices=sorted(DIGITAL_STREAM_CHOICES),
                             default=None,
                             help="Device-side digital stream mode (default: packed)")

    # config
    sub_config = subparsers.add_parser("config", help="Configure device")
    sub_config.add_argument("--mode", "-m", choices=["hat", "oscilloscope"],
                            help="Set operating mode")
    sub_config.add_argument("--trigger", "-t", choices=["none", "rising", "falling", "both"],
                            help="Trigger mode")
    sub_config.add_argument("--channel", "-c", type=int, default=0,
                            help=f"Trigger channel (0-{ADC_CHANNELS - 1})")
    sub_config.add_argument("--level", "-l", type=int, default=2048,
                            help=f"Trigger level (0-{ADC_MAX_VALUE})")
    sub_config.add_argument("--digital", choices=["on", "off"],
                            help="Enable or disable oscilloscope-mode digital capture")
    sub_config.add_argument("--pin-divider", type=float,
                            help="Digital PIO clock divider (requires --mode)")
    sub_config.add_argument("--pin-rate", type=parse_sample_rate,
                            help="Digital GPIO snapshot rate (requires --mode)")
    sub_config.add_argument("--adc-rate", type=parse_sample_rate,
                            help="Oscilloscope aggregate ADC sample rate (requires --mode oscilloscope)")
    sub_config.add_argument("--pins", type=str,
                            help="Comma-separated GPIO list or ranges for digital capture (requires --mode)")
    sub_config.add_argument("--pin-mask", type=str,
                            help="Raw digital pin mask (requires --mode)")
    sub_config.add_argument("--digital-stream", choices=sorted(DIGITAL_STREAM_CHOICES),
                            help="Device-side digital stream mode (requires --mode)")
    sub_config.add_argument("--hat-trigger-pin", type=int,
                            help="Hat-mode GPIO pin used as the digital trigger")
    sub_config.add_argument("--hat-trigger-edge", choices=sorted(DIGITAL_TRIGGER_EDGE_CHOICES),
                            help="Hat-mode digital trigger edge (default: rising)")
    sub_config.add_argument("--hat-pre-trigger-us", type=int,
                            help="Hat-mode pre-trigger window in microseconds")
    sub_config.add_argument("--hat-post-trigger-us", type=int,
                            help="Hat-mode post-trigger window in microseconds")
    sub_config.add_argument("--hat-trigger-timeout-ms", type=int,
                            help="Hat-mode trigger timeout in milliseconds")
    sub_config.add_argument("--hat-trigger-disable", action="store_true",
                            help="Disable hat-mode digital trigger")

    # protocol
    sub_protocol = subparsers.add_parser(
        "protocol",
        help="Decode UART, I2C, SPI, or DShot traffic from a digital capture CSV",
    )
    sub_protocol.add_argument("--input", "-i", required=True,
                              help="Digital capture CSV file")
    sub_protocol.add_argument("decoder", choices=["uart", "i2c", "spi", "dshot"],
                              help="Protocol decoder to run")
    sub_protocol.add_argument("--format", "-f", choices=["text", "json"], default="text",
                              help="Output format")
    sub_protocol.add_argument("--data-pin", type=int,
                              help="UART RX/TX GPIO pin")
    sub_protocol.add_argument("--baud", type=float,
                              help="UART baud rate")
    sub_protocol.add_argument("--data-bits", type=int, default=8,
                              help="UART data bits (5-9)")
    sub_protocol.add_argument("--parity", choices=["none", "even", "odd"], default="none",
                              help="UART parity")
    sub_protocol.add_argument("--stop-bits", type=int, choices=[1, 2], default=1,
                              help="UART stop bits")
    sub_protocol.add_argument("--invert", action="store_true",
                              help="Invert UART line polarity before decoding")
    sub_protocol.add_argument("--dshot-rate", choices=["auto", "150", "300", "600"],
                              default="auto",
                              help="DShot bitrate in kbit/s")
    sub_protocol.add_argument("--bidirectional", action="store_true",
                              help="Decode shared-line bidirectional DShot telemetry and EDT")
    sub_protocol.add_argument("--pole-count", type=int,
                              help="Motor pole count used to convert electrical RPM to mechanical RPM")
    sub_protocol.add_argument("--scl-pin", type=int,
                              help="I2C SCL GPIO pin")
    sub_protocol.add_argument("--sda-pin", type=int,
                              help="I2C SDA GPIO pin")
    sub_protocol.add_argument("--clock-pin", type=int,
                              help="SPI clock GPIO pin")
    sub_protocol.add_argument("--mosi-pin", type=int,
                              help="SPI MOSI GPIO pin")
    sub_protocol.add_argument("--miso-pin", type=int,
                              help="SPI MISO GPIO pin")
    sub_protocol.add_argument("--cs-pin", type=int,
                              help="SPI chip-select GPIO pin")
    sub_protocol.add_argument("--spi-mode", type=int, choices=[0, 1, 2, 3], default=0,
                              help="SPI mode")
    sub_protocol.add_argument("--bits-per-word", type=int, default=8,
                              help="SPI bits per word")
    sub_protocol.add_argument("--bit-order", choices=["msb", "lsb"], default="msb",
                              help="SPI bit order")
    sub_protocol.add_argument("--cs-active", choices=["low", "high"], default="low",
                              help="SPI chip-select active polarity")

    args = parser.parse_args()

    commands = {
        "status": cmd_status,
        "capture": cmd_capture,
        "monitor": cmd_monitor,
        "config": cmd_config,
        "protocol": cmd_protocol,
    }

    commands[args.command](args)


if __name__ == "__main__":
    main()
