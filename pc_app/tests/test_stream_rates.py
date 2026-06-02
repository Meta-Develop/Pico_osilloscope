import csv
import io
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from main import (  # noqa: E402
    ADC_CHANNELS,
    DIGITAL_STREAM_PACKED,
    MODE_OSCILLOSCOPE,
    OSC_DIGITAL_PIN_MASK,
    TRIGGER_RISING,
    _write_capture_csv,
    _write_capture_stdout,
    auto_osc_digital_sample_rate,
    osc_digital_output_path,
    parse_osc_trigger_args,
)


class StreamRateTest(unittest.TestCase):
    def test_auto_osc_digital_rate_caps_mixed_stream_default(self) -> None:
        self.assertEqual(
            auto_osc_digital_sample_rate(
                DIGITAL_STREAM_PACKED,
                OSC_DIGITAL_PIN_MASK,
                200_000,
            ),
            100_000,
        )

    def test_auto_osc_digital_rate_keeps_minimum_with_high_adc_rate(self) -> None:
        self.assertEqual(
            auto_osc_digital_sample_rate(
                DIGITAL_STREAM_PACKED,
                OSC_DIGITAL_PIN_MASK,
                500_000,
            ),
            10_000,
        )

    def test_oscilloscope_trigger_accepts_three_external_adc_channels(self) -> None:
        args = SimpleNamespace(trigger="rising", channel=ADC_CHANNELS - 1, level=4095)

        self.assertEqual(
            parse_osc_trigger_args(args, MODE_OSCILLOSCOPE),
            (ADC_CHANNELS - 1, TRIGGER_RISING, 4095),
        )

    def test_oscilloscope_trigger_rejects_adc3_external_channel(self) -> None:
        args = SimpleNamespace(trigger="rising", channel=ADC_CHANNELS, level=2048)

        with self.assertRaisesRegex(ValueError, "between 0 and 2"):
            parse_osc_trigger_args(args, MODE_OSCILLOSCOPE)

    def test_oscilloscope_capture_writes_sibling_digital_csv(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            output_path = Path(temp_dir) / "scope.csv"
            pin_data = [
                {
                    "index": 1,
                    "raw_sample_index": 0,
                    "timestamp": 0.0,
                    "timestamp_ps": 100,
                    "gpio_raw": 0x00000005,
                }
            ]
            adc_data = [
                {
                    "index": 0,
                    "timestamp": 0.0,
                    "timestamp_ps": 100,
                    "channel": 0,
                    "raw": 2048,
                    "voltage": 1.65,
                }
            ]

            digital_path = _write_capture_csv(
                str(output_path),
                MODE_OSCILLOSCOPE,
                pin_data,
                adc_data,
                write_osc_digital=True,
            )

            self.assertEqual(digital_path, osc_digital_output_path(str(output_path)))
            self.assertTrue(output_path.is_file())
            self.assertTrue(Path(digital_path).is_file())
            self.assertEqual(
                output_path.read_text().splitlines()[0],
                "index,timestamp,timestamp_ps,channel,raw,voltage",
            )
            self.assertIn("gpio_raw,GPIO0,GPIO1", Path(digital_path).read_text())

    def test_oscilloscope_stdout_mixed_csv_includes_digital_rows(self) -> None:
        pin_data = [
            {
                "index": 1,
                "raw_sample_index": 0,
                "timestamp": 0.0,
                "timestamp_ps": 100,
                "gpio_raw": 0x00000005,
            }
        ]
        adc_data = [
            {
                "index": 0,
                "timestamp": 0.0,
                "timestamp_ps": 100,
                "channel": 0,
                "raw": 2048,
                "voltage": 1.65,
            }
        ]
        stdout = io.StringIO()

        with redirect_stdout(stdout):
            _write_capture_stdout(
                MODE_OSCILLOSCOPE,
                pin_data,
                adc_data,
                include_osc_digital=True,
            )

        rows = list(csv.reader(io.StringIO(stdout.getvalue())))
        self.assertEqual(rows[0][0], "stream")
        self.assertIn("gpio_raw", rows[0])
        self.assertEqual([row[0] for row in rows[1:]], ["analog", "digital"])


if __name__ == "__main__":
    unittest.main()
