import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from main import (  # noqa: E402
    DIGITAL_STREAM_PACKED,
    OSC_DIGITAL_PIN_MASK,
    auto_osc_digital_sample_rate,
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


if __name__ == "__main__":
    unittest.main()
