import struct
import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from serial_reader import (  # noqa: E402
    MSG_PIN_BATCH,
    MSG_STATUS,
    PIN_PACKED_BATCH_HEADER_SIZE,
    SerialReader,
    STATUS_OK,
    crc8_maxim,
)


def frame(msg_type: int, payload: bytes) -> bytes:
    header = struct.pack("<BBH", 0xAA, msg_type, len(payload))
    return header + payload + bytes([crc8_maxim(header[1:] + payload)])


class FakeSerial:
    def __init__(self, data: bytes) -> None:
        self.data = bytearray(data)
        self.timeout = 1.0
        self.is_open = True

    def read(self, count: int) -> bytes:
        chunk = bytes(self.data[:count])
        del self.data[:count]
        return chunk


def pack_snapshots(pin_mask: int, snapshots: list[int]) -> bytes:
    pins = [pin for pin in range(32) if pin_mask & (1 << pin)]
    packed = bytearray((len(snapshots) * len(pins) + 7) // 8)

    for sample_index, snapshot in enumerate(snapshots):
        for pin_index, pin in enumerate(pins):
            if snapshot & (1 << pin):
                bit_index = sample_index * len(pins) + pin_index
                packed[bit_index // 8] |= 1 << (bit_index % 8)

    return bytes(packed)


class SerialReaderPackedBatchTest(unittest.TestCase):
    def test_decode_pin_packed_batch_reconstructs_full_snapshots(self) -> None:
        pin_mask = (1 << 0) | (1 << 3) | (1 << 7)
        snapshots = [
            0,
            1 << 0,
            (1 << 3) | (1 << 7),
            (1 << 0) | (1 << 3) | (1 << 7),
            1 << 7,
        ]
        payload = (
            struct.pack(
                "<QQHIBB",
                123,
                50,
                len(snapshots),
                pin_mask,
                3,
                0,
            )
            + pack_snapshots(pin_mask, snapshots)
        )

        self.assertEqual(PIN_PACKED_BATCH_HEADER_SIZE, 24)
        batch = SerialReader.decode_pin_packed_batch(payload)

        self.assertIsNotNone(batch)
        assert batch is not None
        self.assertEqual(batch.start_time_ps, 123)
        self.assertEqual(batch.sample_interval_ps, 50)
        self.assertEqual(batch.sample_count, len(snapshots))
        self.assertEqual(batch.pin_mask, pin_mask)
        self.assertEqual(batch.snapshots, snapshots)

    def test_wait_status_ok_preserves_data_frames_while_reading_status(self) -> None:
        reader = SerialReader("/dev/null")
        reader.ser = FakeSerial(
            frame(MSG_PIN_BATCH, b"payload") + frame(MSG_STATUS, bytes([STATUS_OK]))
        )

        self.assertTrue(reader._wait_status_ok(timeout=0.1))
        self.assertEqual(reader.receive_frame(timeout=0.1), (MSG_PIN_BATCH, b"payload"))


if __name__ == "__main__":
    unittest.main()
