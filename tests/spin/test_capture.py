"""协议有效性测试，不连接串口。"""
from pathlib import Path
import sys
import unittest
import tempfile
import csv

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools"))
from spin_capture import Capture, frame, extract


class CaptureTests(unittest.TestCase):
    def new_capture(self):
        c = Capture()
        c.accept([0, 1, 256, 1, 0, 1000, 100000, 100000, 100000, 100000])
        return c

    def test_complete(self):
        c = self.new_capture()
        for i in range(256):
            c.accept([1, 1, i, i, 1000, -1000, i, -i, 100, -100])
        c.accept([2, 1, 256, 0, 0, 0, 0, 0, 0, 0])
        self.assertEqual(c.reason, 0)
        self.assertEqual(len(c.points), 256)

    def test_missing_packet(self):
        with self.assertRaises(ValueError):
            self.new_capture().accept([1, 1, 1, 1, 1000, -1000, 0, 0, 0, 0])

    def test_wrong_pair(self):
        with self.assertRaises(ValueError):
            self.new_capture().accept([1, 1, 0, 0, 1000, 1000, 0, 0, 0, 0])

    def test_false_complete(self):
        with self.assertRaises(ValueError):
            self.new_capture().accept([2, 1, 0, 0, 0, 0, 0, 0, 0, 0])

    def test_abort_and_replay(self):
        c = self.new_capture()
        c.accept([1, 1, 0, 0, 1000, -1000, 0, 0, 0, 0])
        c.accept([2, 1, 1, 1, 0, 0, 0, 0, 0, 0])
        self.assertEqual(c.reason, 1)
        c.accept([0, 1, 256, 1, 0, 1000, 100000, 100000, 100000, 100000])
        self.assertEqual(c.points, [])
        self.assertIsNone(c.reason)

    def test_ignore_unrelated_telemetry(self):
        self.assertIsNone(frame("fw:100,1.000,1.000,100"))
        self.assertIsNone(frame("key id=1 pressed"))

    def test_single_wheel(self):
        for kind, mode, targets in [(5, "wheel1", [1000, 0]), (6, "wheel2", [0, 1000])]:
            c = Capture()
            c.accept([kind, 1, 256, 1, 0, 1000, 100000, 100000, 100000, 100000])
            c.accept([1, 1, 0, 0, *targets, 0, 0, 0, 0])
            self.assertEqual(c.header["mode"], mode)
            self.assertEqual(len(c.points), 1)

    def test_extract_retransmission(self):
        header = [5, 1, 256, 1, 0, 1000, 100000, 100000, 100000, 100000]
        points = [[1, 1, i, i, 1000, 0, i, 0, 100, 0] for i in range(256)]
        frames = [header, points[0], points[2], header, *points, [2, 1, 256, 0, 0, 0, 0, 0, 0, 0]]
        lines = ['fw:'+','.join(str(v) for v in f) for f in frames]
        c = Capture()
        extract(lines, c)
        self.assertEqual(c.replays, 1)
        self.assertEqual(len(c.points), 256)
        self.assertEqual(c.reason, 0)

    def test_live_status_uses_board_time(self):
        c = self.new_capture()
        c.accept([3, 1, 3, 10, 0, 10009, 1000, -1000, 100, -100])
        c.accept([3, 1, 3, 100, 0, 10099, 1000, -1000, 100, -100])
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'record.csv'
            metadata = c.save(output)
            self.assertEqual(metadata['live_origin_estimate_ms'], 10000)
            self.assertEqual(metadata['live_observed_mean_gap_ms'], 90)
            with output.with_name('record_live.csv').open(encoding='utf-8') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([int(r['time_ms']) for r in rows], [9, 99])
            self.assertEqual(float(rows[0]['left_mm_s']), 29.1719)


if __name__ == "__main__":
    unittest.main()
