"""离线模拟 D430 全局时钟异常。不打开相机或控制器。"""
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import step_record as sr


class TestClock(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = Path(d.name) / "latest"
        self.publisher = sr.LivePublisher(self.path)
        self.raw = bytes(848 * 480 * 2)
        self.epoch = 1_798_291_388_000_000_000
        self.tick = 15_000_000_000

    def frame(self, number, age=14_000_000, offset=0, domain=2, stamp=None):
        self.tick += 33_333_333
        if stamp is None:
            stamp = (self.tick - age + self.epoch) / 1e6
        with patch.object(sr.time, "monotonic_ns", return_value=self.tick), \
             patch.object(sr.time, "time_ns", return_value=self.epoch + self.tick + offset):
            return self.publisher.push(self.tick, number, stamp, domain, .001, self.raw)

    def test_ntp_both_directions(self):
        self.assertTrue(self.frame(16))
        for n, shift in [(17, -4_079_114_000), (21, 4_079_114_000)]:
            last = self.path.read_bytes()
            self.assertFalse(self.frame(n, offset=shift))
            for j in (1, 2):
                self.assertFalse(self.frame(n+j))
            self.assertEqual(self.path.read_bytes(), last)
            self.assertTrue(self.frame(n+3))
            data = self.path.read_bytes()
            magic, arrival, number, capture = struct.unpack("<QqQq", data[:32])
            self.assertEqual((len(data), magic, number), (5216, 0x4443343330455832, n+3))
            self.assertTrue(0 < capture <= arrival)
            self.assertLess(abs(arrival - capture - 14_000_000), 1024)

    def test_bad_never_overwrites(self):
        self.assertFalse(self.frame(1, domain=0))
        self.assertFalse(self.path.exists())
        self.assertFalse(self.frame(2, stamp=float("nan")))
        self.assertFalse(self.frame(3, age=105_000_000))
        self.assertFalse(self.frame(4))
        self.assertFalse(self.frame(5))
        self.assertTrue(self.frame(6))
        before = self.path.read_bytes()
        self.assertFalse(self.frame(6))
        self.assertFalse(self.frame(7, age=95_000_000))
        self.assertFalse(self.frame(8))
        self.assertFalse(self.frame(9, age=-1_000_000))
        self.assertFalse(self.frame(10))
        self.assertFalse(self.frame(11))
        self.assertEqual(self.path.read_bytes(), before)
        self.assertTrue(self.frame(12))


if __name__ == "__main__":
    unittest.main()
