"""无相机时复核采集文件布局和时钟异常。"""
import contextlib
import io
import struct
import unittest
from unittest.mock import Mock

import numpy as np

from capture import record


class CaptureTest(unittest.TestCase):
    def test_stream(self):
        pipe = Mock()
        frame = pipe.wait_for_frames.return_value.get_depth_frame.return_value
        frame.get_timestamp.side_effect = [100., 100., 133., 133.]
        frame.get_frame_number.side_effect = [22, 23]
        frame.get_data.return_value = np.full((480, 848), 1200, np.uint16)
        file = io.BytesIO()
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
            record(pipe, .001, file, 3)
        raw = file.getvalue()
        stride = 8 + 480 * 848 * 2
        self.assertEqual(len(raw), 4 + 2 * stride)
        self.assertAlmostEqual(struct.unpack_from("<f", raw)[0], .001)
        self.assertEqual(struct.unpack_from("<qH", raw, 4), (0, 1200))
        self.assertEqual(struct.unpack_from("<qH", raw, 4 + stride), (33000000, 1200))


if __name__ == "__main__":
    unittest.main()
