# SPDX-License-Identifier: Apache-2.0
"""Negative and positive checks for the offline image inspector."""
from pathlib import Path
import struct
import tempfile
import unittest

from check_images import image_size, verify_boot, check_product


def sparse(blocks):
    return struct.pack("<I4H4I", 0xed26ff3a, 1, 0, 28, 12, 4096, blocks, 1, 0)


def boot(board, cmdline="androidboot.hardware=mt6755"):
    image = bytearray(6144)
    image[:8] = b"ANDROID!"
    struct.pack_into("<9I", image, 8, len(board), 0x40080000, 4, 0x45000000,
                     0, 0, 0x44000000, 2048, 0)
    image[64:64+len(cmdline)] = cmdline.encode()
    image[2048:2048+len(board)] = board
    image[4096:4100] = b"test"
    return image


class ImageChecks(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.file = Path(d.name) / "system.img"

    def test_sparse_and_raw(self):
        self.file.write_bytes(b"raw")
        self.assertEqual(image_size(self.file), 3)
        for tag, payload in [(0xcac1, bytes(8192)), (0xcac2, b"fill"), (0xcac3, b"")]:
            self.file.write_bytes(sparse(2) + struct.pack("<HHII", tag, 0, 2, 12 + len(payload)) + payload)
            self.assertEqual(image_size(self.file), 8192)

    def test_truncated_or_overstated(self):
        for chunk in (b"", struct.pack("<HHII", 0xcac1, 0, 2, 8204),
                      struct.pack("<HHII", 0xcac3, 0, 3, 12),
                      struct.pack("<HHII", 0xcac3, 0, 2, 12) + b"x"):
            self.file.write_bytes(sparse(2) + chunk)
            with self.assertRaises(ValueError):
                image_size(self.file)

    def test_reject_foreign_board_before_system(self):
        (self.file.parent / "boot.img").write_bytes(boot(b"l681"))
        with self.assertRaisesRegex(ValueError, "kernel/DTB"):
            check_product("m681", self.file.parent)

    def test_boot(self):
        arg = "androidboot.hardware=mt6755"
        verify_boot("m681", boot(b"m"), b"m", arg)
        for image in (boot(b"l"), boot(b"m")[:-1], boot(b"m", arg + " " + arg)):
            with self.assertRaises(ValueError):
                verify_boot("m681", image, b"m", arg)


if __name__ == "__main__":
    unittest.main()
