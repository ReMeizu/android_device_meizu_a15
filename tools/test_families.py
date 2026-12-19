#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Family checks using only this repository, GNU Make and fdtget."""
from pathlib import Path
import tempfile
import unittest

from families import BOARDS, ROOT, check_board, evaluate, inspect, split_image


class FamilyTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for board in (*BOARDS, "common"):
            (self.root / board).symlink_to(ROOT / board, target_is_directory=True)
        self.kernels = self.root / "prebuilt-kernel"
        self.kernels.mkdir()

    def test_roundtrip(self):
        output = self.root / "parts"
        rows = inspect(ROOT, output=output)
        self.assertEqual(len(rows), len(BOARDS))
        for row in rows:
            board = row["board"]
            kernel = output / (row["core_sha256"] + ".gz")
            dtb = output / (board + ".dtb")
            original = ROOT / "prebuilt-kernel" / ("Image.gz-dtb-" + board)
            self.assertEqual(kernel.read_bytes() + dtb.read_bytes(), original.read_bytes())

    def test_wrong_board_even_when_kernel_matches(self):
        for board, other in [("m681", "l681"), ("m6", "m6t"), ("m5s", "m2note")]:
            with self.subTest(board=board):
                (self.kernels / ("Image.gz-dtb-" + board)).symlink_to(
                    ROOT / "prebuilt-kernel" / ("Image.gz-dtb-" + other))
                with self.assertRaisesRegex(ValueError, "incompatible DTB"):
                    check_board(self.root, board)

    def test_truncated_or_multiple_dtbs(self):
        original = (ROOT / "prebuilt-kernel/Image.gz-dtb-m6").read_bytes()
        core, dtb = split_image(original)
        for data in (core[:-1], core, original[:-1], original + dtb):
            with self.assertRaises(ValueError):
                split_image(data)

    def test_m6_and_m6t_keep_their_boot_parameters(self):
        for board, second, recovery, height in [
                ("m6", "0x00f00000", "33554432", "1280"),
                ("m6t", "0x00e88000", "67108864", "1440")]:
            v = evaluate(ROOT, board)
            self.assertEqual(v["BOARD_SECOND_OFFSET"], second)
            self.assertEqual(v["BOARD_RECOVERYIMAGE_PARTITION_SIZE"], recovery)
            self.assertEqual(v["TARGET_SCREEN_HEIGHT"], height)


if __name__ == "__main__":
    unittest.main()
