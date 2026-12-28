# SPDX-License-Identifier: Apache-2.0
"""Negative and positive checks for the offline image inspector."""
from pathlib import Path
import struct
import tempfile
import unittest

from check_images import check_product, image_size, parse_boot, verify_boot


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

    def test_isolated_probe_cannot_change_catalog_or_relabel_an_active_board(self):
        from families import BOARDS, select_boards

        original = dict(BOARDS)
        profile = ("mt6755", "mt6755")
        image = boot(b"test")
        parsed = parse_boot("m5note", image, "androidboot.hardware=mt6755", draft=profile)
        self.assertEqual(parsed.kernel, b"test")
        self.assertNotIn("m5note", select_boards(soc="mt6755"))
        with self.assertRaises(KeyError):
            parse_boot("m5note", image, "")
        for name, pair in [("m681", profile), ("../m5note", profile),
                           ("m5note", ("mt6755", "mt6753"))]:
            with self.subTest(name=name), self.assertRaises(ValueError):
                parse_boot(name, image, "", draft=pair)
        self.assertEqual(BOARDS, original)

    def test_header_parser_preserves_extended_arguments_and_optional_second(self):
        image = boot(b"kernel")
        image[64:576] = b"p" * 511 + b" "
        extra = b"androidboot.hardware=mt6755"
        image[608:608+len(extra)] = extra
        struct.pack_into("<II", image, 24, 4, 0x40f00000)
        with self.assertRaisesRegex(ValueError, "truncated"):
            parse_boot("m681", image, extra.decode())
        image.extend(bytes(2048))
        parsed = parse_boot("m681", image, extra.decode(), probe_size=4)
        self.assertEqual(parsed.kernel, b"kernel")
        self.assertEqual(parsed.ramdisk_size, 4)
        self.assertEqual(parsed.cmdline.split()[-1], extra.decode())
        with self.assertRaisesRegex(ValueError, "probe sizes"):
            parse_boot("m681", image, extra.decode(), probe_size=5)

    def test_header_parser_rejects_bad_geometry_before_exposing_payload(self):
        for offset, value in ((8, 0), (12, 0), (16, 0), (20, 0), (28, 1),
                              (32, 0), (36, 0), (36, 4096), (40, 1)):
            image = boot(b"k")
            struct.pack_into("<I", image, offset, value)
            with self.subTest(offset=offset, value=value), self.assertRaises(ValueError):
                parse_boot("m681", image, "")


if __name__ == "__main__":
    unittest.main()
