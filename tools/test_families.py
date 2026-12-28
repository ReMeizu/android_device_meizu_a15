#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Family checks using only this repository, GNU Make and fdtget."""
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from families import BOARDS, MAKE, ROOT, check_board, check_dtb, evaluate, inspect, select_boards, split_image


def fdt(*args):
    return subprocess.check_output(["fdtget", *args], text=True).split()


class FamilyTests(unittest.TestCase):
    def test_profile_catalog_rejects_bad_rows(self):
        from families import read_profiles

        good = "REMEIZU_PROFILE_unit := mt6755 mt6750 720 1280 320 0 11230000.mmc"
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "boards.mk"
            path.write_text(good + " fingerprint\n")
            self.assertEqual(read_profiles(path)["unit"].features, {"fingerprint"})
            for bad in ("", good + "\n" + good, good + " gyro gyro", good + " mystery",
                        good.replace(" 0 ", " 90 "), good.replace("320", "bad"),
                        good.replace("11230000.mmc", "11240000.mmc"),
                        good.replace("mt6750", "$(SOC)"), good.replace("1280 ", "")):
                with self.subTest(row=bad), self.assertRaises(ValueError):
                    path.write_text(bad)
                    read_profiles(path)

    def test_profile_coverage_and_display(self):
        from families import PROFILES

        self.assertEqual(set(PROFILES), {p.parent.name for p in ROOT.glob("*/AndroidProducts.mk")})
        self.assertEqual(PROFILES["m2note"].soc, PROFILES["m5s"].soc)
        self.assertEqual((PROFILES["m2note"].density, PROFILES["m5s"].density), (480, 320))
        self.assertEqual((PROFILES["m6"].height, PROFILES["m6t"].height), (1280, 1440))
        for board, profile in PROFILES.items():
            with self.subTest(board=board):
                values = evaluate(ROOT, board)
                self.assertEqual(values["PRODUCT_AAPT_PREF_CONFIG"],
                                 {320: "xhdpi", 480: "xxhdpi"}[profile.density])
                self.assertEqual(values.get("PRODUCT_CHARACTERISTICS") == "nosdcard",
                                 "nosdcard" in profile.features)


    def test_soc_is_distinct_from_boot_platform(self):
        low = {"m3s", "m6", "m6t", "u10"}
        high = {"l681", "m681"}
        self.assertEqual(set(select_boards("mt6755")), low | high)
        self.assertEqual(set(select_boards(soc="mt6750")), low)
        self.assertEqual(set(select_boards("mt6755", "mt6755")), high)
        self.assertNotIn("m5note", select_boards())
        with self.assertRaises(ValueError):
            select_boards("mt6735", "mt6750")
        for board in low | high:
            with self.subTest(board=board):
                values = evaluate(ROOT, board)
                props = values["PRODUCT_VENDOR_PROPERTIES"].split()
                for key, value in (("ro.vendor.remeizu.device", board),
                                   ("ro.vendor.remeizu.soc", BOARDS[board][1]),
                                   ("ro.sf.lcd_density", values["TARGET_SCREEN_DENSITY"])):
                    self.assertEqual([x for x in props if x.startswith(key + "=")], [key + "=" + value])
                self.assertEqual(values["PRODUCT_AAPT_PREF_CONFIG"],
                                 "xhdpi" if board in low else "xxhdpi")


    @patch("families.MAKE", "TARGET_COPY_OUT_RAMDISK := ramdisk\n" + MAKE)
    def test_init_config_paths(self):
        for board in BOARDS:
            with self.subTest(board=board):
                v = evaluate(ROOT, board)
                suffixes = [arg for arg in v["BOARD_KERNEL_CMDLINE"].split()
                            if arg.startswith("androidboot.fstab_suffix=")]
                self.assertEqual(suffixes, ["androidboot.fstab_suffix=remeizu"])
                copies = v["PRODUCT_COPY_FILES"].split()
                for dst in ("ramdisk/fstab.remeizu", "vendor/etc/fstab.remeizu"):
                    self.assertIn("device/meizu/common/fstab.remeizu:" + dst, copies)
                rules = [entry for entry in copies if entry.endswith("/ueventd.rc")]
                self.assertEqual(rules, ["device/meizu/common/ueventd.remeizu.rc:vendor/etc/ueventd.rc"])

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for board in (*BOARDS, "common"):
            (self.root / board).symlink_to(ROOT / board, target_is_directory=True)
        self.kernels = self.root / "prebuilt-kernel"
        self.kernels.mkdir()

    def test_product_defaults_and_display_bucket(self):
        for board in BOARDS:
            with self.subTest(board=board):
                values = evaluate(ROOT, board)
                self.assertEqual(values["PRODUCT_MANUFACTURER"], "Meizu")
                self.assertEqual(values["PRODUCT_BRAND"], "Meizu")
                self.assertEqual(values["PRODUCT_GMS_CLIENTID_BASE"], "android-meizu")
                self.assertEqual(values["PRODUCT_AAPT_CONFIG"], "normal")
                bucket = {"320": "xhdpi", "480": "xxhdpi"}[values["TARGET_SCREEN_DENSITY"]]
                self.assertEqual(values["PRODUCT_AAPT_PREF_CONFIG"], bucket)

    def test_sibling_device_trees_are_not_interchangeable(self):
        for board, sibling in (("m681", "l681"), ("m3s", "u10"), ("m6", "m6t"),
                               ("m2note", "m5s")):
            with self.subTest(board=board):
                image = ROOT / "prebuilt-kernel" / ("Image.gz-dtb-" + board)
                _, dtb = split_image(image.read_bytes())
                check_dtb(board, dtb)
                with self.assertRaisesRegex(ValueError, "incompatible DTB"):
                    check_dtb(sibling, dtb)

    def test_legacy_load_addresses(self):
        for board, (family, _) in BOARDS.items():
            with self.subTest(board=board):
                values = evaluate(ROOT, board)
                base = int(values["BOARD_KERNEL_BASE"], 0)
                offsets = dict(zip(*[iter(values["BOARD_MKBOOTIMG_ARGS"].split())] * 2))
                expected = {
                    "kernel": 0x40080000, "second": 0x40f00000,
                    "ramdisk": 0x44000000 if family == "mt6735" else 0x45000000,
                    "tags": 0x4e000000 if family == "mt6735" else 0x44000000,
                }
                for name, addr in expected.items():
                    self.assertEqual(base + int(offsets[f"--{name}_offset"], 0), addr)

    def test_partition_names(self):
        entries = [line.split() for line in (ROOT / "common/fstab.remeizu").read_text().splitlines()
                   if line.strip() and not line.startswith("#")]
        table = {row[1]: row for row in entries}
        self.assertEqual(len(table), len(entries))
        self.assertEqual(table["/vendor"][0], "/dev/block/by-name/custom")
        self.assertEqual(table["/misc"][0], "/dev/block/by-name/para")
        first_stage = {row[1]: row[0] for row in entries if "first_stage_mount" in row[4].split(",")}
        self.assertEqual(first_stage, {"/system": "/dev/block/by-name/system",
                                       "/vendor": "/dev/block/by-name/custom"})
        self.assertNotIn("formattable", table["/data"][4])

    def emmc_node(self, board):
        kernel = ROOT / "prebuilt-kernel" / ("Image.gz-dtb-" + board)
        dtb = self.root / (board + ".dtb")
        dtb.write_bytes(split_image(kernel.read_bytes())[1])
        node = "/mmc@11230000"
        if node[1:] not in fdt("-l", dtb, "/"):
            self.assertIn("simple-bus", fdt(dtb, "/soc", "compatible"))
            self.assertEqual(fdt("-t", "x", dtb, "/soc", "ranges"), [])
            self.assertNotIn("reg", fdt("-p", dtb, "/soc"))
            node = "/soc" + node
        return dtb, node

    def test_boot_device_matches_embedded_emmc(self):
        # Linux names the platform device <translated reg>.<node name>.
        # Android retains its parents below /devices/platform/.
        for board in BOARDS:
            with self.subTest(board=board):
                v = evaluate(ROOT, board)
                dtb, node = self.emmc_node(board)
                self.assertEqual(fdt(dtb, node, "status"), ["okay"])
                props = fdt("-p", dtb, node)
                self.assertIn("non-removable", props)
                self.assertNotIn("mask", props)
                self.assertEqual(fdt("-t", "x", dtb, node, "reg")[:2], ["0", "11230000"])
                device = node[1:].replace("mmc@11230000", "11230000.mmc")
                selectors = [arg for arg in v["BOARD_KERNEL_CMDLINE"].split()
                             if arg.partition("=")[0] in ("androidboot.boot_devices",
                                                          "androidboot.boot_device",
                                                          "androidboot.boot_part_uuid")]
                self.assertEqual(selectors, ["androidboot.boot_devices=" + device])

    def test_emmc_pinctrl(self):
        # mtk-sd requires both states before mmc_add_host(). Resolve their
        # phandles, since empty groups cannot set up the MSDC0 pinmux.
        pins = {"mt6735": range(172, 184), "mt6755": range(178, 189),
                "mt6797": range(114, 126)}
        for board, (family, _) in BOARDS.items():
            with self.subTest(board=board):
                dtb, node = self.emmc_node(board)
                self.assertIn("pinctrl-names", fdt("-p", dtb, node))
                states = fdt(dtb, node, "pinctrl-names")
                bus = node.rpartition("/")[0]
                pio = bus + ("/pin-controller@10211000" if family == "mt6735"
                             else "/pinctrl@10005000")
                groups = [pio + "/" + name for name in fdt("-l", dtb, pio)]
                refs = [arg for path in groups for arg in (path, "phandle")]
                handles = fdt("-t", "x", "-d", "0", dtb, *refs)
                by_handle = dict(zip(handles, groups))
                for state in ("default", "state_uhs"):
                    self.assertIn(state, states)
                    key = "pinctrl-" + str(states.index(state))
                    handles = fdt("-t", "x", dtb, node, key)
                    self.assertTrue(handles)
                    mux = []
                    for handle in handles:
                        self.assertNotIn(handle, ("0", "ffffffff"))
                        self.assertIn(handle, by_handle)
                        group = by_handle[handle]
                        for name in fdt("-l", dtb, group):
                            mux.extend(fdt("-t", "x", dtb, group + "/" + name, "pinmux"))
                    self.assertCountEqual([int(x, 16) for x in mux],
                                          [(pin << 8) | 1 for pin in pins[family]], state)

    def test_partition_limits(self):
        # Stock recovery and system capacities in MiB. A smaller product
        # budget is intentional on the M5c. MX6 has a separate resized layout.
        limits = {
            "m2note": (20, 1536), "m5c": (32, 2560), "m5s": (32, 1792),
            "m3s": (21, 2560), "m6": (32, 2560), "m6t": (64, 4096),
            "u10": (30, 2560), "m681": (16, 2560), "l681": (16, 2560),
            "m95": (30, 2560),
        }
        self.assertEqual(set(limits), set(BOARDS))
        for board, (recovery, system) in limits.items():
            with self.subTest(board=board):
                values = evaluate(ROOT, board)
                for part, limit in (("BOOT", 16), ("VENDOR", 512),
                                    ("RECOVERY", recovery), ("SYSTEM", system)):
                    size = int(values[f"BOARD_{part}IMAGE_PARTITION_SIZE"])
                    self.assertGreater(size, 0)
                    self.assertLessEqual(size, limit * 1024**2)
                    self.assertEqual(size % 4096, 0)
                if board == "m95":
                    self.assertNotIn("BOARD_USERDATAIMAGE_PARTITION_SIZE", values)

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
                ("m6", "0x00e88000", "33554432", "1280"),
                ("m6t", "0x00e88000", "67108864", "1440")]:
            v = evaluate(ROOT, board)
            self.assertEqual(v["BOARD_SECOND_OFFSET"], second)
            self.assertEqual(v["BOARD_RECOVERYIMAGE_PARTITION_SIZE"], recovery)
            self.assertEqual(v["TARGET_SCREEN_HEIGHT"], height)


if __name__ == "__main__":
    unittest.main()
