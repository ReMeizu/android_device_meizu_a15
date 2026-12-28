#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check the local Meizu products and the board IDs in their appended DTBs."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import zlib
from typing import NamedTuple

ROOT = Path(__file__).resolve().parents[1]

class Profile(NamedTuple):
    platform: str
    soc: str
    width: int
    height: int
    density: int
    rotation: int
    emmc: str
    features: frozenset


def read_profiles(path):
    """Read the literal Make assignments without executing build code."""
    profiles = {}
    allowed = {"fingerprint", "gyro", "nfc", "nosdcard", "small_heap"}
    for number, line in enumerate(path.read_text().splitlines(), 1):
        line = line.partition("#")[0].strip()
        if not line:
            continue
        match = re.fullmatch(r"REMEIZU_PROFILE_([a-z0-9_]+)\s*:=\s*(.+)", line)
        if not match or len(match[2].split()) < 7:
            raise ValueError(f"{path}:{number}: expected a literal board profile")
        board = match[1]
        if board in profiles:
            raise ValueError(f"{path}:{number}: duplicate board {board}")
        platform, soc, width, height, density, rotation, emmc, *flags = match[2].split()
        if (not re.fullmatch(r"mt[0-9]{4}", platform)
                or not re.fullmatch(r"mt[0-9]{4}[a-z]*", soc)
                or not all(re.fullmatch(r"[1-9][0-9]{2,3}", n) for n in (width, height))
                or density not in {"320", "480"} or rotation not in {"0", "180"}
                or emmc not in {"11230000.mmc", "soc/11230000.mmc"}
                or set(flags) - allowed or len(set(flags)) != len(flags)):
            raise ValueError(f"{path}:{number}: invalid profile for {board}")
        profiles[board] = Profile(platform, soc, int(width), int(height), int(density),
                                  int(rotation), emmc, frozenset(flags))
    if not profiles:
        raise ValueError(f"{path}: empty board catalog")
    return profiles


PROFILES = read_profiles(ROOT / "common/boards.mk")
BOARDS = {board: (p.platform, p.soc) for board, p in PROFILES.items()}
PLATFORMS = {}
for _board, (_platform, _soc) in BOARDS.items():
    _chips = PLATFORMS.setdefault(_platform, {})
    _chips[_soc] = (*_chips.get(_soc, ()), _board)

# Only expand the project's own files. Do not resolve external Android products.
MAKE = """
SRC_TARGET_DIR := build/target
LOCAL_DIR := device/meizu/$(TARGET_DEVICE)
inherit-product = $(eval INHERIT_ORDER += $(1))
include $(LOCAL_DIR)/AndroidProducts.mk
include $(PRODUCT_MAKEFILES)
include $(LOCAL_DIR)/device.mk
include device/meizu/common/device-common.mk
include $(LOCAL_DIR)/BoardConfig.mk
$(foreach v,$(sort $(.VARIABLES)),$(if $(filter file,$(origin $(v))),$(if $(filter BOARD_% TARGET_% PRODUCT_% WITH_% COMMON_% DEVICE_% AB_% USE_% WPA_% INHERIT_ORDER,$(v)),$(info $(v)=$($(v))))))
all: ; @:
"""


def evaluate(root, board):
    with tempfile.TemporaryDirectory() as work:
        device = Path(work) / "device"
        device.mkdir()
        (device / "meizu").symlink_to(root.resolve(), target_is_directory=True)
        result = subprocess.run(
            ["make", "-rR", "--no-print-directory", "-f", "-", f"TARGET_DEVICE={board}"],
            cwd=work, input=MAKE, text=True, check=True, stdout=subprocess.PIPE,
            env={"PATH": os.environ["PATH"], "LC_ALL": "C"})
        return dict(line.split("=", 1) for line in result.stdout.splitlines())


def split_image(data):
    stream = zlib.decompressobj(31)
    stream.decompress(data, 128 * 1024 * 1024)
    if not stream.eof:
        raise ValueError("truncated or oversized kernel")
    dtb = stream.unused_data
    if len(dtb) < 40 or struct.unpack_from(">II", dtb) != (0xd00dfeed, len(dtb)):
        raise ValueError("expected a single appended DTB")
    return data[:-len(dtb)], dtb


def hardware_profile(board, *, draft=None):
    """Allow a known platform/SoC pair for an isolated, unlisted product."""
    if draft is None:
        return BOARDS[board]
    if board in BOARDS or not re.fullmatch(r"[a-z0-9_]+", board) or draft not in BOARDS.values():
        raise ValueError(f"{board}: invalid draft profile {draft!r}")
    return draft


def check_dtb(board, dtb, *, draft=None):
    """Match the exact board and its accepted silicon or platform identifier."""
    platform, soc = hardware_profile(board, draft=draft)
    with tempfile.TemporaryDirectory() as work:
        path = Path(work) / "board.dtb"
        path.write_bytes(dtb)
        names = subprocess.check_output(["fdtget", path, "/", "compatible"], text=True).split()
    alias = "mx6" if board == "m95" else board
    if names != [f"meizu,{alias}", f"mediatek,{soc}"]:
        raise ValueError(f"{board}: incompatible DTB {names}")
    return names


def check_board(root, board, *, draft=None):
    platform, soc = hardware_profile(board, draft=draft)
    v = evaluate(root, board)
    props = dict(x.split("=", 1) for x in v["PRODUCT_VENDOR_PROPERTIES"].split())
    kernel = f"prebuilt-kernel/Image.gz-dtb-{board}"
    expected = {
        "PRODUCT_DEVICE": board,
        "PRODUCT_NAME": f"lineage_{board}",
        "PRODUCT_MAKEFILES": f"device/meizu/{board}/lineage_{board}.mk",
        "TARGET_PREBUILT_KERNEL": f"device/meizu/{kernel}",
        "INHERIT_ORDER": " ".join(["build/target/product/core_64_bit_only.mk",
                                   "build/target/product/full_base_telephony.mk",
                                   "vendor/lineage/config/common_mini_phone.mk",
                                   f"device/meizu/{board}/device.mk",
                                   "device/meizu/common/device-common.mk"]),
    }
    for key, value in expected.items():
        if v[key] != value:
            raise ValueError(f"{board}: unexpected {key} {v[key]}")
    if draft is None:
        p = PROFILES[board]
        screen = tuple(int(v["TARGET_SCREEN_" + k]) for k in ("WIDTH", "HEIGHT", "DENSITY"))
        if screen != (p.width, p.height, p.density):
            raise ValueError(f"{board}: display geometry differs from the profile")
        devices = re.findall(r"\bandroidboot\.boot_devices=(\S+)", v["BOARD_KERNEL_CMDLINE"])
        if devices != [p.emmc]:
            raise ValueError(f"{board}: wrong eMMC controller {devices}")
        if (props.get("ro.sf.hwrotation", "0") != str(p.rotation)
                or props.get("ro.surface_flinger.primary_display_orientation", "ORIENTATION_0")
                != f"ORIENTATION_{p.rotation}"):
            raise ValueError(f"{board}: conflicting software rotation")
    for key, value in (("ro.vendor.remeizu.soc", soc), ("ro.vendor.remeizu.device", board),
                       ("ro.sf.lcd_density", v["TARGET_SCREEN_DENSITY"])):
        entries = [item for item in v["PRODUCT_VENDOR_PROPERTIES"].split() if item.startswith(key + "=")]
        if entries != [key + "=" + value]:
            raise ValueError(f"{board}: vendor properties do not match the board ({key})")
    if re.findall(r"\bandroidboot\.hardware=(\S+)", v["BOARD_KERNEL_CMDLINE"]) != [platform]:
        raise ValueError(f"{board}: unexpected boot platform")
    if v["BOARD_MKBOOTIMG_ARGS"].split() != [
            "--kernel_offset", v["BOARD_KERNEL_OFFSET"],
            "--ramdisk_offset", v["BOARD_RAMDISK_OFFSET"],
            "--second_offset", v["BOARD_SECOND_OFFSET"],
            "--tags_offset", v["BOARD_TAGS_OFFSET"]]:
        raise ValueError(f"{board}: incorrect boot offsets")
    choices = v["COMMON_LUNCH_CHOICES"].split()
    if choices != [f"lineage_{board}-bp1a-{mode}" for mode in ("userdebug", "eng")]:
        raise ValueError(f"{board}: unexpected lunch choices")

    image = (root / kernel).read_bytes()
    core, dtb = split_image(image)
    names = check_dtb(board, dtb, draft=draft)

    return {
        "board": board, "platform": platform, "soc": soc, "model": v["PRODUCT_MODEL"],
        "lunch": choices, "compatible": names, "image_sha256": sha256(image).hexdigest(),
        "core_sha256": sha256(core).hexdigest(), "dtb_sha256": sha256(dtb).hexdigest(),
    }, core, dtb


CHIPSETS = tuple(sorted({soc for _, soc in BOARDS.values()}))


def select_boards(platform=None, soc=None):
    """Match the boot platform and the silicon ID independently."""
    selected = [board for board, (bsp, chip) in BOARDS.items()
                if platform in (None, "all", bsp) and soc in (None, chip)]
    if not selected:
        raise ValueError(f"No products for boot platform {platform!r} and SoC {soc!r}")
    return selected


def inspect(root, platform=None, output=None, *, soc=None):
    discovered = {f.parent.name for f in root.glob("*/AndroidProducts.mk")}
    if discovered != set(BOARDS):
        raise ValueError(f"unmatched products: {sorted(discovered ^ set(BOARDS))}")
    rows, cores, dtbs = [], {}, {}
    for board in select_boards(platform, soc):
        row, core, dtb = check_board(root, board)
        rows.append(row)
        cores[row["core_sha256"]] = core
        dtbs[board] = dtb
    if output:
        output.mkdir()
        for digest, core in cores.items():
            (output / (digest + ".gz")).write_bytes(core)
        for row in rows:
            board = row["board"]
            dt = output / (board + ".dtb")
            dt.write_bytes(dtbs[board])
            gz = output / (row["core_sha256"] + ".gz")
            if sha256(gz.read_bytes() + dt.read_bytes()).hexdigest() != row["image_sha256"]:
                raise ValueError(f"{board}: reconstruction failed")
        (output / "boards.json").write_text(json.dumps(rows, indent=2) + "\n")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--family", choices=sorted(PLATFORMS), help="Android boot platform")
    parser.add_argument("--soc", choices=CHIPSETS, help="exact chip, e.g. mt6750 or mt6755")
    parser.add_argument("--split", type=Path, help="write shared cores and DTBs into a new directory")
    args = parser.parse_args()
    try:
        rows = inspect(ROOT, args.family, args.split, soc=args.soc)
    except (OSError, KeyError, ValueError, zlib.error, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
    print("BSP      SoC      Board    Kernel        Lunch")
    for r in rows:
        print(f"{r['platform']:8} {r['soc']:8} {r['board']:8} {r['core_sha256'][:12]}  {r['lunch'][0]}")
    print(f"{len(rows)} boards, {len(set(r['core_sha256'] for r in rows))} distinct compressed kernels")


if __name__ == "__main__":
    main()
