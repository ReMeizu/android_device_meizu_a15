#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check boot headers and partition budgets offline. Never flash the probes."""
import argparse
from pathlib import Path
import shlex
import struct
import subprocess
import sys
import tempfile
from typing import NamedTuple

from families import BOARDS, ROOT, check_board, evaluate, hardware_profile


def image_size(path):
    """Count expanded Android sparse v1 blocks without writing a raw image."""
    length = path.stat().st_size
    with path.open("rb") as stream:
        header = stream.read(28)
        if header[:4] != b"\x3a\xff\x26\xed":
            return length
        if len(header) != 28:
            raise ValueError(f"{path}: truncated sparse header")
        _, major, minor, h, c, block, blocks, chunks, _ = struct.unpack("<I4H4I", header)
        if (major, minor, h, c) != (1, 0, 28, 12) or not block or block % 4:
            raise ValueError(f"{path}: unsupported sparse header")
        count = 0
        for _ in range(chunks):
            raw = stream.read(c)
            if len(raw) != c:
                raise ValueError(f"{path}: truncated chunk")
            kind, _, n, total = struct.unpack("<HHII", raw)
            size = {0xcac1: n * block, 0xcac2: 4, 0xcac3: 0, 0xcac4: 4}.get(kind)
            if size is None or total != c + size or (kind == 0xcac4 and n):
                raise ValueError(f"{path}: invalid sparse chunk")
            count += n
            stream.seek(size, 1)
        if count != blocks or stream.tell() != length:
            raise ValueError(f"{path}: inconsistent sparse extent")
        return count * block


class BootImage(NamedTuple):
    kernel: bytes
    ramdisk_size: int
    cmdline: str


def parse_boot(board, data, cmdline, *, expected_kernel=None, probe_size=None, draft=None):
    """Validate the legacy boot or recovery header before exposing the kernel."""
    if len(data) < 2048 or data[:8] != b"ANDROID!":
        raise ValueError(f"{board}: missing ANDROID! boot header")
    k, ka, rd, ra, sec, sa, ta, page, version = struct.unpack_from("<9I", data, 8)
    low = hardware_profile(board, draft=draft)[0] == "mt6735"
    expected = (0x40080000, 0x44000000 if low else 0x45000000,
                0x4e000000 if low else 0x44000000, 2048, 0)
    if (ka, ra, ta, page, version) != expected:
        raise ValueError(f"{board}: boot header addresses/page mismatch")
    if sa not in ((0x40f00000,) if sec else (0, 0x40f00000)):
        raise ValueError(f"{board}: invalid second_addr {hex(sa)}")
    if probe_size is not None and (sec, rd) != (probe_size, probe_size):
        raise ValueError(f"{board}: incorrect probe sizes")
    needed = page + sum((n + page - 1) // page * page for n in (k, rd, sec))
    if not k or not rd or needed > len(data):
        raise ValueError(f"{board}: truncated boot image or empty kernel/ramdisk")
    kernel = data[page:page+k]
    if expected_kernel is not None and kernel != expected_kernel:
        raise ValueError(f"{board}: wrong kernel/DTB")
    actual = (data[64:576] + data[608:1632]).split(b"\0", 1)[0].decode()
    args = actual.split()
    for arg in cmdline.split():
        key = arg.split("=", 1)[0]
        if [x for x in args if x.split("=", 1)[0] == key] != [arg]:
            raise ValueError(f"{board}: boot cmdline missing or conflicting {arg!r}")
    return BootImage(kernel, rd, actual)


def verify_boot(board, data, kernel, cmdline, probe_size=None):
    parse_boot(board, data, cmdline, expected_kernel=kernel, probe_size=probe_size)


def check_product(board, product):
    _, core, dtb = check_board(ROOT, board)
    v = evaluate(ROOT, board)
    for part in ("boot", "recovery", "system", "vendor"):
        path = product / (part + ".img")
        limit = int(v[f"BOARD_{part.upper()}IMAGE_PARTITION_SIZE"])
        boot = part in ("boot", "recovery")
        size = path.stat().st_size if boot else image_size(path)
        if not 0 < size <= limit:
            raise ValueError(f"{board}: {part} expanded size {size} outside (0, {limit}]")
        if boot:
            verify_boot(board, path.read_bytes(), core + dtb, v["BOARD_KERNEL_CMDLINE"])
        print(board, part, size, "/", limit, "bytes")


def probe_board(root, board, mkbootimg, scratch=None, *, draft=None):
    """Pack a disposable image and check the same geometry used for product builds."""
    row, core, dtb = check_board(root, board, draft=draft)
    if core is None or dtb is None:
        return None
    v = evaluate(root, board)
    kernel = root / Path(v["TARGET_PREBUILT_KERNEL"]).relative_to("device/meizu")
    with tempfile.TemporaryDirectory(dir=scratch) as out:
        sentinel = Path(out) / "address-probe"
        sentinel.write_bytes(b"header test only\n")
        image = Path(out) / "probe.img"
        subprocess.run([sys.executable, "-B", mkbootimg, "--header_version", "0",
                        "--kernel", kernel, "--ramdisk", sentinel, "--second", sentinel,
                        "--base", v["BOARD_KERNEL_BASE"],
                        "--pagesize", v["BOARD_KERNEL_PAGESIZE"],
                        "--cmdline", v["BOARD_KERNEL_CMDLINE"],
                        *shlex.split(v["BOARD_MKBOOTIMG_ARGS"]), "--output", image],
                       check=True)
        size = image.stat().st_size
        if size > min(int(v[f"BOARD_{part}IMAGE_PARTITION_SIZE"]) for part in ("BOOT", "RECOVERY")):
            raise ValueError(f"{board}: probe exceeds boot or recovery budget")
        parse_boot(board, image.read_bytes(), v["BOARD_KERNEL_CMDLINE"],
                   expected_kernel=core + dtb, probe_size=sentinel.stat().st_size, draft=draft)
        return dict(row, header_probe_bytes=size)


def probes(mkbootimg, scratch):
    for board in BOARDS:
        if probe_board(ROOT, board, mkbootimg, scratch) is None:
            print(board, "skipped (bringup board pending prebuilt kernel)")
        else:
            print(board, "header probe and kernel+DTB OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--mkbootimg", type=Path, help="mkbootimg.py for disposable probes")
    mode.add_argument("--product-out", type=Path, help="directory with four built images")
    parser.add_argument("--board", choices=sorted(BOARDS))
    parser.add_argument("--scratch", type=Path)
    a = parser.parse_args()
    if bool(a.product_out) != bool(a.board):
        parser.error("--board and --product-out must be supplied together")
    try:
        if a.product_out:
            check_product(a.board, a.product_out)
        else:
            probes(a.mkbootimg, a.scratch)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
