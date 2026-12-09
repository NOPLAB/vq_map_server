# SPDX-FileCopyrightText: 2026 nop <noplab90@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""Write a synthetic 3D room grid in PCD binary format (stdlib only)."""

import argparse
import struct
from pathlib import Path


def write_cloud(output: Path) -> None:
    # Use exactly representable 0.125 m steps so origin subtraction and
    # voxelization map the points back to the intended integer coordinates.
    width, depth, height = 384, 256, 48
    pack = struct.Struct("<fff").pack
    payload = bytearray()
    for z in range(height):
        for y in range(depth):
            for x in range(width):
                wall = (x % 48 == 0 and not 20 <= y % 32 < 28) or (
                    y % 32 == 0 and not 20 <= x % 48 < 28
                )
                pillar = (x % 48 - 12) ** 2 + (y % 32 - 12) ** 2 <= 4
                shell = x in (0, width - 1) or y in (0, depth - 1)
                if z in (0, height - 1) or shell or pillar or (wall and z < 30):
                    payload.extend(pack((x + 0.25) / 8, (y + 0.25) / 8, (z + 0.25) / 8))
    count = len(payload) // 12
    header = (
        "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n"
    )
    with output.open("xb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(payload)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write_cloud(args.output)


if __name__ == "__main__":
    main()
