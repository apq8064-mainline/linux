#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare bounded VIDC tiled output with software NV12.

Support the discrete small, SD and 720p targets, using 64x32
tiles with alternating Z/flipped-Z groups. Neutral references cannot
establish U/V order; software tile controls do not validate hardware.
"""

import argparse
import hashlib
import json
from pathlib import Path
import sys


HEIGHT = 128


def tile_index(x, y, cols, rows):
    if rows % 2 and y == rows - 1:
        return y * cols + x
    group = x // 2
    row = (y % 2) ^ (group % 2)
    return (y // 2) * cols * 2 + group * 4 + row * 2 + x % 2


def plane_size(width, height):
    return (((width + 127) // 128 * 128) * ((height + 31) // 32 * 32) + 8191) // 8192 * 8192


def detile_frame(raw, width, height=HEIGHT):
    output = bytearray()
    cols = (width + 127) // 128 * 2
    for start, lines in ((0, height), (plane_size(width, height), height // 2)):
        plane = bytearray(width * lines)
        rows = (lines + 31) // 32
        for tile_y in range(rows):
            for tile_x in range((width + 63) // 64):
                tile = tile_index(tile_x, tile_y, cols, rows)
                for row in range(min(32, lines - tile_y * 32)):
                    source = start + tile * 2048 + row * 64
                    dest = (tile_y * 32 + row) * width + tile_x * 64
                    count = min(64, width - tile_x * 64)
                    plane[dest:dest + count] = raw[source:source + count]
        output.extend(plane)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tiled', type=Path, required=True)
    parser.add_argument('--reference', type=Path, required=True,
                        help='software-decoded linear NV12, in decode order')
    parser.add_argument('--frames', type=int, choices=(1, 4, 32), default=1)
    parser.add_argument('--width', type=int, choices=(128, 256, 320, 352, 640, 1280), default=128)
    parser.add_argument('--height', type=int, choices=(128, 240, 288, 480, 720), default=128)
    parser.add_argument('--output', type=Path, help='save detiled linear NV12')
    parser.add_argument('--result', type=Path, help='save comparison JSON')
    args = parser.parse_args()
    if (args.width, args.height) not in ((128, 128), (256, 128), (320, 240),
                                       (352, 288), (640, 480), (1280, 720)):
        parser.error('Unsupported test geometry')
    raw = args.tiled.read_bytes()
    reference = args.reference.read_bytes()
    luma_size = args.width * args.height
    frame_size = luma_size * 3 // 2
    tiled_size = plane_size(args.width, args.height) + plane_size(args.width, args.height // 2)
    expected = args.frames * frame_size
    if len(raw) != args.frames * tiled_size or len(reference) != expected:
        raise ValueError(f'Expected tiled={args.frames * tiled_size}, linear={expected}; '
                         f'tiled={len(raw)}, reference={len(reference)}')

    decoded = bytearray()
    records = []
    for index in range(args.frames):
        start = index * tiled_size
        frame = detile_frame(raw[start:start + tiled_size], args.width, args.height)
        gold = reference[index * frame_size:(index + 1) * frame_size]
        mismatches = [pos for pos, (a, b) in enumerate(zip(frame, gold)) if a != b]
        records.append(dict(index=index, mismatches=len(mismatches),
                            luma_mismatches=sum(pos < luma_size for pos in mismatches),
                            chroma_mismatches=sum(pos >= luma_size for pos in mismatches),
                            first_mismatch=mismatches[0] if mismatches else None,
                            sha256=hashlib.sha256(frame).hexdigest()))
        decoded.extend(frame)

    passed = all(record['mismatches'] == 0 for record in records)
    result = dict(status='pass' if passed else 'failed', width=args.width, height=args.height,
                  frames=records, bytes=len(decoded),
                  tiled_sha256=hashlib.sha256(raw).hexdigest(),
                  detiled_sha256=hashlib.sha256(decoded).hexdigest(),
                  reference_sha256=hashlib.sha256(reference).hexdigest())
    if args.output:
        args.output.write_bytes(decoded)
    if args.result:
        args.result.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2), file=sys.stderr)
    return 0 if passed else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError) as error:
        print(f'FAIL: {error}', file=sys.stderr)
        sys.exit(1)
