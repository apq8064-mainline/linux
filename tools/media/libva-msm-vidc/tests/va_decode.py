#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare VIDC VA-API decode with software decode on the phone.

Pass H.264 clips, including a 1920x1080 clip coded as 1920x1088:
    ./va_decode.py 1080p.mp4 720p.mp4
Requires ffmpeg with VA-API support and the installed msm backend.
"""

import argparse
import os
import subprocess
import sys


def decode(path, render_node=None):
    command = ["ffmpeg", "-nostdin", "-v", "error"]
    if render_node:
        command += ["-hwaccel", "vaapi", "-hwaccel_device", render_node,
                    "-hwaccel_output_format", "vaapi"]
    command += ["-i", path, "-map", "0:v:0", "-an", "-sn"]
    if render_node:
        command += ["-vf", "hwdownload,format=nv12"]
    else:
        command += ["-vf", "format=nv12"]
    command += ["-fps_mode", "passthrough", "-f", "framemd5", "-"]
    environment = os.environ.copy()
    environment["LIBVA_DRIVER_NAME"] = "msm"
    result = subprocess.run(command, env=environment, check=True,
                            stdout=subprocess.PIPE, text=True, timeout=180)
    frames = []
    for line in result.stdout.splitlines():
        if line.startswith("#") or not line.strip():
            continue
        fields = line.split(",")
        # Compare byte counts and pixels, independent of timestamp rescaling.
        frames.append((int(fields[-2]), fields[-1].strip()))
    if not frames:
        raise RuntimeError(f"No decoded frames from {path}")
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", nargs="+")
    parser.add_argument("--render-node", default="/dev/dri/renderD128")
    args = parser.parse_args()
    for path in args.clips:
        reference = decode(path)
        hardware = decode(path, args.render_node)
        if hardware != reference:
            raise RuntimeError(f"VIDC output differs from software decode: {path}")
        print(f"PASS: {path}: {len(hardware)} frames", file=sys.stderr)


if __name__ == "__main__":
    main()
