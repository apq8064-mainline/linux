#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Opt-in GStreamer VIDC decoding compared with software NV12 output."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=Path("/tmp/vidc-gst-decoded.nv12"))
    parser.add_argument("--result", type=Path)
    parser.add_argument("--timeout", type=int, default=30)
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    if args.output.resolve() in (args.input.resolve(), args.reference.resolve()):
        parser.error("--output must differ from the input and reference")
    reference = args.reference.read_bytes()

    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
    description = (
        "filesrc name=source ! h264parse ! "
        "video/x-h264,stream-format=byte-stream,alignment=au ! "
        "v4l2h264dec name=decoder output-io-mode=mmap capture-io-mode=mmap ! "
        "video/x-raw,format=NV12 ! filesink name=sink sync=false")
    print(Gst.version_string(), description, file=sys.stderr, flush=True)
    pipeline = Gst.parse_launch(description)
    pipeline.get_by_name("source").set_property("location", str(args.input))
    pipeline.get_by_name("sink").set_property("location", str(args.output))
    result = dict(status="running", gstreamer=Gst.version_string())
    start = time.monotonic()
    try:
        try:
            if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError("Decoder pipeline refused PLAYING")
            message = pipeline.get_bus().timed_pop_filtered(
                args.timeout * Gst.SECOND, Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if message is None:
                raise RuntimeError("Timed out waiting for decoder pipeline EOS")
            if message.type == Gst.MessageType.ERROR:
                error, details = message.parse_error()
                raise RuntimeError(f"{message.src.get_path_string()}: {error}; {details}")
        finally:
            pipeline.set_state(Gst.State.NULL)
            if pipeline.get_state(5 * Gst.SECOND)[1] != Gst.State.NULL:
                raise RuntimeError("Decoder pipeline did not reach NULL")
        actual = args.output.read_bytes()
        result.update(bytes=len(actual), expected_bytes=len(reference),
                      sha256=hashlib.sha256(actual).hexdigest())
        if actual != reference:
            raise RuntimeError("GStreamer output differs from software-decoded NV12")
        result.update(status="pass", elapsed=time.monotonic() - start)
        print(json.dumps(result), file=sys.stderr, flush=True)
    except Exception as exc:
        result.update(status="failed", error=str(exc))
        raise
    finally:
        if args.result:
            args.result.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"FAIL: {error}", file=sys.stderr, flush=True)
        sys.exit(1)
