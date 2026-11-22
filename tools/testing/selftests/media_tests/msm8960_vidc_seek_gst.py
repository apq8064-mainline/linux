#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare fixed-format MP4 decoding before and after flushing seeks to zero.

Use v4l2h264dec with CPU MMAP queues and a fakesink, without display/GPU
elements. Compare each decoded NV12 picture and constant-rate PTS against
a software reference; keep memory bounded to individual pictures.
"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="video-only H.264 MP4")
    parser.add_argument("--reference", type=Path, required=True, help="software-decoded NV12")
    parser.add_argument("--width", type=int, default=1280, help="visible width")
    parser.add_argument("--height", type=int, default=720, help="visible height")
    parser.add_argument("--fps", type=int, choices=(15, 24, 25, 30), default=30)
    parser.add_argument("--capture-io-mode", choices=("mmap", "dmabuf"), default="mmap",
                        help="CAPTURE buffer mode; dmabuf checks the exported buffers")
    parser.add_argument("--passes", type=int, choices=(1, 2, 3), default=2)
    parser.add_argument("--timeout", type=int, default=30, help="timeout per pass")
    parser.add_argument("--result", type=Path)
    args = parser.parse_args()
    if not (128 <= args.width <= 1920 and 128 <= args.height <= 1088 and
            args.width % 2 == 0 and args.height % 2 == 0):
        parser.error("Unsupported test geometry")
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    size = args.width * args.height * 3 // 2
    reference_size = args.reference.stat().st_size
    if not reference_size or reference_size % size:
        parser.error("Reference size must contain complete NV12 pictures")
    frame_count = reference_size // size

    import gi
    gi.require_version("Gst", "1.0")
    gi.require_version("GstVideo", "1.0")
    from gi.repository import Gst, GstVideo
    Gst.init(None)
    description = (
        "filesrc name=source ! qtdemux ! h264parse ! "
        "video/x-h264,stream-format=byte-stream,alignment=au ! "
        f"v4l2h264dec name=decoder output-io-mode=mmap capture-io-mode={args.capture_io_mode} ! "
        "video/x-raw,format=NV12 ! fakesink name=sink sync=false signal-handoffs=true")
    print(Gst.version_string(), description, file=sys.stderr, flush=True)
    pipeline = Gst.parse_launch(description)
    pipeline.get_by_name("source").set_property("location", str(args.input))
    current = {}
    result = dict(status="running", passes=[])

    with args.reference.open("rb") as reference:
        def reset():
            current.clear()
            current.update(frames=0, bytes=0, errors=[], packets=[], segments=[], timestamps=[],
                           segment=None, digest=hashlib.sha256())
            reference.seek(0)

        def error(message):
            if len(current["errors"]) < 8:
                current["errors"].append(message)

        def handoff(sink, buffer, pad):
            try:
                raw = buffer.extract_dup(0, buffer.get_size())
                index = current["frames"]
                # Gather the visible rectangle plane by plane. GStreamer copies cropped
                # pictures into the caps layout (default stride, zero padding), unless
                # the buffer carries its own video meta.
                meta = GstVideo.buffer_get_video_meta(buffer)
                if meta:
                    strides, offsets = meta.stride, meta.offset
                else:
                    info = GstVideo.VideoInfo.new_from_caps(pad.get_current_caps())
                    strides, offsets = info.stride, info.offset
                if len(raw) < offsets[1] + strides[1] * (args.height // 2):
                    error(f"Picture {index} is too short: {len(raw)} bytes")
                    raw = b""
                elif strides[0] != args.width or offsets[1] != args.width * args.height:
                    raw = b"".join(
                        [raw[y * strides[0]:y * strides[0] + args.width]
                         for y in range(args.height)] +
                        [raw[offsets[1] + y * strides[1]:offsets[1] + y * strides[1] + args.width]
                         for y in range(args.height // 2)])
                elif len(raw) > size:
                    if any(raw[size:]):
                        error(f"Picture {index} has non-zero data after the visible picture")
                    raw = raw[:size]
                if raw != reference.read(size):
                    error(f"Picture {index} differs from software decoding; bytes={len(raw)}")
                segment = current["segment"]
                if segment is None or segment.format != Gst.Format.TIME:
                    error(f"Picture {index} has no TIME segment")
                else:
                    pts = segment.to_stream_time(Gst.Format.TIME, buffer.pts)
                    if abs(pts - index * Gst.SECOND // args.fps) > 1:
                        error(f"Picture {index} has unexpected stream PTS {pts}")
                    if len(current["timestamps"]) < 3:
                        current["timestamps"].append(dict(raw=buffer.pts, stream=pts))
                current["digest"].update(raw)
                current["bytes"] += len(raw)
                current["frames"] += 1
            except Exception as exc:
                error(str(exc))

        def inspect_packet(pad, info):
            # Retain the first two input packets to diagnose missing seek headers.
            if len(current["packets"]) < 2:
                buffer = info.get_buffer()
                raw = buffer.extract_dup(0, buffer.get_size())
                types = [raw[m.end()] & 31
                         for m in re.finditer(b"\x00\x00\x00\x01|\x00\x00\x01", raw)
                         if m.end() < len(raw)]
                current["packets"].append(dict(bytes=len(raw), nals=types,
                                               pts=buffer.pts, dts=buffer.dts))
            return Gst.PadProbeReturn.OK

        def inspect_segment(pad, info):
            event = info.get_event()
            if event.type == Gst.EventType.SEGMENT:
                segment = event.parse_segment().copy()
                current["segment"] = segment
                if len(current["segments"]) < 8:
                    current["segments"].append(dict(start=segment.start, time=segment.time,
                                                    base=segment.base, stop=segment.stop))
            return Gst.PadProbeReturn.OK

        pipeline.get_by_name("sink").connect("handoff", handoff)
        pipeline.get_by_name("sink").get_static_pad("sink").add_probe(
            Gst.PadProbeType.EVENT_DOWNSTREAM, inspect_segment)
        pipeline.get_by_name("decoder").get_static_pad("sink").add_probe(
            Gst.PadProbeType.BUFFER, inspect_packet)
        try:
            reset()
            try:
                if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                    raise RuntimeError("MP4 decoder pipeline refused PLAYING")
                for phase in range(args.passes):
                    start = time.monotonic()
                    if phase:
                        # EOS arrives after the last synchronous handoff; reset before seeking.
                        reset()
                        flags = Gst.SeekFlags.FLUSH | Gst.SeekFlags.KEY_UNIT
                        if not pipeline.seek_simple(Gst.Format.TIME, flags, 0):
                            raise RuntimeError("Pipeline rejected seek to zero")
                    message = pipeline.get_bus().timed_pop_filtered(
                        args.timeout * Gst.SECOND, Gst.MessageType.ERROR | Gst.MessageType.EOS)
                    if message is None:
                        raise RuntimeError(f"Timed out waiting for pass {phase} EOS")
                    if message.type == Gst.MessageType.ERROR:
                        problem, details = message.parse_error()
                        raise RuntimeError(f"{message.src.get_path_string()}: {problem}; {details}")
                    record = dict(phase=phase, frames=current["frames"], bytes=current["bytes"],
                                  sha256=current["digest"].hexdigest(),
                                  errors=current["errors"], packets=current["packets"],
                                  segments=current["segments"], timestamps=current["timestamps"],
                                  elapsed=time.monotonic() - start)
                    result["passes"].append(record)
                    print(json.dumps(record), file=sys.stderr, flush=True)
                    if current["frames"] != frame_count or current["errors"]:
                        raise RuntimeError(f"Pass {phase} lost pictures or failed comparison")
                result["status"] = "pass"
            finally:
                pipeline.set_state(Gst.State.NULL)
                if pipeline.get_state(5 * Gst.SECOND)[1] != Gst.State.NULL:
                    raise RuntimeError("Decoder pipeline did not reach NULL")
        except Exception as exc:
            result.update(status="failed", error=str(exc), pending_packets=current["packets"])
            raise
        finally:
            if args.result:
                args.result.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"FAIL: {exc}", file=sys.stderr, flush=True)
        sys.exit(1)
