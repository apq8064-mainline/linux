#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Opt-in bounded VIDC MMAP decoder test against software-decoded NV12.

Accept the single-slice I/P Annex-B fixtures.
Exercise initial SOURCE_CHANGE, recycled queues, delayed timestamps and
STOP/LAST/EOS, with split or combined SPS/PPS and first-picture input.
"""

import argparse
import ctypes as C
import errno
import glob
import hashlib
import json
import mmap
import os
from pathlib import Path
import re
import select
import sys
import time

import msm8960_vidc as api


EOS, SOURCE_CHANGE = 2, 5
DECODE_ORDER_CID = 0x00980900 + 0x1f00  # V4L2_CID_MSM8960_VIDC_DECODE_ORDER


class EventData(C.Union):
    _fields_ = [("data", C.c_ubyte * 64), ("alignment", C.c_uint64)]


class Event(C.Structure):
    _fields_ = [("type", api.U32), ("u", EventData), ("pending", api.U32),
                ("sequence", api.U32), ("timestamp", api.Timeval),
                ("id", api.U32), ("reserved", api.U32 * 8)]


class Subscription(C.Structure):
    _fields_ = [("type", api.U32), ("id", api.U32), ("flags", api.U32),
                ("reserved", api.U32 * 5)]


class DecoderData(C.Union):
    _fields_ = [("data", api.U32 * 16), ("pts", C.c_uint64)]


class DecoderCommand(C.Structure):
    _fields_ = [("cmd", api.U32), ("flags", api.U32), ("u", DecoderData)]


def check_abi():
    api.check_abi()
    api.require(C.sizeof(Event) == 136 and Event.u.offset == 8
                and Event.timestamp.offset == 80 and C.sizeof(Subscription) == 32
                and C.sizeof(DecoderCommand) == 72, "Unexpected decoder/event ABI")


def packets(data, split):
    starts = list(re.finditer(b"\x00\x00\x00\x01|\x00\x00\x01", data))
    api.require(starts and starts[0].start() == 0, "Expected Annex-B start code")
    headers, pictures, types = [], [], []
    for i, match in enumerate(starts):
        end = starts[i + 1].start() if i + 1 < len(starts) else len(data)
        api.require(match.end() < end, "Empty NAL")
        kind = data[match.end()] & 31
        nal = data[match.start():end]
        if kind in (7, 8) and not pictures:
            headers.append(nal)
            types.append(kind)
        elif kind in (1, 5):
            api.require((not pictures) == (kind == 5), "Expected one IDR then P NALs")
            pictures.append(nal)
        else:
            raise RuntimeError(f"Fixture parser does not support NAL type {kind}")
    api.require(types == [7, 8] and pictures, "Expected SPS/PPS followed by pictures")
    api.require(len(pictures) <= 32, "Test is bounded to 32 single-slice pictures")
    header = b"".join(headers)
    framed = [(picture, index) for index, picture in enumerate(pictures)]
    if split:
        framed.insert(0, (header, None))
    else:
        framed[0] = (header + framed[0][0], 0)
    api.require(b"".join(data for data, _ in framed) == data, "Packetization lost bytes")
    api.require(all(len(data) <= 512 * 1024 for data, _ in framed), "Oversized packet")
    return framed, len(pictures)


def open_decoder(path):
    for candidate in [path] if path else sorted(glob.glob("/dev/video*")):
        fd = os.open(candidate, os.O_RDWR | os.O_NONBLOCK)
        try:
            cap = api.ioctl(fd, 0, api.Capability(), direction=2)
            api.require(cap.driver == b"msm8960-vidc" and b"decoder" in cap.card.lower(),
                        "Device is not the VIDC decoder")
            api.require(cap.device_caps & 0x04008000 == 0x04008000,
                        "Missing single-planar mem2mem streaming")
        except (OSError, RuntimeError):
            os.close(fd)
            if path:
                raise
            continue
        print(f"Using {candidate}: {cap.card.decode()}", file=sys.stderr)
        return fd
    raise RuntimeError("No msm8960-vidc decoder node found")


def wait_event(fd, kind, timeout=10):
    poller = select.poll()
    poller.register(fd, select.POLLPRI | select.POLLERR)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            event = api.ioctl(fd, 89, Event(), direction=2)
        except OSError as exc:
            if exc.errno not in (errno.EAGAIN, errno.ENOENT):
                raise
            poller.poll(100)
            continue
        api.require(event.type == kind, f"Unexpected event {event.type}, wanted {kind}")
        return event
    raise RuntimeError(f"Timed out waiting for event {kind}")


def allocate(fd, kind, count, size):
    req = api.ioctl(fd, 8, api.RequestBuffers(count=count, type=kind, memory=api.MMAP))
    api.require(req.count >= count, "Not enough MMAP buffers")
    maps = []
    try:
        for index in range(count):
            buf = api.ioctl(fd, 9, api.Buffer(index=index, type=kind, memory=api.MMAP))
            api.require(buf.length >= size, "Short MMAP buffer")
            maps.append(mmap.mmap(fd, buf.length, flags=mmap.MAP_SHARED,
                                  prot=mmap.PROT_READ | mmap.PROT_WRITE,
                                  offset=buf.m.offset))
    except Exception:
        for mapping in maps:
            mapping.close()
        raise
    return maps


def decode(fd, args, framed, reference, records):
    maps = {api.OUTPUT: [], api.CAPTURE: []}
    streaming, frames = [], []
    pending, free = {}, [0, 1]
    next_packet, completed = 0, 0
    frame_size = args.width * args.height * 3 // 2
    # CAPTURE rows are padded to 64 bytes so GPU and display importers can map them.
    stride = (args.width + 63) // 64 * 64
    buffer_size = stride * args.height * 3 // 2

    def unpad(raw):
        if stride == args.width:
            return raw
        return b"".join(raw[y * stride:y * stride + args.width]
                        for y in range(args.height * 3 // 2))

    def queue_source(index):
        nonlocal next_packet
        data, frame = framed[next_packet]
        maps[api.OUTPUT][index][:len(data)] = data
        buf = api.Buffer(index=index, type=api.OUTPUT, memory=api.MMAP,
                         bytesused=len(data), field=1)
        if frame is not None:
            buf.timestamp.sec, buf.timestamp.usec = api.timestamp(frame)
        api.ioctl(fd, 15, buf)
        pending[index] = next_packet
        next_packet += 1

    try:
        for kind in (SOURCE_CHANGE, EOS):
            api.ioctl(fd, 90, Subscription(type=kind), direction=1)
        fmt = api.Format(type=api.OUTPUT)
        fmt.fmt.pix.width, fmt.fmt.pix.height = args.width, args.height
        fmt.fmt.pix.pixelformat = int.from_bytes(b"H264", "little")
        api.ioctl(fd, 5, fmt)
        api.require(fmt.fmt.pix.pixelformat == int.from_bytes(b"H264", "little")
                    and fmt.fmt.pix.sizeimage >= max(len(p) for p, _ in framed),
                    "Unexpected OUTPUT format")
        if args.decode_order:
            api.set_control(fd, DECODE_ORDER_CID, 1)
            api.require(api.get_control(fd, DECODE_ORDER_CID) == 1, "Decode-order control did not stick")
        maps[api.OUTPUT] = allocate(fd, api.OUTPUT, 2, fmt.fmt.pix.sizeimage)
        queue_source(free.pop(0))
        api.ioctl(fd, 18, api.U32(api.OUTPUT), direction=1)
        streaming.append(api.OUTPUT)
        if args.decode_order:
            try:
                api.set_control(fd, DECODE_ORDER_CID, 0)
            except OSError as exc:
                api.require(exc.errno == errno.EBUSY, f"Expected EBUSY, got {exc.errno}")
            else:
                raise RuntimeError("Decode-order control changed while streaming")
        event = wait_event(fd, SOURCE_CHANGE)
        api.require(int.from_bytes(bytes(event.u.data[:4]), "little") == 1,
                    "Missing resolution-change flag")
        print("SOURCE_CHANGE received", file=sys.stderr)
        if args.abort_after == 0:
            return frames
        fmt = api.ioctl(fd, 4, api.Format(type=api.CAPTURE))
        pix = fmt.fmt.pix
        api.require((pix.width, pix.height, pix.pixelformat, pix.bytesperline, pix.sizeimage)
                    == (args.width, args.height, int.from_bytes(b"NV12", "little"),
                        stride, buffer_size), "Unexpected parsed CAPTURE format")
        api.ioctl(fd, 5, fmt)
        maps[api.CAPTURE] = allocate(fd, api.CAPTURE, args.capture_buffers, buffer_size)
        for index in range(len(maps[api.CAPTURE])):
            api.queue_buffer(fd, api.CAPTURE, index)
        api.ioctl(fd, 18, api.U32(api.CAPTURE), direction=1)
        streaming.append(api.CAPTURE)

        poller = select.poll()
        poller.register(fd, select.POLLIN | select.POLLOUT | select.POLLPRI | select.POLLERR)
        deadline = time.monotonic() + 30
        stopped, last = False, False
        while not last or completed < len(framed):
            progressed = False
            while free and next_packet < len(framed):
                queue_source(free.pop(0))
                progressed = True
            if not stopped and next_packet == len(framed) and (
                    args.stop_while_queued or completed == len(framed)):
                api.ioctl(fd, 96, DecoderCommand(cmd=1))  # STOP
                stopped = True
                records.append(dict(event="stop", captured=len(frames), pending=len(pending)))
            for kind in (api.OUTPUT, api.CAPTURE):
                if kind == api.CAPTURE and last:
                    continue
                while True:
                    try:
                        buf = api.ioctl(fd, 17, api.Buffer(type=kind, memory=api.MMAP))
                    except OSError as exc:
                        if exc.errno == errno.EAGAIN:
                            break
                        raise
                    progressed = True
                    api.require(not buf.flags & api.ERROR, "Driver returned ERROR")
                    api.require(buf.index < len(maps[kind]), "Invalid buffer index")
                    if kind == api.OUTPUT:
                        api.require(buf.index in pending, "Duplicate source completion")
                        packet = pending.pop(buf.index)
                        api.require(buf.sequence == packet == completed,
                                    "Incorrect source completion sequence")
                        completed += 1
                        free.append(buf.index)
                        continue
                    api.require(buf.sequence == len(frames), "Incorrect capture sequence")
                    if buf.flags & api.LAST:
                        api.require(stopped and not buf.bytesused, "Expected empty LAST")
                        last = True
                        break
                    index = len(frames)
                    api.require(buf.bytesused == buffer_size, "Incorrect NV12 payload size")
                    api.require((buf.timestamp.sec, buf.timestamp.usec) == api.timestamp(index),
                                "Delayed display timestamp mismatch")
                    api.require(buf.flags & 0xe000 == api.TIMESTAMP_COPY,
                                "Missing TIMESTAMP_COPY")
                    api.require(buf.flags & 0x38 == (api.PFRAME if index else api.KEYFRAME),
                                "Incorrect I/P flags")
                    raw = unpad(maps[kind][buf.index][:buf.bytesused])
                    gold = reference[index * frame_size:(index + 1) * frame_size]
                    api.require(raw == gold, f"Picture {index} differs from software decoding")
                    frames.append(raw)
                    records.append(dict(frame=index, bytes=len(raw),
                                        sha256=hashlib.sha256(raw).hexdigest(),
                                        timestamp=[buf.timestamp.sec, buf.timestamp.usec]))
                    print(f"Picture {index}: exact NV12, timestamp copied", file=sys.stderr)
                    if args.abort_after is not None and len(frames) == args.abort_after:
                        return frames
                    api.queue_buffer(fd, api.CAPTURE, buf.index)
            api.require(time.monotonic() < deadline, "Timed out waiting for decode/drain")
            if not progressed:
                poller.poll(100)
        api.require(completed == len(framed), "Drain left source buffers pending")
        api.require(len(frames) * frame_size == len(reference), "Drain lost pictures")
        try:
            api.ioctl(fd, 17, api.Buffer(type=api.CAPTURE, memory=api.MMAP))
        except OSError as exc:
            api.require(exc.errno == errno.EPIPE, "Expected EPIPE after LAST")
        else:
            raise RuntimeError("Capture dequeue succeeded after LAST")
        wait_event(fd, EOS)
        records.append(dict(event="last-eos-epipe", frames=len(frames)))
        return frames
    finally:
        cleanup_errors = []
        for kind in reversed(streaming):
            try:
                api.ioctl(fd, 19, api.U32(kind), direction=1)
            except OSError as exc:
                cleanup_errors.append(f"STREAMOFF {kind}: {exc}")
        for buffers in maps.values():
            for mapping in buffers:
                mapping.close()
        if cleanup_errors:
            message = "; ".join(cleanup_errors)
            if sys.exc_info()[0] is None:
                raise RuntimeError(message)
            print(message, file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device")
    parser.add_argument("--input", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--width", type=int, choices=(128, 256, 320, 352, 640, 1280), default=256)
    parser.add_argument("--height", type=int, choices=(128, 240, 288, 480, 720), default=128)
    parser.add_argument("--split-header", action="store_true")
    parser.add_argument("--capture-buffers", type=int, choices=(1, 3), default=3)
    parser.add_argument("--stop-while-queued", action="store_true")
    parser.add_argument("--decode-order", action="store_true",
                        help="enable V4L2_CID_MSM8960_VIDC_DECODE_ORDER (needs an I/P-only stream "
                             "so decode order equals the software reference order)")
    parser.add_argument("--abort-after", type=int,
                        help="cancel after N capture pictures (0: after SOURCE_CHANGE)")
    parser.add_argument("--output", type=Path, default=Path("/tmp/vidc-decoder.nv12"))
    parser.add_argument("--result", type=Path)
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--abi-only", action="store_true")
    parser.add_argument("--check-input-only", action="store_true")
    args = parser.parse_args()
    api.TRACE = args.trace
    check_abi()
    if args.abi_only:
        return
    api.require((args.width, args.height) in ((128, 128), (256, 128), (320, 240),
                                            (352, 288), (640, 480), (1280, 720)),
                "Unsupported test geometry")
    api.require(args.input and args.reference, "Supply --input and --reference")
    framed, count = packets(args.input.read_bytes(), args.split_header)
    reference = args.reference.read_bytes()
    api.require(len(reference) == count * args.width * args.height * 3 // 2,
                "Reference size does not match picture count and geometry")
    api.require(args.abort_after is None or 0 <= args.abort_after < count,
                "Cancellation count must be below the picture count")
    print(f"Input: {count} pictures, {len(framed)} packets, "
          f"lengths={[len(data) for data, _ in framed]}", file=sys.stderr)
    if args.check_input_only:
        return
    result = dict(status="running", records=[])
    try:
        fd = open_decoder(args.device)
        try:
            frames = decode(fd, args, framed, reference, result["records"])
        finally:
            os.close(fd)
        raw = b"".join(frames)
        args.output.write_bytes(raw)
        result.update(status="cancelled" if args.abort_after is not None else "pass",
                      frames=len(frames), bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest())
        print(json.dumps(result), file=sys.stderr)
    except Exception as exc:
        result.update(status="failed", error=str(exc))
        raise
    finally:
        if args.result:
            args.result.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        sys.exit(1)
