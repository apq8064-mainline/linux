#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Opt-in APQ8064 VIDC four-picture MMAP encoder and drain test.

Uses the kernel's time64 buffer ABI explicitly, independent of libc timeval.
No Python packages, generated headers, or compiled helper are required.
"""

import argparse
import ctypes as C
import errno
import fcntl
import glob
import hashlib
import mmap
import os
import select
import sys
import time


U32 = C.c_uint32
CODEC_BASE = 0x00990900
CTRL_GOP = CODEC_BASE + 203
CTRL_BITRATE_MODE = CODEC_BASE + 206
CTRL_BITRATE = CODEC_BASE + 207
CTRL_FRAME_RC = CODEC_BASE + 215
CTRL_QP_I = CODEC_BASE + 350
CTRL_QP_P = CODEC_BASE + 351
CTRL_FORCE_KEY = CODEC_BASE + 229
CAPTURE, OUTPUT, MMAP, DMABUF = 1, 2, 1, 4
KEYFRAME, PFRAME, ERROR, LAST = 0x8, 0x10, 0x40, 0x100000
TIMESTAMP_COPY = 0x4000
TRACE = False
BASELINE_SHA256 = "0767047e8302eb9b46b180c5cc28bcef57b109741fdb0556aa54f9c701157439"


class Capability(C.Structure):
    _fields_ = [("driver", C.c_char * 16), ("card", C.c_char * 32),
                ("bus_info", C.c_char * 32), ("version", U32),
                ("capabilities", U32), ("device_caps", U32),
                ("reserved", U32 * 3)]


class FormatDescription(C.Structure):
    _fields_ = [("index", U32), ("type", U32), ("flags", U32),
                ("description", C.c_char * 32), ("pixelformat", U32),
                ("mbus_code", U32), ("reserved", U32 * 3)]


class FrameSizeUnion(C.Union):
    _fields_ = [("discrete", U32 * 2), ("stepwise", U32 * 6)]


class FrameSize(C.Structure):
    _fields_ = [("index", U32), ("pixel_format", U32), ("type", U32),
                ("size", FrameSizeUnion), ("reserved", U32 * 2)]


class PixFormat(C.Structure):
    _fields_ = [(name, U32) for name in (
        "width", "height", "pixelformat", "field", "bytesperline",
        "sizeimage", "colorspace", "priv", "flags", "ycbcr_enc",
        "quantization", "xfer_func")]


class FormatUnion(C.Union):
    _fields_ = [("pix", PixFormat), ("raw", C.c_ubyte * 200),
                ("pointer_alignment", C.c_void_p)]


class Format(C.Structure):
    _fields_ = [("type", U32), ("fmt", FormatUnion)]


class RequestBuffers(C.Structure):
    _fields_ = [("count", U32), ("type", U32), ("memory", U32),
                ("capabilities", U32), ("flags", C.c_ubyte),
                ("reserved", C.c_ubyte * 3)]


class Timeval(C.Structure):
    _fields_ = [("sec", C.c_int64), ("usec", C.c_int64)]


class Timecode(C.Structure):
    _fields_ = [("type", U32), ("flags", U32), ("data", C.c_ubyte * 8)]


class BufferMemory(C.Union):
    _fields_ = [("offset", U32), ("userptr", C.c_ulong),
                ("planes", C.c_void_p), ("fd", C.c_int32)]


class Buffer(C.Structure):
    _fields_ = [(name, U32) for name in (
        "index", "type", "bytesused", "flags", "field")]
    _fields_ += [("timestamp", Timeval), ("timecode", Timecode),
                 ("sequence", U32), ("memory", U32), ("m", BufferMemory),
                 ("length", U32), ("reserved2", U32),
                 ("request_fd", C.c_int32)]


class EncoderCommand(C.Structure):
    _fields_ = [("cmd", U32), ("flags", U32), ("raw", U32 * 8)]


class Control(C.Structure):
    _fields_ = [("id", U32), ("value", C.c_int32)]


class QueryControl(C.Structure):
    _fields_ = [("id", U32), ("type", U32), ("name", C.c_char * 32)]
    _fields_ += [(name, C.c_int32) for name in ("minimum", "maximum", "step", "default")]
    _fields_ += [("flags", U32), ("reserved", U32 * 2)]


# ctypes byte packing uses its MS layout; check the Linux UAPI sizes below.
class ExtValue(C.Union):
    _layout_ = "ms"
    _pack_ = 1
    _fields_ = [("value", C.c_int32), ("value64", C.c_int64), ("ptr", C.c_void_p)]


class ExtControl(C.Structure):
    _layout_ = "ms"
    _pack_ = 1
    _anonymous_ = ("data",)
    _fields_ = [("id", U32), ("size", U32), ("reserved2", U32 * 1), ("data", ExtValue)]


class ExtControls(C.Structure):
    _fields_ = [("which", U32), ("count", U32), ("error_idx", U32),
                ("request_fd", C.c_int32), ("reserved", U32 * 1),
                ("controls", C.POINTER(ExtControl))]


class Fraction(C.Structure):
    _fields_ = [("numerator", U32), ("denominator", U32)]


class OutputParameters(C.Structure):
    _fields_ = [("capability", U32), ("outputmode", U32), ("timeperframe", Fraction),
                ("extendedmode", U32), ("writebuffers", U32), ("reserved", U32 * 4)]


class ParameterUnion(C.Union):
    _fields_ = [("output", OutputParameters), ("raw", C.c_ubyte * 200)]


class StreamParameters(C.Structure):
    _fields_ = [("type", U32), ("parm", ParameterUnion)]


class IntervalUnion(C.Union):
    _fields_ = [("discrete", Fraction), ("stepwise", U32 * 6)]


class FrameInterval(C.Structure):
    _fields_ = [(name, U32) for name in ("index", "pixel_format", "width", "height", "type")]
    _fields_ += [("interval", IntervalUnion), ("reserved", U32 * 2)]


def timeperframe(parameters):
    output = parameters.parm.output
    require(output.capability & 0x1000, "Missing TIMEPERFRAME capability")
    require(not output.outputmode and not output.extendedmode and not output.writebuffers
            and not any(output.reserved), "Unexpected streaming parameters")
    return output.timeperframe.numerator, output.timeperframe.denominator


def get_timeperframe(fd):
    return timeperframe(ioctl(fd, 21, StreamParameters(type=OUTPUT)))


def set_timeperframe(fd, numerator, denominator):
    parameters = StreamParameters(type=OUTPUT)
    parameters.parm.output.timeperframe = Fraction(numerator, denominator)
    return timeperframe(ioctl(fd, 22, parameters))


def get_control(fd, control):
    return ioctl(fd, 27, Control(id=control)).value


def set_control(fd, control, value):
    return ioctl(fd, 28, Control(id=control, value=value)).value


def try_control(fd, control, value):
    candidate = ExtControl(id=control, value=value)
    ioctl(fd, 73, ExtControls(count=1, controls=C.pointer(candidate)))
    return candidate.value


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def ioctl(fd, nr, arg, direction=3):
    # ARM and x86 use asm-generic _IOC: size at bit 16, direction at bit 30.
    request = (direction << 30) | (C.sizeof(arg) << 16) | (ord("V") << 8) | nr
    data = bytearray(bytes(arg))
    if TRACE:
        print(f"ioctl {nr} begin: type={getattr(arg, 'type', '-')} "
              f"index={getattr(arg, 'index', '-')}", file=sys.stderr, flush=True)
    fcntl.ioctl(fd, request, data, True)
    if TRACE:
        print(f"ioctl {nr} complete", file=sys.stderr, flush=True)
    C.memmove(C.addressof(arg), bytes(data), len(data))
    return arg


def check_abi():
    require(sys.byteorder == "little", "Only little-endian ARM/x86 is supported")
    pointer_size = C.sizeof(C.c_void_p)
    require(pointer_size in (4, 8), "Unsupported pointer size")
    expected = (80, 204) if pointer_size == 4 else (88, 208)
    require((C.sizeof(Buffer), C.sizeof(Format)) == expected,
            "Unexpected native alignment for the time64 V4L2 ABI")
    require(Buffer.timestamp.offset == 24 and C.sizeof(Capability) == 104
            and C.sizeof(RequestBuffers) == 20 and C.sizeof(EncoderCommand) == 40,
            "Unexpected V4L2 UAPI layout")
    require(C.sizeof(StreamParameters) == 204 and C.sizeof(OutputParameters) == 40
            and C.sizeof(FrameInterval) == 52 and FrameInterval.interval.offset == 20,
            "Unexpected stream-parameter/frame-interval ABI layout")
    require(C.sizeof(FormatDescription) == 64 and C.sizeof(FrameSize) == 44
            and FrameSize.size.offset == 12, "Unexpected format-enumeration ABI layout")
    require(C.sizeof(ExtControl) == 20 and ExtControl.data.offset == 12
            and C.sizeof(ExtControls) == (24 if pointer_size == 4 else 32)
            and ExtControls.controls.offset == (20 if pointer_size == 4 else 24),
            "Unexpected extended-control ABI layout")
    print(f"ABI: pointer={pointer_size}, buffer={C.sizeof(Buffer)}, "
          f"format={C.sizeof(Format)}, time64", file=sys.stderr)


def open_encoder(path):
    candidates = [path] if path else sorted(glob.glob("/dev/video*"))
    for candidate in candidates:
        fd = os.open(candidate, os.O_RDWR | os.O_NONBLOCK)
        try:
            cap = ioctl(fd, 0, Capability(), direction=2)
            require(cap.driver == b"msm8960-vidc", "Device is not msm8960-vidc")
            require(b"encoder" in cap.card.lower(), "Device is not the VIDC encoder")
            require(cap.device_caps & 0x04008000 == 0x04008000,
                    "Device lacks single-planar mem2mem streaming")
        except (OSError, RuntimeError):
            os.close(fd)
            if path:
                raise
            continue
        print(f"Using {candidate}: {cap.card.decode()}", file=sys.stderr)
        return fd
    raise RuntimeError("No msm8960-vidc video node found")


def raw_frame(index):
    boundary = 64 + 8 * index
    luma = bytes((64 if x < boundary else 192) + (0 if y < 64 else 16)
                 for y in range(128) for x in range(128))
    return luma + bytes([128]) * 8192


def timestamp(index, fps=30):
    seconds, usec = divmod(index * 1000000 // fps, 1000000)
    return 1 + seconds, usec


def queue_buffer(fd, kind, index, payload=0):
    buf = Buffer(index=index, type=kind, memory=MMAP, bytesused=payload, field=1)
    if kind == OUTPUT:
        buf.timestamp.sec, buf.timestamp.usec = timestamp(index)
    ioctl(fd, 15, buf)


def encode(fd):
    maps = {OUTPUT: [], CAPTURE: []}
    streaming = []
    try:
        formats = ((OUTPUT, b"NV12", 24576, 4), (CAPTURE, b"H264", 69632, 5))
        # Negotiate both queues before either queue becomes busy with buffers.
        for kind, fourcc, size, _ in formats:
            fmt = Format(type=kind)
            fmt.fmt.pix.width = fmt.fmt.pix.height = 128
            fmt.fmt.pix.pixelformat = int.from_bytes(fourcc, "little")
            ioctl(fd, 5, fmt)
            pix = fmt.fmt.pix
            require((pix.width, pix.height, pix.pixelformat, pix.sizeimage) ==
                    (128, 128, int.from_bytes(fourcc, "little"), size),
                    "Unexpected negotiated format")
        for kind, _, size, count in formats:
            req = ioctl(fd, 8, RequestBuffers(count=count, type=kind, memory=MMAP))
            require(req.count >= count, "Not enough MMAP buffers")
            for index in range(count):
                buf = ioctl(fd, 9, Buffer(index=index, type=kind, memory=MMAP))
                require(buf.length >= size, "Short MMAP buffer")
                mapping = mmap.mmap(fd, buf.length, flags=mmap.MAP_SHARED,
                                    prot=mmap.PROT_READ | mmap.PROT_WRITE,
                                    offset=buf.m.offset)
                maps[kind].append(mapping)
                if kind == OUTPUT:
                    mapping[:24576] = raw_frame(index)
                queue_buffer(fd, kind, index, 24576 if kind == OUTPUT else 0)

        for kind in (CAPTURE, OUTPUT):
            ioctl(fd, 18, U32(kind), direction=1)
            streaming.append(kind)
        ioctl(fd, 77, EncoderCommand(cmd=1))  # STOP drains all queued input.

        poller = select.poll()
        poller.register(fd, select.POLLIN | select.POLLOUT | select.POLLERR)
        deadline = time.monotonic() + 10
        source_done = set()
        packets = []
        last = False
        while len(source_done) < 4 or not last:
            progressed = False
            for kind in (OUTPUT, CAPTURE):
                if kind == CAPTURE and last:
                    continue
                while True:
                    try:
                        buf = ioctl(fd, 17, Buffer(type=kind, memory=MMAP))
                    except OSError as exc:
                        if exc.errno == errno.EAGAIN:
                            break
                        raise
                    progressed = True
                    require(not buf.flags & ERROR, "Driver returned an errored buffer")
                    require(buf.index < len(maps[kind]), "Invalid buffer index")
                    if kind == OUTPUT:
                        require(buf.index not in source_done, "Duplicate input completion")
                        require(buf.sequence == buf.index, "Wrong input sequence")
                        source_done.add(buf.index)
                        continue
                    require(buf.bytesused <= len(maps[kind][buf.index]),
                            "Capture payload exceeds its allocation")
                    if buf.bytesused:
                        index = len(packets)
                        require(index < 4 and buf.sequence == index,
                                "Wrong capture count/sequence")
                        require((buf.timestamp.sec, buf.timestamp.usec) == timestamp(index),
                                "Capture timestamp was not copied from input")
                        require(buf.flags & 0xe000 == TIMESTAMP_COPY,
                                "Capture lacks TIMESTAMP_COPY")
                        require(buf.flags & 0x38 == (PFRAME if index else KEYFRAME),
                                "Wrong I/P frame flags")
                        packets.append(maps[kind][buf.index][:buf.bytesused])
                        print(f"Picture {index}: {buf.bytesused} bytes, "
                              f"flags={buf.flags:#x}", file=sys.stderr)
                    else:
                        require(buf.flags & LAST, "Empty capture buffer without LAST")
                    if buf.flags & LAST:
                        last = True
                        break
            require(time.monotonic() < deadline, "Timed out waiting for encoding/drain")
            if not progressed and (len(source_done) < 4 or not last):
                poller.poll(100)
        require(len(packets) == 4, "Drain lost input pictures")
        try:
            ioctl(fd, 17, Buffer(type=CAPTURE, memory=MMAP))
        except OSError as exc:
            require(exc.errno == errno.EPIPE, "Expected EPIPE after LAST")
        else:
            raise RuntimeError("Capture dequeue succeeded after LAST")
        return b"".join(packets)
    finally:
        for kind in reversed(streaming):
            try:
                ioctl(fd, 19, U32(kind), direction=1)
            except OSError as exc:
                print(f"STREAMOFF {kind}: {exc}", file=sys.stderr)
        for buffers in maps.values():
            for mapping in buffers:
                mapping.close()


def main():
    global TRACE

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="video node (default: discover msm8960-vidc)")
    parser.add_argument("--output", default="/tmp/vidc-v4l2.h264")
    parser.add_argument("--trace", action="store_true", help="log ioctl entry and completion")
    parser.add_argument("--abi-only", action="store_true", help="check layouts without opening hardware")
    args = parser.parse_args()
    TRACE = args.trace
    check_abi()
    if args.abi_only:
        return
    fd = open_encoder(args.device)
    try:
        encoded = encode(fd)
    finally:
        os.close(fd)
    with open(args.output, "wb") as output:
        output.write(encoded)
    digest = hashlib.sha256(encoded).hexdigest()
    print(f"Saved {len(encoded)} bytes to {args.output}; SHA256 {digest}", file=sys.stderr)
    require(digest == BASELINE_SHA256, "Bitstream differs from the expected sequence")
    print("PASS: four I/P/P/P pictures, copied timestamps, LAST/EPIPE, baseline bitstream",
          file=sys.stderr)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        sys.exit(1)
