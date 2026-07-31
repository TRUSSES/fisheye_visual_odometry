"""Minimal V4L2 mmap reader for Raspberry Pi Unicam GB10 frames."""

from __future__ import annotations

import ctypes
import errno
import fcntl
import mmap
import os
import select
from typing import List, Tuple


V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_FIELD_NONE = 1
V4L2_MEMORY_MMAP = 1


def fourcc(a: str, b: str, c: str, d: str) -> int:
    return ord(a) | (ord(b) << 8) | (ord(c) << 16) | (ord(d) << 24)


def _ioc(direction: int, type_: str, nr: int, size: int) -> int:
    ioc_nrbits = 8
    ioc_typebits = 8
    ioc_sizebits = 14
    ioc_nrshift = 0
    ioc_typeshift = ioc_nrshift + ioc_nrbits
    ioc_sizeshift = ioc_typeshift + ioc_typebits
    ioc_dirshift = ioc_sizeshift + ioc_sizebits
    return (
        (direction << ioc_dirshift)
        | (ord(type_) << ioc_typeshift)
        | (nr << ioc_nrshift)
        | (size << ioc_sizeshift)
    )


def _iowr(type_: str, nr: int, struct_type) -> int:
    return _ioc(2 | 1, type_, nr, ctypes.sizeof(struct_type))


def _iow(type_: str, nr: int, struct_type) -> int:
    return _ioc(1, type_, nr, ctypes.sizeof(struct_type))


class V4L2PixFormat(ctypes.Structure):
    _fields_ = [
        ('width', ctypes.c_uint32),
        ('height', ctypes.c_uint32),
        ('pixelformat', ctypes.c_uint32),
        ('field', ctypes.c_uint32),
        ('bytesperline', ctypes.c_uint32),
        ('sizeimage', ctypes.c_uint32),
        ('colorspace', ctypes.c_uint32),
        ('priv', ctypes.c_uint32),
        ('flags', ctypes.c_uint32),
        ('ycbcr_enc', ctypes.c_uint32),
        ('quantization', ctypes.c_uint32),
        ('xfer_func', ctypes.c_uint32),
    ]


class V4L2FormatUnion(ctypes.Union):
    _fields_ = [
        ('pix', V4L2PixFormat),
        ('raw_data', ctypes.c_uint8 * 200),
        # Keep the union aligned like the native kernel ABI on 64-bit ARM.
        ('align64', ctypes.c_uint64 * 25),
    ]


class V4L2Format(ctypes.Structure):
    _fields_ = [
        ('type', ctypes.c_uint32),
        ('fmt', V4L2FormatUnion),
    ]


class V4L2RequestBuffers(ctypes.Structure):
    _fields_ = [
        ('count', ctypes.c_uint32),
        ('type', ctypes.c_uint32),
        ('memory', ctypes.c_uint32),
        ('capabilities', ctypes.c_uint32),
        ('flags', ctypes.c_uint8),
        ('reserved', ctypes.c_uint8 * 3),
    ]


class TimeVal(ctypes.Structure):
    _fields_ = [
        ('tv_sec', ctypes.c_long),
        ('tv_usec', ctypes.c_long),
    ]


class V4L2TimeCode(ctypes.Structure):
    _fields_ = [
        ('type', ctypes.c_uint32),
        ('flags', ctypes.c_uint32),
        ('frames', ctypes.c_uint8),
        ('seconds', ctypes.c_uint8),
        ('minutes', ctypes.c_uint8),
        ('hours', ctypes.c_uint8),
        ('userbits', ctypes.c_uint8 * 4),
    ]


class V4L2BufferM(ctypes.Union):
    _fields_ = [
        ('offset', ctypes.c_uint32),
        ('userptr', ctypes.c_ulong),
        ('planes', ctypes.c_void_p),
        ('fd', ctypes.c_int32),
    ]


class V4L2Buffer(ctypes.Structure):
    _fields_ = [
        ('index', ctypes.c_uint32),
        ('type', ctypes.c_uint32),
        ('bytesused', ctypes.c_uint32),
        ('flags', ctypes.c_uint32),
        ('field', ctypes.c_uint32),
        ('timestamp', TimeVal),
        ('timecode', V4L2TimeCode),
        ('sequence', ctypes.c_uint32),
        ('memory', ctypes.c_uint32),
        ('m', V4L2BufferM),
        ('length', ctypes.c_uint32),
        ('reserved2', ctypes.c_uint32),
        ('request_fd', ctypes.c_int32),
    ]


VIDIOC_S_FMT = _iowr('V', 5, V4L2Format)
VIDIOC_REQBUFS = _iowr('V', 8, V4L2RequestBuffers)
VIDIOC_QUERYBUF = _iowr('V', 9, V4L2Buffer)
VIDIOC_QBUF = _iowr('V', 15, V4L2Buffer)
VIDIOC_DQBUF = _iowr('V', 17, V4L2Buffer)
VIDIOC_STREAMON = _iow('V', 18, ctypes.c_int)
VIDIOC_STREAMOFF = _iow('V', 19, ctypes.c_int)


def xioctl(fd: int, request: int, obj) -> None:
    while True:
        try:
            fcntl.ioctl(fd, request, obj)
            return
        except OSError as exc:
            if exc.errno == errno.EINTR:
                continue
            raise


class GB10MmapCamera:
    """Read unpacked 10-bit Bayer GB/RG frames from a V4L2 capture node."""

    def __init__(self, device: str, width: int, height: int, buffers: int = 4):
        self.device = device
        self.width = width
        self.height = height
        self.buffer_count = buffers
        self.fd = -1
        self.buffers: List[mmap.mmap] = []

    def open(self) -> None:
        self.fd = os.open(self.device, os.O_RDWR | os.O_NONBLOCK)

        fmt = V4L2Format()
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        fmt.fmt.pix.width = self.width
        fmt.fmt.pix.height = self.height
        fmt.fmt.pix.pixelformat = fourcc('G', 'B', '1', '0')
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        xioctl(self.fd, VIDIOC_S_FMT, fmt)

        req = V4L2RequestBuffers()
        req.count = self.buffer_count
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        req.memory = V4L2_MEMORY_MMAP
        xioctl(self.fd, VIDIOC_REQBUFS, req)
        if req.count < 2:
            raise RuntimeError('V4L2 driver did not allocate enough buffers')

        for index in range(req.count):
            buf = V4L2Buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = index
            xioctl(self.fd, VIDIOC_QUERYBUF, buf)

            mapped = mmap.mmap(
                self.fd,
                buf.length,
                mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE,
                offset=buf.m.offset,
            )
            self.buffers.append(mapped)
            xioctl(self.fd, VIDIOC_QBUF, buf)

        buf_type = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
        xioctl(self.fd, VIDIOC_STREAMON, buf_type)

    def read(self) -> Tuple[int, bytes]:
        while True:
            buf = V4L2Buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            try:
                xioctl(self.fd, VIDIOC_DQBUF, buf)
                break
            except OSError as exc:
                if exc.errno == errno.EAGAIN:
                    select.select([self.fd], [], [], 1.0)
                    continue
                raise

        frame = bytes(self.buffers[buf.index][:buf.bytesused])
        sequence = int(buf.sequence)
        xioctl(self.fd, VIDIOC_QBUF, buf)
        return sequence, frame

    def close(self) -> None:
        if self.fd >= 0:
            try:
                buf_type = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
                xioctl(self.fd, VIDIOC_STREAMOFF, buf_type)
            except OSError:
                pass

        for mapped in self.buffers:
            mapped.close()
        self.buffers.clear()

        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1
