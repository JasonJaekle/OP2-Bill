#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Standalone MJPEG camera streamer for ROBOTIS-OP2 "Bill"
Uses V4L2 via ctypes to capture frames and serves MJPEG over HTTP on port 8080.
Compatible with Python 2.7 on Ubuntu 12.04.

Usage:
    sudo python cam_stream.py

Stream URL:
    http://<bill_ip>:8080/?action=stream
"""

import ctypes
import ctypes.util
import struct
import mmap
import fcntl
import socket
import threading
import time
import sys
import os
import signal

# V4L2 constants
VIDIOC_QUERYCAP = 0x80685600
VIDIOC_S_FMT = 0xC0CC5605
VIDIOC_REQBUFS = 0xC0145608
VIDIOC_QUERYBUF = 0xC0445609
VIDIOC_QBUF = 0xC044560F
VIDIOC_DQBUF = 0xC0445611
VIDIOC_STREAMON = 0x40045612
VIDIOC_STREAMOFF = 0x40045613

V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_PIX_FMT_MJPEG = 0x47504A4D  # 'MJPG'
V4L2_PIX_FMT_YUYV = 0x56595559   # 'YUYV'
V4L2_FIELD_ANY = 0

# Try MJPEG first (many Logitech cameras support it natively)
CAMERA_DEV = "/dev/video0"
STREAM_PORT = 8080
# 1280x720 (not the camera's max 2592x1944) balances real optical detail for
# client-side digital zoom against bandwidth/decoding cost: confirmed via
# benchmark to sustain ~14fps at ~176KB/frame (~14 Mbit/s at the 10fps stream
# cap below), safe for both direct Ethernet and WiFi fallback. The camera's
# "Zoom, Absolute" V4L2 control is a no-op on this hardware (verified: value
# sets/reads back fine but produces no visible effect), so zoom is instead
# implemented as a center-crop + upscale on the higher-resolution source
# frame in bill_gui.py, which needs this extra native detail to avoid
# looking blurry when cropped.
CAPTURE_WIDTH = 1280
CAPTURE_HEIGHT = 720
NUM_BUFFERS = 4

running = True


def signal_handler(sig, frame):
    global running
    running = False


signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)


class V4L2Buffer(ctypes.Structure):
    """v4l2_buffer structure (simplified for 32-bit i686)"""
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("timestamp_sec", ctypes.c_long),
        ("timestamp_usec", ctypes.c_long),
        ("timecode_type", ctypes.c_uint32),
        ("timecode_flags", ctypes.c_uint32),
        ("timecode_frames", ctypes.c_uint8),
        ("timecode_seconds", ctypes.c_uint8),
        ("timecode_minutes", ctypes.c_uint8),
        ("timecode_hours", ctypes.c_uint8),
        ("timecode_userbits", ctypes.c_uint8 * 4),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("offset", ctypes.c_uint32),  # union m.offset
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
    ]


class V4L2Camera(object):
    def __init__(self, device, width, height):
        self.device = device
        self.width = width
        self.height = height
        self.fd = -1
        self.buffers = []
        self.use_mjpeg = False

    def open(self):
        # Close any previously opened fd (retry safety)
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except:
                pass
            self.fd = -1

        self.fd = os.open(self.device, os.O_RDWR)
        if self.fd < 0:
            raise IOError("Cannot open %s" % self.device)

        # Try MJPEG format first (native JPEG from camera - no CPU encoding needed)
        if self._try_format(V4L2_PIX_FMT_MJPEG):
            self.use_mjpeg = True
            print("[CAM] Using MJPEG native format")
        elif self._try_format(V4L2_PIX_FMT_YUYV):
            self.use_mjpeg = False
            print("[CAM] Using YUYV format (will convert to JPEG)")
        else:
            os.close(self.fd)
            self.fd = -1
            raise IOError("Camera does not support MJPEG or YUYV")

        # Request buffers
        # struct v4l2_requestbuffers: count(4) + type(4) + memory(4) + reserved(8) = 20 bytes
        reqbufs = struct.pack("IIIII", NUM_BUFFERS, V4L2_BUF_TYPE_VIDEO_CAPTURE,
                              V4L2_MEMORY_MMAP, 0, 0)
        result = fcntl.ioctl(self.fd, VIDIOC_REQBUFS, reqbufs)
        count = struct.unpack("IIIII", result)[0]
        print("[CAM] Got %d buffers" % count)

        # Query and mmap each buffer
        for i in range(count):
            buf = V4L2Buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = i
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)

            mm = mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED,
                           mmap.PROT_READ | mmap.PROT_WRITE, offset=buf.offset)
            self.buffers.append((mm, buf.length))

        # Queue all buffers
        for i in range(count):
            buf = V4L2Buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = i
            fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)

        # Start streaming
        buf_type = struct.pack("I", V4L2_BUF_TYPE_VIDEO_CAPTURE)
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, buf_type)
        print("[CAM] Streaming started")

    def _try_format(self, pixfmt):
        """Try to set a pixel format. Returns True on success."""
        # struct v4l2_format for VIDEO_CAPTURE:
        # type(4) + pix.width(4) + pix.height(4) + pix.pixelformat(4) + pix.field(4)
        # + pix.bytesperline(4) + pix.sizeimage(4) + pix.colorspace(4) + pix.priv(4)
        # Total pix part = 32 bytes, but full struct is 204 bytes
        fmt = bytearray(204)
        struct.pack_into("I", fmt, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE)
        struct.pack_into("I", fmt, 4, self.width)
        struct.pack_into("I", fmt, 8, self.height)
        struct.pack_into("I", fmt, 12, pixfmt)
        struct.pack_into("I", fmt, 16, V4L2_FIELD_ANY)
        try:
            result = fcntl.ioctl(self.fd, VIDIOC_S_FMT, bytes(fmt))
            # Check if format was accepted
            actual_fmt = struct.unpack_from("I", result, 12)[0]
            actual_w = struct.unpack_from("I", result, 4)[0]
            actual_h = struct.unpack_from("I", result, 8)[0]
            print("[CAM] Format set: %dx%d fmt=0x%08X" % (actual_w, actual_h, actual_fmt))
            self.width = actual_w
            self.height = actual_h
            return actual_fmt == pixfmt
        except IOError:
            return False

    def capture_frame(self):
        """Capture one frame. Returns JPEG bytes or None."""
        import select
        import errno as errno_mod
        # Wait for frame with timeout. A signal arriving mid-call raises
        # EINTR here on Python 2 (no automatic retry like PEP 475 in
        # Python 3.5+); without this retry the whole streamer process
        # dies silently after serving just one frame.
        try:
            r, _, _ = select.select([self.fd], [], [], 5.0)
        except select.error as e:
            err = e.errno if getattr(e, "errno", None) is not None else (e.args[0] if e.args else None)
            if err == errno_mod.EINTR:
                return None
            raise
        if not r:
            return None

        # Dequeue buffer
        buf = V4L2Buffer()
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        buf.memory = V4L2_MEMORY_MMAP
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
        except IOError as e:
            import errno as errno_mod
            if e.errno == 11:  # EAGAIN
                return None
            print("[CAM] DQBUF error: %s" % str(e))
            return None

        # Get frame data
        mm, length = self.buffers[buf.index]
        mm.seek(0)
        frame_data = mm.read(buf.bytesused)

        # Re-queue buffer
        try:
            fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)
        except IOError as e:
            print("[CAM] QBUF error: %s" % str(e))

        if self.use_mjpeg:
            # Frame is already JPEG
            return frame_data
        else:
            # Convert YUYV to JPEG (basic conversion)
            return self._yuyv_to_jpeg(frame_data)

    def _yuyv_to_jpeg(self, data):
        """Convert YUYV frame to JPEG using libjpeg via a temp approach."""
        # Simple PPM to JPEG pipeline using subprocess
        import subprocess
        # Convert YUYV to RGB
        rgb = bytearray(self.width * self.height * 3)
        for i in range(0, len(data) - 3, 4):
            y0 = data[i]
            u = data[i + 1]
            y1 = data[i + 2]
            v = data[i + 3]
            pixel_idx = (i // 4) * 6
            if pixel_idx + 5 >= len(rgb):
                break
            # YUV to RGB
            c0 = y0 - 16
            c1 = y1 - 16
            d = u - 128
            e = v - 128
            r0 = max(0, min(255, (298 * c0 + 409 * e + 128) >> 8))
            g0 = max(0, min(255, (298 * c0 - 100 * d - 208 * e + 128) >> 8))
            b0 = max(0, min(255, (298 * c0 + 516 * d + 128) >> 8))
            r1 = max(0, min(255, (298 * c1 + 409 * e + 128) >> 8))
            g1 = max(0, min(255, (298 * c1 - 100 * d - 208 * e + 128) >> 8))
            b1 = max(0, min(255, (298 * c1 + 516 * d + 128) >> 8))
            rgb[pixel_idx] = r0
            rgb[pixel_idx + 1] = g0
            rgb[pixel_idx + 2] = b0
            rgb[pixel_idx + 3] = r1
            rgb[pixel_idx + 4] = g1
            rgb[pixel_idx + 5] = b1

        # Use cjpeg if available, otherwise return raw PPM wrapped as "jpeg"
        ppm_header = "P6\n%d %d\n255\n" % (self.width, self.height)
        ppm_data = ppm_header.encode('ascii') + bytes(rgb)
        try:
            proc = subprocess.Popen(['cjpeg', '-quality', '70'],
                                    stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE)
            jpeg_data, _ = proc.communicate(ppm_data)
            if proc.returncode == 0 and len(jpeg_data) > 0:
                return jpeg_data
        except OSError:
            pass
        # Fallback: not ideal but at least return something
        return None

    def close(self):
        if self.fd >= 0:
            try:
                buf_type = struct.pack("I", V4L2_BUF_TYPE_VIDEO_CAPTURE)
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, buf_type)
            except:
                pass
            os.close(self.fd)
            self.fd = -1


class MJPEGServer(object):
    """Simple HTTP server that serves MJPEG stream."""

    BOUNDARY = "frameboundary"

    def __init__(self, port):
        self.port = port
        self.frame = None
        self.frame_lock = threading.Lock()
        self.server_sock = None

    def update_frame(self, jpeg_data):
        with self.frame_lock:
            self.frame = jpeg_data

    def start(self):
        self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_sock.bind(("0.0.0.0", self.port))
        self.server_sock.listen(5)
        self.server_sock.settimeout(1.0)

        t = threading.Thread(target=self._accept_loop)
        t.daemon = True
        t.start()
        print("[HTTP] MJPEG server listening on port %d" % self.port)

    def _accept_loop(self):
        while running:
            try:
                client, addr = self.server_sock.accept()
                print("[HTTP] Client connected: %s" % str(addr))
                t = threading.Thread(target=self._handle_client, args=(client,))
                t.daemon = True
                t.start()
            except socket.timeout:
                continue
            except:
                break

    def _handle_client(self, client):
        try:
            # Read HTTP request (we don't really parse it)
            client.settimeout(5.0)
            try:
                client.recv(4096)
            except:
                pass

            # Send MJPEG response header
            header = (
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: multipart/x-mixed-replace; boundary=%s\r\n"
                "Cache-Control: no-cache\r\n"
                "Pragma: no-cache\r\n"
                "\r\n" % self.BOUNDARY
            )
            client.sendall(header.encode('ascii'))

            # Stream frames
            while running:
                with self.frame_lock:
                    frame = self.frame

                if frame is None:
                    time.sleep(0.05)
                    continue

                part = (
                    "--%s\r\n"
                    "Content-Type: image/jpeg\r\n"
                    "Content-Length: %d\r\n"
                    "\r\n" % (self.BOUNDARY, len(frame))
                )
                try:
                    client.sendall(part.encode('ascii'))
                    client.sendall(frame)
                    client.sendall(b"\r\n")
                except:
                    break

                time.sleep(0.1)  # ~10fps cap (bandwidth-friendly over WiFi)

        except:
            pass
        finally:
            try:
                client.close()
            except:
                pass

    def stop(self):
        if self.server_sock:
            self.server_sock.close()


def main():
    global running

    print("=== Bill Camera Streamer ===")
    print("Stream URL: http://0.0.0.0:%d/?action=stream" % STREAM_PORT)

    # Retry opening camera (may not be ready immediately after boot)
    cam = V4L2Camera(CAMERA_DEV, CAPTURE_WIDTH, CAPTURE_HEIGHT)
    max_retries = 30
    for attempt in range(max_retries):
        try:
            cam.open()
            break
        except Exception as e:
            if attempt < max_retries - 1:
                print("[CAM] Camera not ready (attempt %d/%d): %s" % (attempt + 1, max_retries, e))
                time.sleep(2)
            else:
                print("FATAL: Cannot open camera after %d attempts: %s" % (max_retries, e))
                sys.exit(1)

    server = MJPEGServer(STREAM_PORT)
    server.start()

    print("[OK] Capturing frames...")
    frame_count = 0
    error_count = 0

    while running:
        frame = cam.capture_frame()
        if frame:
            server.update_frame(frame)
            frame_count += 1
            error_count = 0
            if frame_count == 1:
                print("[OK] First frame captured (%d bytes)" % len(frame))
            elif frame_count % 300 == 0:
                print("[CAM] %d frames captured" % frame_count)
        else:
            error_count += 1
            if error_count > 100:
                print("[CAM] Too many errors, restarting camera...")
                cam.close()
                time.sleep(1)
                try:
                    cam.open()
                    error_count = 0
                except:
                    print("FATAL: Cannot reopen camera")
                    break
            time.sleep(0.01)

    print("\nShutting down...")
    server.stop()
    cam.close()
    print("Done.")


if __name__ == "__main__":
    main()
