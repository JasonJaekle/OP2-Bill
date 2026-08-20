"""
Bill Control GUI - ROBOTIS-OP2 Remote Control
Runs on Windows PC, connects to bill_control_server on Bill via TCP.
Displays MJPEG camera stream and provides action/walking controls.

Requirements:
    pip install opencv-python pillow

Usage:
    python bill_gui.py
"""

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import socket
import threading
import io
import re
import struct
import time
import subprocess
import os

try:
    import cv2
    from PIL import Image, ImageTk, ImageDraw, ImageFont
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

try:
    from bill_face_recognition import FaceRecognizer
    HAS_FACE = True
except ImportError:
    HAS_FACE = False

try:
    from urllib.request import urlopen
    from urllib.error import URLError
except ImportError:
    from urllib2 import urlopen, URLError

# Connection settings
BILL_IP_ETHERNET = "192.168.123.1"   # Direct Ethernet (preferred)
BILL_IP_WIFI = "10.0.2.100"           # WiFi fallback (marsden-lab network)
BILL_IP = BILL_IP_ETHERNET           # Default
CONTROL_PORT = 5555
CAMERA_PORT = 8080
CAMERA_URL = f"http://{BILL_IP}:{CAMERA_PORT}/?action=stream"

# Digital zoom: the camera's own "Zoom, Absolute" V4L2 control is a no-op on
# this hardware (confirmed: value sets/reads back but produces zero visible
# effect - this OV5640 module is fixed-lens, autofocus only, no real zoom
# mechanism). Real zoom is done here instead, by center-cropping a fraction
# of the raw camera frame and letting the existing canvas resize step scale
# it back up. cam_stream.py streams at 1280x720 (up from 640x480) so there
# is enough native detail left after cropping to not look blurry.
ZOOM_CROP_SCALES = {0: 1.0, 1: 0.75, 2: 0.55, 3: 0.40}

# Action pages from RobotisOP2.h
ACTIONS = [
    ("Stand Up", 1),
    ("Sit Down", 15),
    ("Bow", 4),
    ("Right Kick", 12),
    ("Left Kick", 13),
    ("Yes Go!", 23),
    ("Wow!", 24),
    ("Ooops!", 27),
    ("Bye Bye", 38),
    ("Introduction", -1),
    ("Clap", 54),
]

# Map action names to MP3 voice clips (by name, not page, to avoid conflicts)
ACTION_SOUNDS_BY_NAME = {
    "Stand Up": "Stand up.mp3",
    "Sit Down": "Sit down.mp3",
    "Bow": "Thank you.mp3",
    "Right Kick": "Right kick.mp3",
    "Left Kick": "Left kick.mp3",
    "Yes Go!": "Yes go.mp3",
    "Wow!": "Wow.mp3",
    "Ooops!": "Oops.mp3",
    "Bye Bye": "Bye bye.mp3",
    "Introduction": "Introduction.mp3",
    "Clap": "Clap please.mp3",
}

# Face greetings: name → (mp3_file, action_page)
# Action 38 = wave/bye-bye gesture
FACE_GREETINGS = {
    "Jason": ("Hello Jason.mp3", 38),
    "George": ("Hello George.mp3", 38),
    "Mark M": ("Hello Sparky.mp3", 38),
    "Mark F": ("Hello Mark.mp3", 38),
    "Jose": ("Hello Jose.mp3", 38),
    "Russell": ("Hello Russell.mp3", 38),
}
FACE_GREETING_COOLDOWN = 30  # seconds before re-greeting same person

# Head-steering: proportional control gains for head movement, used by
# body tracking (see below). Tuned against a 640x480 reference frame;
# actual tracking errors are rescaled into this reference pixel space (see
# HEAD_TRACK_REFERENCE_W/H) before gain/deadzone are applied, so tracking
# stays correctly calibrated regardless of the camera's real capture
# resolution or the current zoom crop size (both now vary - see
# CAPTURE_WIDTH/HEIGHT in cam_stream.py and the auto-zoom feature below).
# NOTE: previously used to steer directly off the face bbox, but tracking a
# face's small bbox turned normal detection jitter into large, erratic
# ("darty") head corrections. Steering now always targets the body instead
# (see BODY_TRACK_* below) - a bigger, steadier target - while face
# detection/recognition continues to run for identification and greetings.
HEAD_TRACK_PAN_GAIN = 0.3   # degrees per (reference-space) pixel of error
HEAD_TRACK_TILT_GAIN = 0.25
HEAD_TRACK_DEADZONE = 30    # (reference-space) pixels from center before tracking kicks in
HEAD_TRACK_REFERENCE_W = 640.0
HEAD_TRACK_REFERENCE_H = 480.0

# Body tracking: Bill's head is always steered toward the detected
# person's body (via a lightweight HOG person detector), not their face,
# right up until they're identified. This avoids the erratic head darting
# that face-bbox tracking caused. Gated by the same "Track faces" checkbox.
BODY_TRACK_WORKING_WIDTH = 480    # downscale frame to this width before HOG (speed)
BODY_TRACK_HEAD_BIAS = 0.15       # aim tilt near the top of the body bbox (~head area), not its vertical center

# Auto-zoom on unknown face: gradually steps the digital zoom in (see
# ZOOM_CROP_SCALES) when an unknown face is detected too small/far away to
# recognize well, giving both the operator and the recognizer a better look.
# Zooms back out once the face is recognized, lost, or after giving up.
# Only engages when zoom is currently at 0, so it never overrides a zoom
# level the operator set manually via the Zoom +/- buttons.
AUTO_ZOOM_MIN_FACE_WIDTH = 140     # don't bother zooming if face is already this big
AUTO_ZOOM_STEP_INTERVAL = 1.5      # seconds between each zoom step (keeps it gradual)
AUTO_ZOOM_RECOGNIZED_HOLD = 2.0    # seconds to hold zoom after recognition before zooming back out
AUTO_ZOOM_GIVEUP_TIMEOUT = 8.0     # seconds stuck unknown at max zoom before giving up
AUTO_ZOOM_LOST_FACE_TIMEOUT = 3.0  # seconds with no face seen before zooming back out

# Walking parameters
WALK_FORWARD = (15.0, 0.0, 0.0)
WALK_BACKWARD = (-15.0, 0.0, 0.0)
WALK_LEFT = (0.0, 15.0, 0.0)
WALK_RIGHT = (0.0, -15.0, 0.0)
WALK_TURN_LEFT = (0.0, 0.0, 15.0)
WALK_TURN_RIGHT = (0.0, 0.0, -15.0)


class BillConnection:
    """TCP connection to Bill's control server."""

    def __init__(self):
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()
        self._ip = None
        self._port = None

    def connect(self, ip, port):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(5.0)
            self.sock.connect((ip, port))
            # Enable TCP keepalive
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            # Read welcome message
            welcome = self.sock.recv(1024).decode('utf-8', errors='ignore')
            self.connected = True
            self._ip = ip
            self._port = port
            return True, welcome.strip()
        except Exception as e:
            self.connected = False
            return False, str(e)

    def _reconnect(self):
        """Silently reconnect after a transient error."""
        if not self._ip:
            return False
        try:
            if self.sock:
                self.sock.close()
        except:
            pass
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(5.0)
            self.sock.connect((self._ip, self._port))
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            self.sock.recv(1024)  # consume welcome message
            self.connected = True
            return True
        except:
            self.connected = False
            return False

    def disconnect(self):
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
        self.sock = None
        self.connected = False

    def send_command(self, cmd):
        if not self.connected:
            # Try to reconnect before giving up
            if not self._reconnect():
                return "ERR: not connected"
        with self.lock:
            for attempt in range(2):
                try:
                    self.sock.sendall((cmd + "\n").encode('utf-8'))
                    self.sock.settimeout(10.0)
                    response = self.sock.recv(1024).decode('utf-8', errors='ignore')
                    return response.strip()
                except Exception as e:
                    if attempt == 0 and self._reconnect():
                        continue  # retry after reconnect
                    self.connected = False
                    return f"ERR: {e}"


class CameraStream:
    """MJPEG stream reader using raw HTTP (no OpenCV/ffmpeg - crash-proof)."""

    def __init__(self):
        self.running = False
        self.frame = None
        self.lock = threading.Lock()
        self._stream = None

    def start(self, url):
        if not HAS_CV2:
            return False
        self.running = True
        self._url = url
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()
        return True

    def _read_loop(self):
        while self.running:
            try:
                self._stream = urlopen(self._url, timeout=10)
                # Read and parse multipart MJPEG stream manually
                buf = b''
                while self.running:
                    chunk = self._stream.read(4096)
                    if not chunk:
                        break
                    buf += chunk
                    # Look for JPEG start (FFD8) and end (FFD9) markers
                    while True:
                        start = buf.find(b'\xff\xd8')
                        if start == -1:
                            buf = buf[-1:]  # keep last byte in case of split marker
                            break
                        end = buf.find(b'\xff\xd9', start + 2)
                        if end == -1:
                            break  # need more data
                        # Extract complete JPEG frame
                        jpeg_data = buf[start:end + 2]
                        buf = buf[end + 2:]
                        # Decode JPEG to numpy array
                        try:
                            import numpy as np
                            img_array = np.frombuffer(jpeg_data, dtype=np.uint8)
                            frame = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
                            if frame is not None:
                                frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                                frame_rgb = cv2.flip(frame_rgb, -1)
                                with self.lock:
                                    self.frame = frame_rgb
                        except:
                            pass
            except:
                pass
            # Reconnect after failure
            if self.running:
                time.sleep(1)

    def get_frame(self):
        with self.lock:
            return self.frame

    def stop(self):
        self.running = False
        if self._stream:
            try:
                self._stream.close()
            except:
                pass
            self._stream = None


class BillControlGUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Bill Control - ROBOTIS-OP2")
        self.root.configure(bg='#2b2b2b')
        self.root.resizable(True, True)

        self.conn = BillConnection()
        self.camera = CameraStream()
        self.walking = False
        self.face_rec = FaceRecognizer() if HAS_FACE else None
        self._face_frame_counter = 0
        self._greeted = {}  # name → last greeting timestamp
        self._head_pan = 0.0   # current head pan (GUI slider coords)
        self._head_tilt = 0.0  # current head tilt (GUI slider coords)
        self._face_tracking = False  # track detected people (via body) with head movement
        self._tracking_locked = False  # prevent head moves during greeting
        self.zoom_level = 0  # digital zoom level (0-3), see ZOOM_CROP_SCALES
        self._hog = None  # lazily-constructed HOG people detector, see _get_hog()

        # Auto-zoom-on-unknown-face state (see AUTO_ZOOM_* constants)
        self.auto_zoom_active = False       # True while auto-zoom is driving zoom_level
        self._auto_zoom_start_time = 0.0    # when the current auto-zoom sequence began
        self._auto_zoom_last_step_time = 0.0  # when zoom_level was last incremented
        self._auto_zoom_last_face_time = 0.0  # when a face (any) was last seen
        self._auto_zoom_recognized_time = None  # when the face became recognized (hold timer)

        self._build_ui()
        self._update_camera()
        self._update_battery()

    def _build_ui(self):
        # Style
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background='#2b2b2b')
        style.configure('TLabel', background='#2b2b2b', foreground='white')
        style.configure('TButton', padding=6)
        style.configure('Action.TButton', padding=8, font=('Segoe UI', 10))
        style.configure('DPad.TButton', padding=10, font=('Segoe UI', 12, 'bold'))
        style.configure('Connect.TButton', padding=6, font=('Segoe UI', 9, 'bold'))
        style.configure('Status.TLabel', background='#1e1e1e', foreground='#00ff00',
                        font=('Consolas', 9), padding=4)

        # Main layout
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Left: Camera
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

        # Camera display
        cam_label = ttk.Label(left_frame, text="Camera Feed", font=('Segoe UI', 11, 'bold'))
        cam_label.pack(pady=(0, 5))

        self.camera_canvas = tk.Canvas(left_frame, width=640, height=480, bg='black',
                                       highlightthickness=1, highlightbackground='#555')
        self.camera_canvas.pack(fill=tk.BOTH, expand=True)
        self.camera_canvas.create_text(320, 240, text="No Camera Feed",
                                       fill='#666', font=('Segoe UI', 14), tags='placeholder')

        # Right: Controls
        right_frame = ttk.Frame(main_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.Y, padx=(5, 0))

        # Connection section
        conn_frame = ttk.LabelFrame(right_frame, text="Connection", padding=10)
        conn_frame.pack(fill=tk.X, pady=(0, 10))

        ip_frame = ttk.Frame(conn_frame)
        ip_frame.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(ip_frame, text="IP:").pack(side=tk.LEFT)
        self.ip_entry = ttk.Entry(ip_frame, width=15)
        self.ip_entry.insert(0, BILL_IP)
        self.ip_entry.pack(side=tk.LEFT, padx=5)

        btn_frame = ttk.Frame(conn_frame)
        btn_frame.pack(fill=tk.X)
        self.connect_btn = ttk.Button(btn_frame, text="Connect", style='Connect.TButton',
                                       command=self._toggle_connection)
        self.connect_btn.pack(fill=tk.X)

        self.conn_status = ttk.Label(conn_frame, text="Disconnected", foreground='red')
        self.conn_status.pack(pady=(5, 0))

        # Battery section
        batt_frame = ttk.LabelFrame(right_frame, text="Battery", padding=10)
        batt_frame.pack(fill=tk.X, pady=(0, 10))

        self.batt_bar = ttk.Progressbar(batt_frame, length=200, mode='determinate')
        self.batt_bar.pack(fill=tk.X)
        self.batt_label = ttk.Label(batt_frame, text="-- V (--%%)", font=('Consolas', 9))
        self.batt_label.pack(pady=(3, 0))

        # Actions section
        action_frame = ttk.LabelFrame(right_frame, text="Actions", padding=10)
        action_frame.pack(fill=tk.X, pady=(0, 10))

        for i, (name, page) in enumerate(ACTIONS):
            btn = ttk.Button(action_frame, text=name, style='Action.TButton',
                           command=lambda n=name, p=page: self._send_action(p, n))
            btn.grid(row=i // 2, column=i % 2, padx=2, pady=2, sticky='ew')

        action_frame.columnconfigure(0, weight=1)
        action_frame.columnconfigure(1, weight=1)

        # Walking D-Pad section
        walk_frame = ttk.LabelFrame(right_frame, text="Walking (D-Pad)", padding=10)
        walk_frame.pack(fill=tk.X, pady=(0, 10))

        # D-Pad grid — press-and-hold: walk on press, stop on release
        dpad = ttk.Frame(walk_frame)
        dpad.pack()

        def bind_dpad(btn, x, y, a):
            btn.bind('<ButtonPress-1>', lambda e: self._walk(x, y, a))
            btn.bind('<ButtonRelease-1>', lambda e: self._walk_stop())

        # Turn left / Forward / Turn right
        self.btn_tl = ttk.Button(dpad, text="↶", style='DPad.TButton', width=3)
        self.btn_tl.grid(row=0, column=0, padx=2, pady=2)
        bind_dpad(self.btn_tl, *WALK_TURN_LEFT)

        self.btn_fwd = ttk.Button(dpad, text="▲", style='DPad.TButton', width=3)
        self.btn_fwd.grid(row=0, column=1, padx=2, pady=2)
        bind_dpad(self.btn_fwd, *WALK_FORWARD)

        self.btn_tr = ttk.Button(dpad, text="↷", style='DPad.TButton', width=3)
        self.btn_tr.grid(row=0, column=2, padx=2, pady=2)
        bind_dpad(self.btn_tr, *WALK_TURN_RIGHT)

        # Left / Stop / Right
        self.btn_left = ttk.Button(dpad, text="◀", style='DPad.TButton', width=3)
        self.btn_left.grid(row=1, column=0, padx=2, pady=2)
        bind_dpad(self.btn_left, *WALK_LEFT)

        self.btn_stop = ttk.Button(dpad, text="■", style='DPad.TButton', width=3,
                                    command=self._walk_stop)
        self.btn_stop.grid(row=1, column=1, padx=2, pady=2)

        self.btn_right = ttk.Button(dpad, text="▶", style='DPad.TButton', width=3)
        self.btn_right.grid(row=1, column=2, padx=2, pady=2)
        bind_dpad(self.btn_right, *WALK_RIGHT)

        # Backward
        self.btn_back = ttk.Button(dpad, text="▼", style='DPad.TButton', width=3)
        self.btn_back.grid(row=2, column=1, padx=2, pady=2)
        bind_dpad(self.btn_back, *WALK_BACKWARD)

        # Walk speed slider
        speed_frame = ttk.Frame(walk_frame)
        speed_frame.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(speed_frame, text="Speed:").pack(side=tk.LEFT)
        self.speed_var = tk.DoubleVar(value=15.0)
        self.speed_slider = ttk.Scale(speed_frame, from_=5, to=30,
                                       variable=self.speed_var, orient=tk.HORIZONTAL)
        self.speed_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        # Drift trim (manual angular bias correction, applied on top of
        # yaw_offset in config.ini). Default is 0 - an A/B walk test on
        # 2026-08-20 showed the previous +3.0 default caused Bill to drift
        # left after a few seconds of walking, while trim=0 walked straight
        # for the full test. Adjust here only if drift reappears.
        trim_frame = ttk.Frame(walk_frame)
        trim_frame.pack(fill=tk.X, pady=(5, 0))
        ttk.Label(trim_frame, text="Trim:").pack(side=tk.LEFT)
        self.trim_var = tk.DoubleVar(value=0.0)
        self.trim_slider = ttk.Scale(trim_frame, from_=-10, to=10,
                                      variable=self.trim_var, orient=tk.HORIZONTAL)
        self.trim_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        # Head control section
        head_frame = ttk.LabelFrame(right_frame, text="Head (Look)", padding=10)
        head_frame.pack(fill=tk.X, pady=(0, 10))

        # Pan slider (left/right)
        pan_frame = ttk.Frame(head_frame)
        pan_frame.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(pan_frame, text="Pan:").pack(side=tk.LEFT)
        self.head_pan_var = tk.DoubleVar(value=0.0)
        self.pan_slider = ttk.Scale(pan_frame, from_=-70, to=70,
                                     variable=self.head_pan_var, orient=tk.HORIZONTAL,
                                     command=lambda v: self._move_head())
        self.pan_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        # Tilt slider (up/down: left=down, right=up)
        tilt_frame = ttk.Frame(head_frame)
        tilt_frame.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(tilt_frame, text="Tilt:").pack(side=tk.LEFT)
        self.head_tilt_var = tk.DoubleVar(value=0.0)
        self.tilt_slider = ttk.Scale(tilt_frame, from_=-60, to=75,
                                      variable=self.head_tilt_var, orient=tk.HORIZONTAL,
                                      command=lambda v: self._move_head())
        self.tilt_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        # Center button
        ttk.Button(head_frame, text="Center", command=self._center_head).pack()

        # Zoom control (+/- buttons, not a slider - camera only exposes 4
        # discrete digital zoom levels: 0-3)
        zoom_frame = ttk.Frame(head_frame)
        zoom_frame.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(zoom_frame, text="Zoom:").pack(side=tk.LEFT)
        ttk.Button(zoom_frame, text="-", width=3,
                   command=lambda: self._zoom_adjust(-1)).pack(side=tk.LEFT, padx=(5, 2))
        self.zoom_value_label = ttk.Label(zoom_frame, text="0", width=4, anchor=tk.CENTER)
        self.zoom_value_label.pack(side=tk.LEFT)
        ttk.Button(zoom_frame, text="+", width=3,
                   command=lambda: self._zoom_adjust(1)).pack(side=tk.LEFT, padx=(2, 0))

        # Focus control (+/- buttons - manual focus override; first press
        # disables the camera's autofocus so manual steps actually stick).
        # "Auto" recovers autofocus if manual focus gets lost/blurry.
        focus_frame = ttk.Frame(head_frame)
        focus_frame.pack(fill=tk.X, pady=(5, 0))
        ttk.Label(focus_frame, text="Focus:").pack(side=tk.LEFT)
        ttk.Button(focus_frame, text="-", width=3,
                   command=lambda: self._focus_adjust(-64)).pack(side=tk.LEFT, padx=(5, 2))
        self.focus_value_label = ttk.Label(focus_frame, text="0", width=4, anchor=tk.CENTER)
        self.focus_value_label.pack(side=tk.LEFT)
        ttk.Button(focus_frame, text="+", width=3,
                   command=lambda: self._focus_adjust(64)).pack(side=tk.LEFT, padx=(2, 0))
        ttk.Button(focus_frame, text="Auto",
                   command=self._focus_auto).pack(side=tk.LEFT, padx=(8, 0))

        # Data Logger section
        log_frame = ttk.LabelFrame(right_frame, text="Data Logger", padding=10)
        log_frame.pack(fill=tk.X, pady=(0, 10))

        log_btn_frame = ttk.Frame(log_frame)
        log_btn_frame.pack(fill=tk.X)
        self.log_start_btn = ttk.Button(log_btn_frame, text="Start Log",
                                         command=self._log_start)
        self.log_start_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        self.log_stop_btn = ttk.Button(log_btn_frame, text="Stop Log",
                                        command=self._log_stop, state=tk.DISABLED)
        self.log_stop_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        log_btn_frame2 = ttk.Frame(log_frame)
        log_btn_frame2.pack(fill=tk.X, pady=(5, 0))
        self.log_download_btn = ttk.Button(log_btn_frame2, text="Download Log",
                                            command=self._log_download, state=tk.DISABLED)
        self.log_download_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(log_btn_frame2, text="Params",
                   command=self._log_params).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        self.log_status = ttk.Label(log_frame, text="Idle", foreground='gray')
        self.log_status.pack(pady=(5, 0))
        self._log_remote_path = None

        # Face Recognition section
        if HAS_FACE:
            face_frame = ttk.LabelFrame(right_frame, text="Face Recognition", padding=10)
            face_frame.pack(fill=tk.X, pady=(0, 10))

            self.face_enabled_var = tk.BooleanVar(value=False)
            self.face_toggle = ttk.Checkbutton(
                face_frame, text="Enable", variable=self.face_enabled_var,
                command=self._toggle_face_rec)
            self.face_toggle.pack(anchor=tk.W)

            self.face_track_var = tk.BooleanVar(value=False)
            self.face_track_toggle = ttk.Checkbutton(
                face_frame, text="Track people (move head)", variable=self.face_track_var,
                command=lambda: setattr(self, '_face_tracking', self.face_track_var.get()))
            self.face_track_toggle.pack(anchor=tk.W)

            self.face_status_label = ttk.Label(face_frame, text="Model not loaded",
                                                foreground='gray', font=('Consolas', 8))
            self.face_status_label.pack(anchor=tk.W, pady=(3, 5))

            enroll_row = ttk.Frame(face_frame)
            enroll_row.pack(fill=tk.X, pady=(0, 3))
            ttk.Label(enroll_row, text="Name:").pack(side=tk.LEFT)
            self.face_name_entry = ttk.Entry(enroll_row, width=12)
            self.face_name_entry.pack(side=tk.LEFT, padx=5)
            self.face_enroll_btn = ttk.Button(enroll_row, text="Enroll",
                                               command=self._enroll_face, state=tk.DISABLED)
            self.face_enroll_btn.pack(side=tk.LEFT)

            file_row = ttk.Frame(face_frame)
            file_row.pack(fill=tk.X, pady=(0, 3))
            self.face_file_btn = ttk.Button(file_row, text="Enroll from Photo...",
                                             command=self._enroll_from_file, state=tk.DISABLED)
            self.face_file_btn.pack(fill=tk.X)

            manage_row = ttk.Frame(face_frame)
            manage_row.pack(fill=tk.X)
            self.face_list_btn = ttk.Button(manage_row, text="List",
                                             command=self._list_faces)
            self.face_list_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
            self.face_remove_btn = ttk.Button(manage_row, text="Remove",
                                               command=self._remove_face)
            self.face_remove_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        # Status bar
        self.status_var = tk.StringVar(value="Ready - Click Connect to start")
        status_bar = ttk.Label(self.root, textvariable=self.status_var, style='Status.TLabel')
        status_bar.pack(fill=tk.X, side=tk.BOTTOM)

        # Keyboard bindings — press-and-hold: walk on key down, stop on key up
        self.root.bind('<KeyPress-Up>', lambda e: self._walk(*WALK_FORWARD))
        self.root.bind('<KeyRelease-Up>', lambda e: self._walk_stop())
        self.root.bind('<KeyPress-Down>', lambda e: self._walk(*WALK_BACKWARD))
        self.root.bind('<KeyRelease-Down>', lambda e: self._walk_stop())
        self.root.bind('<KeyPress-Left>', lambda e: self._walk(*WALK_LEFT))
        self.root.bind('<KeyRelease-Left>', lambda e: self._walk_stop())
        self.root.bind('<KeyPress-Right>', lambda e: self._walk(*WALK_RIGHT))
        self.root.bind('<KeyRelease-Right>', lambda e: self._walk_stop())
        self.root.bind('<KeyPress-q>', lambda e: self._walk(*WALK_TURN_LEFT))
        self.root.bind('<KeyRelease-q>', lambda e: self._walk_stop())
        self.root.bind('<KeyPress-e>', lambda e: self._walk(*WALK_TURN_RIGHT))
        self.root.bind('<KeyRelease-e>', lambda e: self._walk_stop())
        self.root.bind('<space>', lambda e: self._walk_stop())

    def _toggle_connection(self):
        if self.conn.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        ip = self.ip_entry.get().strip()
        self.status_var.set(f"Connecting to {ip}...")
        self.root.update()

        def do_connect():
            # Try the IP shown in the entry field first
            success, msg = self.conn.connect(ip, CONTROL_PORT)
            if success:
                self.root.after(0, lambda: self._on_connected(msg, ip))
                cam_url = f"http://{ip}:{CAMERA_PORT}/?action=stream"
                self.camera.start(cam_url)
            else:
                # Try the other IP as fallback
                fallback_ip = BILL_IP_WIFI if ip == BILL_IP_ETHERNET else BILL_IP_ETHERNET
                fallback_name = "WiFi" if fallback_ip == BILL_IP_WIFI else "Ethernet"
                primary_name = "Ethernet" if ip == BILL_IP_ETHERNET else "WiFi"
                self.root.after(0, lambda: self.status_var.set(
                    f"{primary_name} failed, trying {fallback_name} ({fallback_ip})..."))
                success2, msg2 = self.conn.connect(fallback_ip, CONTROL_PORT)
                if success2:
                    self.root.after(0, lambda: self._on_connected(msg2, fallback_ip))
                    cam_url = f"http://{fallback_ip}:{CAMERA_PORT}/?action=stream"
                    self.camera.start(cam_url)
                else:
                    self.root.after(0, lambda: self._on_connect_failed(
                        f"{primary_name} ({ip}): {msg} | {fallback_name} ({fallback_ip}): {msg2}"))

        threading.Thread(target=do_connect, daemon=True).start()

    def _on_connected(self, msg, ip=None):
        self.conn_status.configure(text="Connected", foreground='#00ff00')
        self.connect_btn.configure(text="Disconnect")
        via = "Ethernet" if ip == BILL_IP_ETHERNET else "WiFi"
        if ip:
            self.ip_entry.delete(0, tk.END)
            self.ip_entry.insert(0, ip)
        self.status_var.set(f"Connected via {via}: {msg}")

    def _on_connect_failed(self, msg):
        self.conn_status.configure(text="Failed", foreground='red')
        self.status_var.set(f"Connection failed: {msg}")

    def _disconnect(self):
        self.camera.stop()
        self.conn.disconnect()
        self.conn_status.configure(text="Disconnected", foreground='red')
        self.connect_btn.configure(text="Connect")
        self.status_var.set("Disconnected")

    def _send_action(self, page, name=None):
        if not self.conn.connected:
            self.status_var.set("Not connected!")
            return

        def do_action():
            self.root.after(0, lambda: self.status_var.set(f"Playing: {name}..."))
            # Play voice clip if mapped
            sound = ACTION_SOUNDS_BY_NAME.get(name)
            if sound:
                self.conn.send_command(f"SAY {sound}")
            # Special: head nod instead of motion page
            if page == -1:
                self.conn.send_command("HEAD 0.0 50.0")
                time.sleep(0.3)
                self.conn.send_command("HEAD 0.0 20.0")
                time.sleep(0.3)
                self.conn.send_command("HEAD 0.0 50.0")
                time.sleep(0.3)
                self.conn.send_command("HEAD 0.0 35.0")
                self.root.after(0, lambda: self.status_var.set("OK: introduction done"))
            else:
                resp = self.conn.send_command(f"ACTION {page}")
                self.root.after(0, lambda: self.status_var.set(resp))

        threading.Thread(target=do_action, daemon=True).start()

    def _walk(self, x, y, a):
        if not self.conn.connected:
            self.status_var.set("Not connected!")
            return

        speed = self.speed_var.get()
        trim = self.trim_var.get()
        # Scale by speed, apply drift trim (angular correction)
        scale = speed / 15.0
        wx, wy, wa = x * scale, y * scale, a * scale
        # Apply trim only when walking forward/backward (not pure turns)
        if abs(x) > 0 or abs(y) > 0:
            wa += trim

        def do_walk():
            resp = self.conn.send_command(f"WALK {wx:.1f} {wy:.1f} {wa:.1f}")
            self.root.after(0, lambda: self.status_var.set(resp))

        threading.Thread(target=do_walk, daemon=True).start()
        self.walking = True

    def _walk_stop(self):
        if not self.conn.connected:
            self.status_var.set("Not connected!")
            return

        def do_stop():
            resp = self.conn.send_command("WALK_STOP")
            self.root.after(0, lambda: self.status_var.set(resp))

        threading.Thread(target=do_stop, daemon=True).start()
        self.walking = False

    def _move_head(self):
        if not self.conn.connected:
            return
        pan = -self.head_pan_var.get()  # Invert pan (slider right = head right)
        tilt = self.head_tilt_var.get() + 35.0  # Offset: slider center = straight ahead

        def do_head():
            self.conn.send_command(f"HEAD {pan:.1f} {tilt:.1f}")

        threading.Thread(target=do_head, daemon=True).start()

    def _center_head(self):
        self.head_pan_var.set(0.0)
        self.head_tilt_var.set(0.0)
        self._move_head()

    def _zoom_adjust(self, delta):
        # Purely local digital (crop) zoom - no server round trip. The
        # camera's hardware "Zoom, Absolute" control is confirmed to be a
        # no-op on this hardware, so zoom is applied client-side in
        # _update_camera() via _apply_zoom() instead.
        # Manual input always takes priority over auto-zoom-on-unknown-face.
        self.auto_zoom_active = False
        self.zoom_level = max(0, min(3, self.zoom_level + delta))
        self.zoom_value_label.configure(text=str(self.zoom_level))

    def _focus_adjust(self, delta):
        if not self.conn.connected:
            return

        def do_focus():
            resp = self.conn.send_command(f"FOCUS {delta}")
            m = re.search(r"focus=(-?\d+)", resp)
            if m:
                value = m.group(1)
                self.root.after(0, lambda: self.focus_value_label.configure(text=value))
            else:
                self.root.after(0, lambda: self.status_var.set(resp))

        threading.Thread(target=do_focus, daemon=True).start()

    def _focus_auto(self):
        if not self.conn.connected:
            return

        def do_auto():
            resp = self.conn.send_command("FOCUS_AUTO")
            self.root.after(0, lambda: (
                self.focus_value_label.configure(text="auto"),
                self.status_var.set(resp)))

        threading.Thread(target=do_auto, daemon=True).start()

    # ---- Data Logger ----
    def _log_start(self):
        if not self.conn.connected:
            self.status_var.set("Not connected!")
            return

        def do_start():
            resp = self.conn.send_command("LOG_START")
            if resp and resp.startswith("OK:"):
                # Extract remote file path from response
                path = resp.split("OK: logging to ")[-1].strip()
                self._log_remote_path = path
                self.root.after(0, lambda: self._on_log_started(path))
            else:
                self.root.after(0, lambda: self.status_var.set(resp or "Log start failed"))

        threading.Thread(target=do_start, daemon=True).start()

    def _on_log_started(self, path):
        self.log_start_btn.configure(state=tk.DISABLED)
        self.log_stop_btn.configure(state=tk.NORMAL)
        self.log_download_btn.configure(state=tk.DISABLED)
        self.log_status.configure(text="Recording...", foreground='red')
        self.status_var.set(f"Logging to {path}")

    def _log_stop(self):
        if not self.conn.connected:
            return

        def do_stop():
            resp = self.conn.send_command("LOG_STOP")
            if resp and resp.startswith("OK:"):
                path = resp.split("OK: log saved to ")[-1].strip()
                self._log_remote_path = path
                self.root.after(0, lambda: self._on_log_stopped(path))
            else:
                self.root.after(0, lambda: self.status_var.set(resp or "Log stop failed"))

        threading.Thread(target=do_stop, daemon=True).start()

    def _on_log_stopped(self, path):
        self.log_start_btn.configure(state=tk.NORMAL)
        self.log_stop_btn.configure(state=tk.DISABLED)
        self.log_download_btn.configure(state=tk.NORMAL)
        self.log_status.configure(text="Saved", foreground='green')
        self.status_var.set(f"Log saved: {path}")

    def _log_download(self):
        if not self._log_remote_path:
            self.status_var.set("No log file to download")
            return

        ip = self.ip_entry.get().strip()
        remote = self._log_remote_path
        local_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        os.makedirs(local_dir, exist_ok=True)
        local = os.path.join(local_dir, os.path.basename(remote))

        def do_download():
            self.root.after(0, lambda: self.status_var.set("Downloading log..."))
            try:
                result = subprocess.run(
                    ["scp", "-o", "PubkeyAcceptedAlgorithms=+ssh-rsa",
                     "-o", "HostkeyAlgorithms=+ssh-rsa",
                     "-o", "StrictHostKeyChecking=no",
                     f"robotis@{ip}:{remote}", local],
                    capture_output=True, text=True, timeout=30
                )
                if result.returncode == 0:
                    self.root.after(0, lambda: self._on_log_downloaded(local))
                else:
                    self.root.after(0, lambda: self.status_var.set(
                        f"Download failed: {result.stderr.strip()}"))
            except Exception as e:
                self.root.after(0, lambda: self.status_var.set(f"Download error: {e}"))

        threading.Thread(target=do_download, daemon=True).start()

    def _on_log_downloaded(self, local_path):
        self.status_var.set(f"Log saved to {local_path}")
        self.log_status.configure(text=f"Downloaded", foreground='green')

    def _log_params(self):
        if not self.conn.connected:
            self.status_var.set("Not connected!")
            return

        def do_params():
            resp = self.conn.send_command("LOG_PARAMS")
            if resp:
                self.root.after(0, lambda: self._show_params(resp))
            else:
                self.root.after(0, lambda: self.status_var.set("No response"))

        threading.Thread(target=do_params, daemon=True).start()

    def _show_params(self, text):
        win = tk.Toplevel(self.root)
        win.title("Walking Parameters")
        win.geometry("450x350")
        txt = tk.Text(win, wrap=tk.WORD, font=('Consolas', 10))
        txt.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        txt.insert(tk.END, text)
        txt.configure(state=tk.DISABLED)

    def _apply_zoom(self, frame):
        """Center-crop the raw frame according to self.zoom_level. The
        final canvas resize step (later in _update_camera) stretches
        whatever size comes out of this back up to fill the display, which
        is what produces the visible "zoom in" effect."""
        if self.zoom_level <= 0:
            return frame
        h, w = frame.shape[:2]
        scale = ZOOM_CROP_SCALES.get(self.zoom_level, 1.0)
        new_w = max(1, int(w * scale))
        new_h = max(1, int(h * scale))
        x0 = (w - new_w) // 2
        y0 = (h - new_h) // 2
        return frame[y0:y0 + new_h, x0:x0 + new_w]

    def _update_camera(self):
        """Update camera display at ~30fps."""
        # If auto-zoom is active but no face has been seen in a while (the
        # unknown face walked off / detection thread stopped finding one),
        # zoom back out rather than staying zoomed in on empty space.
        if (self.auto_zoom_active
                and time.time() - self._auto_zoom_last_face_time > AUTO_ZOOM_LOST_FACE_TIMEOUT):
            self._reset_auto_zoom("Lost sight of face, zooming back out")

        if HAS_CV2:
            frame = self.camera.get_frame()
            if frame is not None:
                frame = self._apply_zoom(frame)
                # Run face recognition every 5th frame to stay responsive
                if (HAS_FACE and self.face_rec and self.face_rec.enabled
                        and self.face_rec.is_ready):
                    self._face_frame_counter += 1
                    if self._face_frame_counter >= 5:
                        self._face_frame_counter = 0
                        frame_copy = frame.copy()
                        threading.Thread(
                            target=self._face_detect_and_greet,
                            args=(frame_copy,), daemon=True).start()

                # Resize to fit canvas
                canvas_w = self.camera_canvas.winfo_width()
                canvas_h = self.camera_canvas.winfo_height()
                if canvas_w > 1 and canvas_h > 1:
                    img = Image.fromarray(frame)
                    # Draw face recognition overlays
                    if HAS_FACE and self.face_rec and self.face_rec.enabled:
                        results = self.face_rec.get_last_results()
                        if results:
                            draw = ImageDraw.Draw(img)
                            # Scale factors from original to display size
                            orig_h, orig_w = frame.shape[:2]
                            for bbox, name, score in results:
                                x1, y1, x2, y2 = bbox
                                color = "#00ff00" if name != "Unknown" else "#ff6600"
                                draw.rectangle([x1, y1, x2, y2], outline=color, width=2)
                                label = f"{name} ({score:.0%})" if name != "Unknown" else "Unknown"
                                # Text background
                                text_y = max(y1 - 16, 0)
                                draw.rectangle([x1, text_y, x1 + len(label) * 7, text_y + 14],
                                               fill=color)
                                draw.text((x1 + 2, text_y + 1), label, fill="black")

                    img = img.resize((canvas_w, canvas_h), Image.BILINEAR)
                    self._photo = ImageTk.PhotoImage(img)
                    self.camera_canvas.delete('all')
                    self.camera_canvas.create_image(0, 0, anchor=tk.NW, image=self._photo)

        self.root.after(66, self._update_camera)  # ~15fps (reduces CPU load)

    def _update_battery(self):
        """Poll battery level every 5 seconds."""
        if self.conn.connected:
            def poll():
                resp = self.conn.send_command("BATTERY")
                if resp.startswith("OK:"):
                    # Parse "OK: voltage=12.3 percent=85"
                    parts = resp.split()
                    voltage = 0.0
                    percent = 0
                    for p in parts:
                        if p.startswith("voltage="):
                            try: voltage = float(p.split("=")[1])
                            except: pass
                        elif p.startswith("percent="):
                            try: percent = int(p.split("=")[1])
                            except: pass
                    self.root.after(0, lambda: self._set_battery(voltage, percent))
            threading.Thread(target=poll, daemon=True).start()
        self.root.after(5000, self._update_battery)  # every 5 seconds

    def _set_battery(self, voltage, percent):
        """Update battery display."""
        self.batt_bar['value'] = percent
        self.batt_label.configure(text=f"{voltage:.1f}V ({percent}%)")
        if percent > 50:
            color = '#00ff00'
        elif percent > 20:
            color = '#ffaa00'
        else:
            color = '#ff0000'
        self.batt_label.configure(foreground=color)

    # ---- Face Recognition ----
    def _toggle_face_rec(self):
        if not HAS_FACE or not self.face_rec:
            return
        enabled = self.face_enabled_var.get()
        if enabled:
            if not self.face_rec.is_ready:
                self.face_status_label.configure(text="Loading model...", foreground='yellow')
                self.face_toggle.configure(state=tk.DISABLED)

                def on_loaded(success, error):
                    def update():
                        self.face_toggle.configure(state=tk.NORMAL)
                        if success:
                            self.face_rec.enabled = True
                            self.face_enroll_btn.configure(state=tk.NORMAL)
                            self.face_file_btn.configure(state=tk.NORMAL)
                            self.face_status_label.configure(text="Active", foreground='#00ff00')
                        else:
                            self.face_enabled_var.set(False)
                            self.face_status_label.configure(
                                text=f"Load failed: {error}", foreground='red')
                    self.root.after(0, update)

                self.face_rec.start_loading(callback=on_loaded)
            else:
                self.face_rec.enabled = True
                self.face_enroll_btn.configure(state=tk.NORMAL)
                self.face_file_btn.configure(state=tk.NORMAL)
                self.face_status_label.configure(text="Active", foreground='#00ff00')
        else:
            self.face_rec.enabled = False
            self.face_rec.clear_results()
            self.face_enroll_btn.configure(state=tk.DISABLED)
            self.face_file_btn.configure(state=tk.DISABLED)
            self.face_status_label.configure(text="Disabled", foreground='gray')

    def _face_detect_and_greet(self, frame_rgb):
        """Run face detection/recognition for identification, greetings,
        and auto-zoom (unchanged). Head steering always uses body tracking
        instead of the face bbox - tracking a face directly caused erratic,
        darty head movement (a small bbox turns small position jitter into
        large angular corrections); a body is a bigger, steadier target."""
        results = self.face_rec.detect_and_recognize(frame_rgb)
        if not self.conn.connected:
            return

        # --- Body Tracking: always steers the head, regardless of whether
        # a face was found this cycle. Runs continuously until the person
        # is identified, per the greeting logic below (which is unaffected).
        self._body_track(frame_rgb)

        if not results:
            return

        now = time.time()
        self._auto_zoom_last_face_time = now

        # Pick the largest detected face (most prominent person)
        largest = max(results, key=lambda r: (r[0][2] - r[0][0]) * (r[0][3] - r[0][1]))
        bbox, name, score = largest
        face_w = bbox[2] - bbox[0]

        # --- Auto-zoom: gradually zoom in on an unknown face to help
        # recognize it (both visually for the operator and for the
        # recognizer, since it runs on this same zoomed-in frame next time).
        if name == "Unknown" and face_w < AUTO_ZOOM_MIN_FACE_WIDTH:
            self._auto_zoom_recognized_time = None
            if self.zoom_level == 0 and not self.auto_zoom_active:
                self.auto_zoom_active = True
                self._auto_zoom_start_time = now
                self._auto_zoom_last_step_time = 0.0  # force an immediate first step
            if self.auto_zoom_active:
                if self.zoom_level < 3 and (now - self._auto_zoom_last_step_time) >= AUTO_ZOOM_STEP_INTERVAL:
                    self.zoom_level += 1
                    self._auto_zoom_last_step_time = now
                    lvl = self.zoom_level
                    self.root.after(0, lambda lvl=lvl: (
                        self.zoom_value_label.configure(text=str(lvl)),
                        self.status_var.set(f"Zooming in to identify face... ({lvl}/3)")))
                elif self.zoom_level >= 3 and (now - self._auto_zoom_start_time) >= AUTO_ZOOM_GIVEUP_TIMEOUT:
                    self._reset_auto_zoom("Could not recognize face, zooming back out")
        elif self.auto_zoom_active and name != "Unknown":
            # Recognized while auto-zoom was in progress: hold briefly so
            # the operator can see the result, then zoom back out.
            if self._auto_zoom_recognized_time is None:
                self._auto_zoom_recognized_time = now
            elif now - self._auto_zoom_recognized_time >= AUTO_ZOOM_RECOGNIZED_HOLD:
                self._reset_auto_zoom(f"Recognized {name}, zooming back out")

        # --- Greeting: if face is recognized and centered enough ---
        if name != "Unknown" and name in FACE_GREETINGS:
            last = self._greeted.get(name, 0)
            if now - last >= FACE_GREETING_COOLDOWN:
                self._greeted[name] = now
                mp3, action_page = FACE_GREETINGS[name]
                self.root.after(0, lambda n=name: self.status_var.set(f"Greeting {n}!"))
                # Say greeting, then play action with tracking paused
                self.conn.send_command(f"SAY {mp3}")
                self._tracking_locked = True  # pause tracking during action
                # Center head BEFORE wave to prevent CoG shift instability
                self._head_pan = 0.0
                self._head_tilt = 0.0
                self.conn.send_command("HEAD 0 35")
                self.root.after(0, lambda: (
                    self.head_pan_var.set(0), self.head_tilt_var.set(0)))
                def _delayed_action(page=action_page):
                    time.sleep(1.5)  # let head settle + greeting audio start
                    self.conn.send_command(f"ACTION {page}")
                    time.sleep(3.0)  # wait for action to finish
                    self._tracking_locked = False  # resume tracking
                threading.Thread(target=_delayed_action, daemon=True).start()

    def _steer_head_toward(self, cx, cy, frame_w, frame_h):
        """Proportional head-steering logic used by body tracking. (cx, cy)
        is the point to center the head on, in the same pixel coordinate
        space as frame_w/frame_h."""
        if not self._face_tracking or self._tracking_locked:
            return

        frame_cx = frame_w / 2.0
        frame_cy = frame_h / 2.0

        err_x = cx - frame_cx  # positive = target is to the right
        err_y = cy - frame_cy  # positive = target is below center

        # Rescale error into the reference pixel space the gains/deadzone
        # were tuned against (see HEAD_TRACK_REFERENCE_W/H), so tracking
        # stays correctly calibrated whether frame_w/h is the full capture
        # resolution, a zoom crop, or the downscaled body-detection frame.
        err_x *= HEAD_TRACK_REFERENCE_W / frame_w
        err_y *= HEAD_TRACK_REFERENCE_H / frame_h

        if abs(err_x) > HEAD_TRACK_DEADZONE or abs(err_y) > HEAD_TRACK_DEADZONE:
            # Adjust head position (pan: positive _head_pan → cmd_pan negative → head right)
            # err_x positive = target right of center = need to pan head right = increase _head_pan
            pan_adj = err_x * HEAD_TRACK_PAN_GAIN
            tilt_adj = -err_y * HEAD_TRACK_TILT_GAIN

            self._head_pan = max(-70, min(70, self._head_pan + pan_adj))
            self._head_tilt = max(-60, min(75, self._head_tilt + tilt_adj))

            # Send head command (apply same transforms as _move_head)
            cmd_pan = -self._head_pan
            cmd_tilt = self._head_tilt + 35.0
            self.conn.send_command(f"HEAD {cmd_pan:.1f} {cmd_tilt:.1f}")

            # Update GUI sliders on main thread
            self.root.after(0, lambda p=self._head_pan, t=self._head_tilt: (
                self.head_pan_var.set(p), self.head_tilt_var.set(t)))

    def _get_hog(self):
        """Lazily construct and cache the HOG people detector (lightweight,
        bundled with OpenCV - no model download needed)."""
        if self._hog is None:
            import cv2 as _cv2
            hog = _cv2.HOGDescriptor()
            hog.setSVMDetector(_cv2.HOGDescriptor_getDefaultPeopleDetector())
            self._hog = hog
        return self._hog

    def _detect_largest_body(self, frame_rgb):
        """Detect the largest person's body in the frame using HOG.
        Returns (x1, y1, x2, y2) in frame_rgb's own coordinate space, or
        None if no person is detected."""
        import cv2 as _cv2
        h, w = frame_rgb.shape[:2]
        working_w = min(w, BODY_TRACK_WORKING_WIDTH)
        scale = working_w / float(w)
        working_h = max(1, int(h * scale))
        small = _cv2.resize(frame_rgb, (working_w, working_h), interpolation=_cv2.INTER_LINEAR)

        boxes, weights = self._get_hog().detectMultiScale(
            small, winStride=(8, 8), padding=(8, 8), scale=1.05)
        if len(boxes) == 0:
            return None

        # Pick the largest box by area (most prominent/closest person)
        idx = max(range(len(boxes)), key=lambda i: boxes[i][2] * boxes[i][3])
        x, y, bw, bh = boxes[idx]

        # Rescale back to the original (un-downscaled) frame's coordinates
        inv = 1.0 / scale
        return (x * inv, y * inv, (x + bw) * inv, (y + bh) * inv)

    def _body_track(self, frame_rgb):
        """Fallback tracking used when no face is detected: follow a
        person's body so Bill keeps facing them until they're close/aligned
        enough for face recognition to take over. Gated by the same "Track
        faces" checkbox as face tracking (checked inside _steer_head_toward)."""
        if not self._face_tracking or self._tracking_locked:
            return
        bbox = self._detect_largest_body(frame_rgb)
        if bbox is None:
            return
        x1, y1, x2, y2 = bbox
        frame_h, frame_w = frame_rgb.shape[:2]
        body_cx = (x1 + x2) / 2.0
        # Aim tilt near the top of the body box (~head/upper-torso area)
        # rather than its vertical center, so the head trends toward
        # eye-level as the person gets closer instead of aiming at their waist.
        body_cy = y1 + (y2 - y1) * BODY_TRACK_HEAD_BIAS
        self._steer_head_toward(body_cx, body_cy, frame_w, frame_h)

    def _reset_auto_zoom(self, message=None):
        """Cancel any in-progress auto-zoom-on-unknown-face and return to
        normal (0) zoom. Safe to call from a background thread."""
        self.auto_zoom_active = False
        self.zoom_level = 0
        self._auto_zoom_recognized_time = None

        def _apply():
            self.zoom_value_label.configure(text="0")
            if message:
                self.status_var.set(message)

        self.root.after(0, _apply)

    def _enroll_face(self):
        if not HAS_FACE or not self.face_rec or not self.face_rec.is_ready:
            return
        name = self.face_name_entry.get().strip()
        if not name:
            self.status_var.set("Enter a name before enrolling")
            return
        frame = self.camera.get_frame()
        if frame is None:
            self.status_var.set("No camera frame available")
            return

        def do_enroll():
            success, msg = self.face_rec.enroll_face(frame.copy(), name)
            self.root.after(0, lambda: self.status_var.set(msg))

        threading.Thread(target=do_enroll, daemon=True).start()

    def _enroll_from_file(self):
        if not HAS_FACE or not self.face_rec or not self.face_rec.is_ready:
            return
        name = self.face_name_entry.get().strip()
        if not name:
            self.status_var.set("Enter a name before enrolling")
            return
        paths = filedialog.askopenfilenames(
            title=f"Select photo(s) of {name}",
            filetypes=[("Images", "*.jpg *.jpeg *.png *.bmp *.webp"), ("All files", "*.*")],
        )
        if not paths:
            return

        def do_enroll():
            ok_count = 0
            last_msg = ""
            for p in paths:
                success, msg = self.face_rec.enroll_from_file(p, name)
                if success:
                    ok_count += 1
                last_msg = msg
            summary = f"Enrolled {ok_count}/{len(paths)} photo(s) for '{name}'"
            if ok_count < len(paths):
                summary += f" (last error: {last_msg})"
            self.root.after(0, lambda: self.status_var.set(summary))

        threading.Thread(target=do_enroll, daemon=True).start()

    def _list_faces(self):
        if not HAS_FACE or not self.face_rec:
            return
        enrolled = self.face_rec.list_enrolled()
        if not enrolled:
            self.status_var.set("No faces enrolled")
            return
        win = tk.Toplevel(self.root)
        win.title("Enrolled Faces")
        win.geometry("250x200")
        txt = tk.Text(win, wrap=tk.WORD, font=('Consolas', 10))
        txt.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        for name, count in enrolled:
            txt.insert(tk.END, f"{name}: {count} sample(s)\n")
        txt.configure(state=tk.DISABLED)

    def _remove_face(self):
        if not HAS_FACE or not self.face_rec:
            return
        name = self.face_name_entry.get().strip()
        if not name:
            self.status_var.set("Enter the name to remove")
            return
        if self.face_rec.remove_person(name):
            self.status_var.set(f"Removed '{name}'")
        else:
            self.status_var.set(f"'{name}' not found")

    def run(self):
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.mainloop()

    def _on_close(self):
        self.camera.stop()
        self.conn.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    if not HAS_CV2:
        print("WARNING: opencv-python and pillow not installed.")
        print("Camera stream will not work. Install with:")
        print("  pip install opencv-python pillow")
        print()

    app = BillControlGUI()
    app.run()
