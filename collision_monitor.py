#!/usr/bin/env python3
"""
ENG 003 - Bike Collision Warning System (Mac monitor + Raspberry Pi headless).

Same code runs in two modes:
  * Mac:  live monitor window + simulated helmet beeps through the speakers.
  * Pi:   --headless, started by systemd at boot, no screen/keyboard/mouse;
          reads the MPU-6050 gyro (--imu) and sends packets to the helmet
          Arduino over Bluetooth (--bt <HC-05 MAC>). See pi/README.md.

Runs the same pipeline as the Pi design guide, but on a Mac:
  cameras (USB / built-in / iPhone Continuity) -> YOLO tracking ->
  bearing + bearing rate -> looming (tau) -> collision test ->
  debounce -> per-side alert level -> hold -> packet "A,..."

and shows everything in a monitor window: both camera feeds, boxes, track
IDs, theta-dot, tau, HIT/PASS verdicts, the alert level per side, and the
exact packet that would go to the helmet.

The helmet is simulated through your Mac speakers in stereo (left beeps in
the left ear, right in the right), using the same pitch/on/off table and the
same alternate-if-both + 500 ms failsafe logic as the Arduino sketch.
If you plug in the real helmet Arduino (USB or paired HC-05), pass --serial
and the packets go to it too.

Examples
  python collision_monitor.py --list-cams
  python collision_monitor.py --left arducam --right arducam   # pick by name
  python collision_monitor.py --left 0                 # one camera only
  python collision_monitor.py --left clip.mp4 --right none
  python collision_monitor.py --left 0 --right 1 --serial /dev/cu.usbserial-110
  # Raspberry Pi, no screen:
  python collision_monitor.py --headless --left arducam --right arducam --imu --bt 98:D3:31:F5:12:34

Keys in the monitor window:  q/Esc quit   m mute/unmute   r reset tracks
"""
import argparse
import csv
import glob
import math
import os
import platform
import socket
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
from ultralytics import YOLO

# ---------------------------------------------------------------- settings --
VEHICLES = [1, 2, 3, 5, 7]      # COCO: bicycle, car, motorcycle, bus, truck
PERSON = 0                      # used for on-foot bench tests (guide step 4)
TAU_WARN = 4.0                  # s  - threat only if tau below this
MARGIN = 0.08                   # rad - safety margin (guide starts at 0.05; a bit
                                #       more because box-centre jitter is a few degrees)
CLOSE_FRAC = 0.5                # box wider than this fraction of frame = very close
EDGE_PX = 12                    # px - box this close to the frame edge is cut off
LATCH = 1.0                     # s - max time to keep warning for a close-up threat
MIN_BOX = 0.18                  # ignore boxes smaller than this fraction of the frame
                                # (both width and height): far-away background people
GROW_T = 4.0                    # growth must be this many std-errors above zero
RISE = 1.15                     # ...and size must be 15% above its median of the last
RISE_WINDOW = 2.0               #    2 s (someone standing still never gets there)
EDGE_ZONE = 0.07                # outer 7% of the frame each side: don't start warnings
MIN_AGE = 0.6                   # s  - a track must exist this long before it can warn
SIDE_EDGE = 0.05                # box within 5% of left/right edge = partly out of view
MIN_SPAN = 0.25                 # s  - need this much history before judging a track
HIST_WINDOW = 0.5               # s  - keep ~1 s of history per track
MIN_SAMPLES = 5                 # need this many samples before fitting
DROP_AFTER = 0.5                # s  - forget tracks unseen this long
DEBOUNCE = 2                    # passes a threat must hold before it counts
HOLD = 0.3                      # s  - keep beeping after threat clears
FRAME_W, FRAME_H = 640, 480
CAM_FPS = 15                    # Linux/Pi: frames/s asked from each USB camera
START_GAP = 2.0                 # s between starting cameras (avoids a power spike)

# level -> (Hz, on ms, off ms), from the guide's alert table
LEVELS = {0: (0, 0, 0), 1: (1800, 100, 500), 2: (2500, 100, 200), 3: (3200, 60, 60)}
LEVEL_NAME = {0: "CLEAR", 1: "CAUTION", 2: "WARNING", 3: "DANGER"}
LEVEL_BGR = {0: (90, 170, 60), 1: (0, 200, 255), 2: (0, 120, 255), 3: (0, 0, 230)}


def tau_to_level(tau):
    if tau is None or tau >= TAU_WARN:
        return 0
    if tau >= 2.5:
        return 1
    if tau >= 1.5:
        return 2
    return 3


def make_packet(level_l, level_r):
    l, r = LEVELS[level_l], LEVELS[level_r]
    return "A,%d,%d,%d,%d,%d,%d\n" % (*l, *r)


# ------------------------------------------------------------------ sources --
class Source:
    """A live camera (threaded, so we always get the newest frame) or a video
    file (read frame by frame, timed by the file's own clock).
    spec: camera index ('0'), Linux device path ('/dev/v4l/by-path/...'),
          Pi CSI camera ('csi0' / 'csi1'), or a video file path."""

    RECONNECT_AFTER = 2.0          # s without frames before we try to reopen

    def __init__(self, spec, name=None, nth=0):
        self.spec = str(spec)
        self.name, self.nth = name, nth  # e.g. ("arducam", 1) = 2nd Arducam
        self.kind = ("csi" if self.spec.lower().startswith("csi") else
                     "file" if os.path.isfile(self.spec) else "cam")
        self.is_file = self.kind == "file"
        self.fps = 30.0
        self.cap = self.picam = None
        self._open(self.spec)
        if self.kind == "file":
            self.fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        self.idx = 0
        self.frame, self.t = None, None
        self.started = time.monotonic()
        self.status = "starting"
        self.lock = threading.Lock()
        self.alive = True
        if not self.is_file:
            threading.Thread(target=self._grab_loop, daemon=True).start()

    def _open(self, spec):
        if self.kind == "csi":                     # Raspberry Pi camera module
            from picamera2 import Picamera2
            self.picam = Picamera2(int(spec[3:] or 0))
            cfg = self.picam.create_video_configuration(
                main={"size": (FRAME_W, FRAME_H), "format": "RGB888"})
            self.picam.configure(cfg)
            self.picam.start()
            return
        if self.kind == "file":
            self.cap = cv2.VideoCapture(spec)
        elif sys.platform.startswith("linux"):
            self.cap = cv2.VideoCapture(int(spec) if spec.isdigit() else spec, cv2.CAP_V4L2)
            # MJPEG: two uncompressed 640x480 streams don't fit on one USB 2 bus
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            # the loop only uses ~10 frames/s: asking the camera for 15 instead
            # of 30 halves the USB traffic and JPEG decoding on the Pi
            self.cap.set(cv2.CAP_PROP_FPS, CAM_FPS)
        else:
            self.cap = cv2.VideoCapture(int(spec) if spec.isdigit() else spec)
        if self.kind == "cam":
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
        if not self.cap.isOpened() and self.kind == "file":
            raise RuntimeError(f"could not open video '{spec}'")

    def _read_raw(self):
        if self.picam is not None:
            return True, self.picam.capture_array()
        return self.cap.read()

    def _release(self):
        try:
            if self.picam is not None:
                self.picam.stop()
                self.picam.close()
                self.picam = None
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass

    def _current_spec(self):
        """Where our camera is right now (numbers shift when cameras drop out)."""
        if not self.name:
            return self.spec
        hits = [sp for n, sp in camera_list() if self.name.lower() in n.lower()]
        return hits[self.nth] if self.nth < len(hits) else None

    def _grab_loop(self):
        last_ok = time.monotonic()
        while self.alive:
            try:
                ok, f = self._read_raw()
            except Exception:
                ok, f = False, None
            if ok and f is not None:
                last_ok = time.monotonic()
                with self.lock:
                    self.frame, self.t = f, last_ok
                self.status = "ok"
                continue
            time.sleep(0.02)
            if time.monotonic() - last_ok > self.RECONNECT_AFTER:
                # camera stopped sending: drop it and keep trying to reopen
                self.status = "disconnected - reconnecting"
                self._release()
                spec = self._current_spec()
                if spec is not None:
                    print(f"[{self.name or self.spec}] reconnecting as {spec}", flush=True)
                    self.spec = str(spec)
                    try:
                        self._open(self.spec)
                    except Exception as e:
                        print(f"[{self.name or self.spec}] reopen failed: {e}", flush=True)
                last_ok = time.monotonic()  # give it RECONNECT_AFTER to start

    def stale(self):
        """Seconds since the last real frame (live cameras only)."""
        if self.is_file:
            return 0.0
        return time.monotonic() - (self.t or self.started)

    def read(self):
        """Returns (frame resized to FRAME_W x FRAME_H, timestamp) or (None, None)."""
        if self.is_file:
            ok, f = self.cap.read()
            if not ok:                                   # loop the clip
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, f = self.cap.read()
                if not ok:
                    return None, None
            self.idx += 1
            t = self.idx / self.fps
        else:
            with self.lock:
                f, t = self.frame, self.t
            if f is None:
                return None, None
            f = f.copy()
        if f.shape[1] != FRAME_W or f.shape[0] != FRAME_H:
            f = cv2.resize(f, (FRAME_W, FRAME_H))
        return f, t

    def close(self):
        self.alive = False
        self._release()


def camera_list():
    """[(name, spec)] for every camera, in a stable order.
    macOS: OpenCV numbers cameras sorted by AVFoundation uniqueID (which for
           USB cams encodes the port); spec is that index.
    Linux / Pi: one entry per USB camera, ordered by the USB port it is plugged
           into (/dev/v4l/by-path), so left/right stay put across reboots as
           long as each camera stays in its port; spec is that device path."""
    if sys.platform == "darwin":
        try:
            import AVFoundation as AV
            devs = AV.AVCaptureDevice.devicesWithMediaType_(AV.AVMediaTypeVideo)
            devs = sorted(devs, key=lambda d: str(d.uniqueID()))
            return [(str(d.localizedName()), str(i)) for i, d in enumerate(devs)]
        except Exception:
            return []
    out = []
    for path in sorted(glob.glob("/dev/v4l/by-path/*-video-index0")):
        node = os.path.basename(os.path.realpath(path))
        try:
            name = open(f"/sys/class/video4linux/{node}/name").read().strip()
        except OSError:
            name = node
        if "usb" in path:                 # skip the Pi's internal ISP/codec nodes
            out.append((name, path))
    return out


def camera_names():
    return [n for n, _ in camera_list()]


def resolve_specs(specs):
    """Turn names like 'arducam' into camera indices. Repeating the same name
    (e.g. --left arducam --right arducam) picks the 1st, then 2nd match."""
    cams = camera_list()
    names = [n for n, _ in cams]
    used, out = set(), []
    for spec in specs:
        s = str(spec)
        if s.lower() == "none" or s.isdigit() or os.path.exists(s) or s.lower().startswith("csi"):
            out.append((s, None, 0))
            continue
        if "/" in s or s.lower().endswith((".mp4", ".mov", ".avi")):
            sys.exit(f"Video or device not found: {s}")
        matches = [i for i, n in enumerate(names) if s.lower() in n.lower() and i not in used]
        if not matches:
            need = sum(str(x).lower() == s.lower() for x in specs)
            have = sum(s.lower() in n.lower() for n in names)
            raise CameraMissing(f"Need {need} camera(s) named like '{s}' but only {have} found. "
                                f"Cameras found: {names or 'none'}. "
                                "Re-plug the missing one (directly, not through a hub).")
        nth = sum(1 for i in used if s.lower() in names[i].lower())
        used.add(matches[0])
        print(f"  '{s}' -> {cams[matches[0]][1]} ({names[matches[0]]})", flush=True)
        out.append((cams[matches[0]][1], s, nth))
    return out


class CameraMissing(Exception):
    pass


def list_cameras(max_idx=6):
    if sys.platform.startswith("linux"):
        print("USB cameras (in port order):")
        for n, sp in camera_list():
            print(f"  {n:30s} {sp}")
        print("Pi CSI cameras: use --left csi0 --right csi1")
        return
    print("Probing camera indices (macOS may ask for camera permission)...")
    names = camera_names()
    for i in range(max_idx):
        cap = cv2.VideoCapture(i)
        ok = cap.isOpened() and cap.read()[0]
        if ok:
            w, h = int(cap.get(3)), int(cap.get(4))
            name = names[i] if i < len(names) else "?"
            print(f"  camera {i}: OK  {w}x{h}  {name}")
        cap.release()


# --------------------------------------------------------------- the maths --
class Camera:
    """Intrinsics for bearing(). Uses a fisheye calibration file if given,
    otherwise a pinhole model built from the horizontal field of view."""

    def __init__(self, mount_deg, hfov_deg, calib=None):
        self.mount = math.radians(mount_deg)
        self.K = self.D = None
        if calib:
            d = np.load(calib)
            self.K, self.D = d["K"].astype(np.float64), d["D"].astype(np.float64)
            self.fx, self.cx = float(self.K[0, 0]), float(self.K[0, 2])
        else:
            self.fx = (FRAME_W / 2) / math.tan(math.radians(hfov_deg) / 2)
            self.cx = FRAME_W / 2

    def bearing(self, u, v):
        if self.K is not None:  # undistort the box centre first
            pt = np.array([[[u, v]]], dtype=np.float64)
            x = cv2.fisheye.undistortPoints(pt, self.K, self.D)[0, 0, 0]
            return math.atan(x) + self.mount
        return math.atan((u - self.cx) / self.fx) + self.mount


class Track:
    def __init__(self):
        self.h = deque()           # (t, theta, w, h, side_clipped, tb_clipped)
        self.last_seen = 0.0
        self.streak = 0            # consecutive threat passes (debounce)
        self.cls = ""
        self.box = None
        self.theta_rate = None
        self.tau = None
        self.drift = self.allow = None   # collision test numbers, rad
        self.last_threat = -1e9    # time this track was last a confirmed threat
        self.threat_tau = None
        self.threat_theta = None   # bearing when it was confirmed
        self.threat_allow = None
        self.u_now = FRAME_W / 2    # latest box-centre x, px
        self.first_seen = None
        self.long = deque()        # (t, w, h) over RISE_WINDOW
        self.verdict = "new"       # new / receding / pass / far / threat? / THREAT / CLOSE


def _growth(t, size, ok):
    """Slope of ln(size) vs time using only unclipped samples (= 1/tau), and
    how many standard errors that slope is from zero (its t-statistic)."""
    n = int(ok.sum())
    if n < 4 or np.ptp(t[ok]) < 0.2:
        return None
    x, y = t[ok], np.log(np.maximum(size[ok], 1.0))
    slope, icpt = np.polyfit(x, y, 1)
    resid = y - (slope * x + icpt)
    se = np.sqrt((resid @ resid) / max(n - 2, 1) / max(((x - x.mean()) ** 2).sum(), 1e-9))
    return slope, slope / max(se, 1e-9)


def analyse(track, t_now, yaw, fx):
    """Fit bearing rate and tau over the history, apply the collision test."""
    while track.h and t_now - track.h[0][0] > HIST_WINDOW:
        track.h.popleft()
    if len(track.h) < MIN_SAMPLES:
        track.verdict, track.tau, track.theta_rate = "new", None, None
        track.streak = 0
        return False
    t, th, w, h, side_clip, tb_clip = map(np.array, zip(*track.h))
    t = t - t[0]
    if np.ptp(t) < MIN_SPAN or t_now - track.first_seen < MIN_AGE:   # too young to judge
        track.verdict, track.tau, track.theta_rate, track.streak = "new", None, None, 0
        return False
    w_now = w[-1]
    edge_now = bool(side_clip[-1]) or not (EDGE_ZONE < track.u_now / FRAME_W < 1 - EDGE_ZONE)

    # Close-range latch: once a confirmed threat gets so close that its box is
    # cut off by the frame or fills it, size can't grow any more, so keep
    # warning (counting tau down) instead of going quiet right before impact.
    # Only for real close-ups (box very wide or cut off at a side edge -- not
    # top/bottom, which happens to any standing person near a low camera), only
    # until the predicted impact time, and released as soon as the bearing
    # swings away from where it was when the threat was confirmed (= passing).
    since = t_now - track.last_threat
    close = w_now > CLOSE_FRAC * FRAME_W or bool(side_clip[-1])
    if track.threat_tau is not None and since < min(LATCH, track.threat_tau + 0.5) and close:
        if abs(th[-1] - track.threat_theta) < track.threat_allow:
            track.tau = max(0.2, track.threat_tau - since)
            track.verdict = "CLOSE"
            return True
        track.last_threat = -1e9      # it swung away: it's passing, drop the latch

    # bearing rate (box centre is unreliable when cut off at a side edge)
    # If the box touched a side edge at any point in the window, part of the
    # object is (or just was) off-screen: it's entering or leaving, and both
    # its size and its bearing are unreliable. Never START a warning then.
    if side_clip.any():
        track.verdict, track.tau, track.theta_rate, track.streak = "edge", None, None, 0
        return False
    theta_rate = np.polyfit(t, th, 1)[0] + yaw   # rad/s, turning removed
    track.theta_rate = theta_rate

    # looming: average the growth of width and height, each using only
    # samples where that side of the box isn't cut off by the frame
    gs = [g for g in (_growth(t, w, np.ones(len(t), bool)),
                      _growth(t, h, ~tb_clip.astype(bool))) if g is not None]
    if not gs:
        track.verdict, track.tau, track.streak = "clipped", None, 0
        return False
    # A real approach makes the box grow in BOTH width and height. Someone
    # stepping into view (or standing up, or turning) grows in one direction
    # only, so take the smaller of the two growth rates when both are usable.
    growth = float(min(g[0] for g in gs))
    if growth <= 0:
        track.verdict, track.tau, track.streak = "receding", None, 0
        return False
    tau = 1.0 / growth
    track.tau = tau

    # collision test: bearing drift before impact < half the angular width + margin
    alpha = w_now / fx
    track.drift, track.allow = abs(theta_rate) * tau, alpha / 2 + MARGIN
    if track.drift >= track.allow:
        track.verdict, track.streak = "pass", 0
        return False
    if tau >= TAU_WARN:
        track.verdict, track.streak = "far", 0
        return False
    track.streak += 1
    if track.streak < DEBOUNCE:
        track.verdict = "threat?"
        return False
    track.verdict = "THREAT"
    track.last_threat, track.threat_tau = t_now, tau
    track.threat_theta, track.threat_allow = th[-1], track.allow
    return True


# ------------------------------------------------------------- gyro (Pi) --
class IMU:
    """MPU-6050 on the Pi's I2C bus (VCC 3.3V, GND, SDA GPIO2, SCL GPIO3).
    Returns the bike's yaw rate in rad/s with the at-rest offset removed.
    If the sensor isn't there, it says so once and returns 0 (no correction)."""

    ADDR, PWR, GYRO_X = 0x68, 0x6B, 0x43
    AXES = {"x": 0, "y": 2, "z": 4}

    def __init__(self, axis="z", sign=1.0, bus=1):
        self.ok, self.bias, self.sign = False, 0.0, sign
        self.off = self.AXES[axis]
        try:
            from smbus2 import SMBus
            self.bus = SMBus(bus)
            self.bus.write_byte_data(self.ADDR, self.PWR, 0)    # wake up
            time.sleep(0.1)
            print("IMU: calibrating gyro - keep the bike still for 2 s...", flush=True)
            vals = []
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end:
                vals.append(self._raw())
                time.sleep(0.01)
            self.bias = float(np.mean(vals))
            self.ok = True
            print(f"IMU: OK (bias {math.degrees(self.bias):+.2f} deg/s)", flush=True)
        except Exception as e:
            print(f"IMU: not available ({e}) - running without turn correction", flush=True)

    def _raw(self):
        hi, lo = self.bus.read_i2c_block_data(self.ADDR, self.GYRO_X + self.off, 2)
        v = (hi << 8) | lo
        if v >= 0x8000:
            v -= 0x10000
        return math.radians(v / 131.0)            # +-250 deg/s range: 131 LSB per deg/s

    def yaw_rate(self):
        if not self.ok:
            return 0.0
        try:
            return self.sign * (self._raw() - self.bias)
        except OSError:
            return 0.0


# ------------------------------------------------------------- helmet link --
class HelmetLink:
    """Sends packets to the helmet Arduino, over a serial port (USB cable, or
    a bound /dev/rfcomm0) or straight to the HC-05 by its Bluetooth address.
    Never blocks or crashes the main loop: if the link drops it keeps trying
    to reconnect in the background, and meanwhile the helmet's own failsafe
    (no packet for 500 ms) plays the link-lost chirp."""

    def __init__(self, serial_port=None, bt_mac=None, baud=9600):
        self.serial_port, self.bt_mac, self.baud = serial_port, bt_mac, baud
        self.conn = None
        self.label = bt_mac or serial_port
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._keep_connected, daemon=True).start()

    def _connect(self):
        if self.bt_mac:
            sk = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            sk.settimeout(5)
            sk.connect((self.bt_mac, 1))
            sk.settimeout(0.05)
            return sk
        import serial
        return serial.Serial(self.serial_port, self.baud, timeout=0, write_timeout=0.05)

    def _keep_connected(self):
        while self.alive:
            if self.conn is None:
                try:
                    c = self._connect()
                    with self.lock:
                        self.conn = c
                    print(f"Helmet link: connected to {self.label}", flush=True)
                except Exception as e:
                    print(f"Helmet link: can't reach {self.label} ({e}); retrying", flush=True)
                    time.sleep(3)
                    continue
            time.sleep(0.5)

    @property
    def connected(self):
        return self.conn is not None

    def send(self, packet):
        with self.lock:
            c = self.conn
        if c is None:
            return
        try:
            data = packet.encode()
            if self.bt_mac:
                c.sendall(data)
            else:
                c.write(data)
        except Exception as e:
            print(f"Helmet link: lost ({e}); reconnecting", flush=True)
            with self.lock:
                try:
                    c.close()
                except Exception:
                    pass
                self.conn = None

    def close(self):
        self.send(make_packet(0, 0))
        self.alive = False
        with self.lock:
            if self.conn is not None:
                try:
                    self.conn.close()
                except Exception:
                    pass


# ------------------------------------------------------ simulated helmet --
class HelmetSim:
    """Plays the packet on the Mac speakers exactly like the Arduino would:
    stereo left/right buzzers, alternate if both active (higher Hz first),
    silence + 'link lost' double chirp if no packet for 500 ms."""

    SR = 44100

    def __init__(self):
        import sounddevice as sd
        self.pat = [(0, 0, 0), (0, 0, 0)]
        self.last_packet = time.monotonic()
        self.muted = False
        self.turn = 0
        self.side, self.hz, self.on_left, self.off_left = -1, 0, 0, 0
        self.phase = 0.0
        self.lost_t = 0
        self.lock = threading.Lock()
        self.stream = sd.OutputStream(samplerate=self.SR, channels=2,
                                      callback=self._cb, blocksize=256)
        self.stream.start()

    def send(self, packet):
        p = [int(x) for x in packet.strip().split(",")[1:]]
        with self.lock:
            self.pat = [tuple(p[0:3]), tuple(p[3:6])]
            self.last_packet = time.monotonic()

    def _next_beep(self):
        L, R = self.pat[0][0] > 0, self.pat[1][0] > 0
        if not (L or R):
            self.side = -1
            return
        if L and R:
            s = self.turn
            self.turn = 1 - self.turn
        else:
            s = 0 if L else 1
        hz, on, off = self.pat[s]
        self.side, self.hz = s, hz
        self.on_left = int(self.SR * on / 1000)
        self.off_left = int(self.SR * off / 1000)

    def _cb(self, out, frames, _time, _status):
        out[:] = 0
        if self.muted:
            return
        with self.lock:
            lost = time.monotonic() - self.last_packet > 0.5
            if lost:                     # two short low beeps every 3 s
                for i in range(frames):
                    k = self.lost_t % (3 * self.SR)
                    if k < 0.08 * self.SR or 0.16 * self.SR <= k < 0.24 * self.SR:
                        v = 0.25 * math.sin(2 * math.pi * 500 * self.lost_t / self.SR)
                        out[i, 0] = out[i, 1] = v
                    self.lost_t += 1
                self.side = -1
                return
            self.lost_t = 0
            i = 0
            while i < frames:
                if self.on_left <= 0 and self.off_left <= 0:
                    self._next_beep()
                    if self.side < 0:
                        return
                if self.on_left > 0:
                    n = min(self.on_left, frames - i)
                    ph = self.phase + 2 * math.pi * self.hz * np.arange(n) / self.SR
                    out[i:i + n, self.side] = 0.3 * np.sign(np.sin(ph))  # square, like tone()
                    self.phase = (ph[-1] + 2 * math.pi * self.hz / self.SR) % (2 * math.pi)
                    self.on_left -= n
                    i += n
                else:
                    n = min(self.off_left, frames - i)
                    self.off_left -= n
                    i += n

    def close(self):
        self.stream.stop()
        self.stream.close()


# ----------------------------------------------------------------- monitor --
def draw_panel(frame, side, tracks, level, fps_side, active, stale=0.0, status="ok"):
    img = frame if frame is not None else np.zeros((FRAME_H, FRAME_W, 3), np.uint8)
    if frame is None:
        msg = "WAITING FOR CAMERA" if stale < 5 else "NO CAMERA - check USB"
        cv2.putText(img, msg, (40, FRAME_H // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.putText(img, status, (40, FRAME_H // 2 + 36), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
    elif stale > 0.5:   # camera stopped sending: grey out the last picture
        img = (cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR) * 0.4).astype(np.uint8)
        cv2.putText(img, f"FROZEN - no frames for {stale:.0f}s", (40, FRAME_H // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.putText(img, "camera dropped off USB - " + status, (40, FRAME_H // 2 + 36),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        active = {}
    for tid, tr in tracks.items():
        if tr.box is None or not active.get(tid):
            continue
        x1, y1, x2, y2 = map(int, tr.box)
        col = {"THREAT": (0, 0, 255), "CLOSE": (0, 0, 255), "threat?": (0, 140, 255), "pass": (0, 220, 255),
               "far": (255, 200, 0), "receding": (160, 160, 160), "steady": (160, 160, 160), "edge": (160, 160, 160)}.get(tr.verdict, (220, 220, 220))
        cv2.rectangle(img, (x1, y1), (x2, y2), col, 3 if tr.verdict in ("THREAT", "CLOSE") else 2)
        line1 = f"#{tid} {tr.cls} {tr.verdict}"
        tau = "--" if tr.tau is None else f"{tr.tau:4.1f}s"
        rate = "--" if tr.theta_rate is None else f"{math.degrees(tr.theta_rate):+5.1f}"
        line2 = f"tau {tau}  dth {rate} deg/s"
        if tr.drift is not None and tr.verdict not in ("new", "receding", "clipped", "steady", "edge"):
            line2 += f"  drift {math.degrees(tr.drift):.0f}/{math.degrees(tr.allow):.0f} deg"
        for k, txt in enumerate((line1, line2)):
            y = max(18, y1 - 26 + 18 * k)
            (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(img, (x1, y - th - 4), (x1 + tw + 6, y + 4), col, -1)
            cv2.putText(img, txt, (x1 + 3, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    # banner
    col = LEVEL_BGR[level]
    cv2.rectangle(img, (0, 0), (FRAME_W, 40), col, -1)
    title = f"{'LEFT' if side == 'L' else 'RIGHT'}  |  L{level} {LEVEL_NAME[level]}"
    cv2.putText(img, title, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2)
    cv2.putText(img, f"{fps_side:4.1f} fps", (FRAME_W - 110, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return img


def draw_status(width, packet, level_hist, loop_hz, sound, serial_ok, yaw):
    bar = np.full((130, width, 3), 28, np.uint8)
    cv2.putText(bar, f"packet -> helmet:  {packet.strip()}", (12, 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    info = (f"loop {loop_hz:4.1f} Hz   yaw {math.degrees(yaw):+.1f} deg/s   "
            f"sound {'ON' if sound else 'off'} [m]   serial {serial_ok}   "
            f"[r] reset  [q] quit")
    cv2.putText(bar, info, (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (190, 190, 190), 1)
    # alert-level strip chart, last ~10 s, left above right
    x0, w = 12, width - 24
    for row, side in enumerate(("L", "R")):
        y = 66 + row * 30
        cv2.putText(bar, side, (x0, y + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
        hist = level_hist[side]
        n = len(hist)
        for k, lv in enumerate(hist):
            xa = x0 + 22 + int((w - 22) * k / max(n, 1))
            xb = x0 + 22 + int((w - 22) * (k + 1) / max(n, 1))
            hgt = 6 + 6 * lv
            cv2.rectangle(bar, (xa, y + 24 - hgt), (xb, y + 24), LEVEL_BGR[lv], -1)
    return bar


# -------------------------------------------------------------------- main --
def main():
    global MARGIN, TAU_WARN, MIN_BOX
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list-cams", action="store_true", help="list camera indices and exit")
    ap.add_argument("--left", default="0", help="left camera index or video file, or 'none'")
    ap.add_argument("--right", default="none", help="right camera index or video file, or 'none'")
    ap.add_argument("--swap", action="store_true", help="swap which camera is left and right")
    ap.add_argument("--model", default="yolo11n.pt", help="YOLO weights (nano by default)")
    ap.add_argument("--imgsz", type=int, default=320, help="YOLO input size (guide: 320)")
    ap.add_argument("--threads", type=int, default=2, help="CPU threads for YOLO on the Pi")
    ap.add_argument("--conf", type=float, default=0.5, help="detection confidence threshold")
    ap.add_argument("--min-box", type=float, default=MIN_BOX,
                    help="ignore boxes smaller than this fraction of the frame (background); 0 = off")
    ap.add_argument("--device", default=None, help="mps / cuda / cpu (default: best available)")
    ap.add_argument("--hfov", type=float, default=70.0,
                    help="horizontal field of view in deg, used if no calibration (MacBook cam ~70)")
    ap.add_argument("--calib-left", default=None, help=".npz with K, D from cv2.fisheye.calibrate")
    ap.add_argument("--calib-right", default=None)
    ap.add_argument("--mount-left", type=float, default=-90.0, help="theta_mount, deg")
    ap.add_argument("--mount-right", type=float, default=90.0)
    ap.add_argument("--no-people", action="store_true",
                    help="vehicles only (by default people are detected too, for on-foot testing)")
    ap.add_argument("--margin", type=float, default=MARGIN, help="collision-test safety margin, rad")
    ap.add_argument("--tau-warn", type=float, default=TAU_WARN, help="warn when tau below this, s")
    ap.add_argument("--hz", type=float, default=30.0, help="target loop rate (Pi guide: 10; Mac keeps up with the 30 fps camera)")
    ap.add_argument("--serial", default=None, help="send packets to the real helmet, e.g. /dev/cu.HC-05 or /dev/rfcomm0")
    ap.add_argument("--bt", default=None, help="HC-05 Bluetooth address (Linux/Pi), e.g. 98:D3:31:F5:12:34")
    ap.add_argument("--imu", action="store_true", help="read the MPU-6050 gyro for turn correction (Pi)")
    ap.add_argument("--imu-axis", default="z", choices=["x", "y", "z"], help="gyro axis that is yaw when mounted")
    ap.add_argument("--imu-sign", type=float, default=1.0, help="+1 or -1: set with the parked-car test")
    ap.add_argument("--headless", action="store_true",
                    help="no window, no speaker beeps, status lines to the log (Pi at boot)")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--mute", action="store_true", help="start with simulated buzzers muted")
    ap.add_argument("--log", default="run_log.csv",
                    help="CSV log of every pass ('' to disable); {time} is replaced by the start time")
    ap.add_argument("--keep-logs", type=int, default=20, help="with {time} logs, keep only this many")
    ap.add_argument("--record", default=None, help="save the monitor view to this .mp4")
    ap.add_argument("--no-window", action="store_true", help="headless (for testing)")
    ap.add_argument("--max-passes", type=int, default=0, help="stop after N passes (0 = run forever)")
    args = ap.parse_args()

    MARGIN, TAU_WARN, MIN_BOX = args.margin, args.tau_warn, args.min_box
    if args.headless:
        args.no_window, args.mute = True, True

    if args.list_cams:
        list_cameras()
        return

    import torch
    if sys.platform.startswith("linux"):
        # leave CPU for the desktop / camera drivers; 4 busy cores = hot Pi
        torch.set_num_threads(max(1, args.threads))
        cv2.setNumThreads(1)
    device = args.device or ("mps" if torch.backends.mps.is_available() else
                             "cuda" if torch.cuda.is_available() else "cpu")
    classes = VEHICLES if args.no_people else [PERSON] + VEHICLES

    while True:
        try:
            left_spec, right_spec = resolve_specs([args.left, args.right])   # (spec, name, nth)
            break
        except CameraMissing as e:
            if not args.headless:
                sys.exit(str(e))
            print(e, "- waiting...", flush=True)   # at boot USB cams can show up late
            time.sleep(3)
    if args.swap:
        left_spec, right_spec = right_spec, left_spec
    sources, cams, models = {}, {}, {}
    for side, spec, mount, calib in (("L", left_spec, args.mount_left, args.calib_left),
                                     ("R", right_spec, args.mount_right, args.calib_right)):
        if str(spec[0]).lower() == "none":
            continue
        if sources and not sources[next(iter(sources))].is_file:
            # start cameras one after another: two cameras + YOLO powering up
            # at the same instant can brown out a Pi on a marginal supply
            time.sleep(START_GAP)
        sources[side] = Source(*spec)
        cams[side] = Camera(mount, args.hfov, calib)
        models[side] = YOLO(args.model, task="detect")   # one per camera: own tracker memory
    if not sources:
        sys.exit("No sources. Use --left/--right with a camera index or video file.")
    any_live = any(not s.is_file for s in sources.values())
    print(f"Sources: { {k: v.spec for k, v in sources.items()} }  device={device}  classes={classes}")

    bt = None
    serial_ok = "off"
    if args.serial or args.bt:
        bt = HelmetLink(args.serial, args.bt, args.baud)
        serial_ok = bt.label

    imu = IMU(args.imu_axis, args.imu_sign) if args.imu else None

    helmet = None
    if not args.headless:
        try:
            helmet = HelmetSim()
            helmet.muted = args.mute
        except Exception as e:  # no audio device, etc.
            print("Simulated helmet audio unavailable:", e)

    log_f = log_w = None
    if args.log:
        if "{time}" in args.log:
            args.log = args.log.replace("{time}", time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)
            pattern = os.path.join(os.path.dirname(args.log) or ".", "*.csv")
            for old in sorted(glob.glob(pattern))[:-max(args.keep_logs - 1, 0) or None]:
                os.remove(old)
        log_f = open(args.log, "w", newline="")
        log_w = csv.writer(log_f)
        log_w.writerow(["t", "side", "track", "class", "theta_deg", "theta_rate_dps",
                        "width_px", "tau_s", "verdict", "level_L", "level_R"])

    tracks = {"L": {}, "R": {}}
    held = {"L": (0, -1e9), "R": (0, -1e9)}       # (level, time of last threat)
    level_hist = {"L": deque(maxlen=int(10 * args.hz)), "R": deque(maxlen=int(10 * args.hz))}
    side_fps = {"L": 0.0, "R": 0.0}
    loop_hz, last_loop = 0.0, time.monotonic()
    writer = None
    yaw = 0.0
    last_status = time.monotonic()
    t_start = time.monotonic()
    passes = 0
    win = "Bike Collision Warning - monitor"
    if not args.no_window:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    try:
        while True:
            t_loop = time.monotonic()
            best = {"L": None, "R": None}
            frames, active = {}, {"L": {}, "R": {}}
            if imu:
                yaw = imu.yaw_rate()

            for side, src in sources.items():
                frame, t_frame = src.read()
                frames[side] = frame
                if frame is None or src.stale() > 0.5:
                    continue        # no new frames: don't track a frozen picture
                t_now = t_frame if src.is_file else t_loop
                t0 = time.monotonic()
                res = models[side].track(frame, persist=True, classes=classes, imgsz=args.imgsz,
                                         conf=args.conf, device=device, verbose=False,
                                         tracker="bytetrack.yaml")[0]
                side_fps[side] = 0.8 * side_fps[side] + 0.2 / max(time.monotonic() - t0, 1e-3)
                names = res.names
                if res.boxes.id is not None:
                    for xywh, xyxy, tid, c in zip(res.boxes.xywh.tolist(), res.boxes.xyxy.tolist(),
                                                  res.boxes.id.int().tolist(), res.boxes.cls.int().tolist()):
                        u, v, w, hgt = xywh
                        if w < MIN_BOX * FRAME_W and hgt < MIN_BOX * FRAME_H \
                                and tid not in tracks[side]:
                            continue        # small and new: far-away background, ignore
                        x1, y1, x2, y2 = xyxy
                        side_clip = x1 <= SIDE_EDGE * FRAME_W or x2 >= (1 - SIDE_EDGE) * FRAME_W
                        tb_clip = y1 <= EDGE_PX or y2 >= FRAME_H - EDGE_PX
                        tr = tracks[side].setdefault(tid, Track())
                        if tr.first_seen is None:
                            tr.first_seen = t_now
                        tr.h.append((t_now, cams[side].bearing(u, v), w, hgt, side_clip, tb_clip))
                        tr.long.append((t_now, w, hgt))
                        tr.last_seen, tr.box, tr.cls, tr.u_now = t_now, xyxy, names[c], u
                        active[side][tid] = True
                        if analyse(tr, t_now, yaw, cams[side].fx):
                            if best[side] is None or tr.tau < best[side]:
                                best[side] = tr.tau
                        if log_w:
                            log_w.writerow([f"{t_now - (0 if src.is_file else t_start):.3f}", side, tid,
                                            tr.cls, f"{math.degrees(tr.h[-1][1]):.2f}",
                                            "" if tr.theta_rate is None else f"{math.degrees(tr.theta_rate):.2f}",
                                            f"{w:.1f}", "" if tr.tau is None else f"{tr.tau:.2f}",
                                            tr.verdict, "", ""])
                # forget tracks not seen for DROP_AFTER
                for tid in [k for k, tr in tracks[side].items() if t_now - tr.last_seen > DROP_AFTER]:
                    del tracks[side][tid]

            # levels + hold timer
            levels = {}
            for side in ("L", "R"):
                lv = tau_to_level(best[side])
                if lv > 0:
                    held[side] = (lv, t_loop)
                elif t_loop - held[side][1] < HOLD:
                    lv = held[side][0]
                levels[side] = lv
                level_hist[side].append(lv)

            packet = make_packet(levels["L"], levels["R"])
            # Only send while every camera is alive. If one dies, the helmet
            # stops getting packets and plays its "link lost" chirp, so the
            # rider never mistakes a dead camera for "all clear".
            healthy = all(src.is_file or src.stale() < 2.0 for src in sources.values())
            if bt and healthy:
                bt.send(packet)
            if helmet:
                helmet.send(packet)
            if log_w:
                log_w.writerow([f"{t_loop - t_start:.3f}", "*", "", "", "", "", "", "", "",
                                levels["L"], levels["R"]])

            now = time.monotonic()
            loop_hz = 0.8 * loop_hz + 0.2 / max(now - last_loop, 1e-3)
            last_loop = now

            if args.headless and now - last_status > 5.0:
                last_status = now
                cams_txt = " ".join(f"{s}:{'ok' if src.stale() < 2 else 'DOWN'}/{side_fps[s]:.0f}fps"
                                    for s, src in sources.items())
                print(f"[status] loop {loop_hz:4.1f} Hz  cams {cams_txt}  "
                      f"helmet {'connected' if bt and bt.connected else 'NOT connected'}  "
                      f"yaw {math.degrees(yaw):+.1f} deg/s  levels L{levels['L']} R{levels['R']}",
                      flush=True)
                if log_f:
                    log_f.flush()

            if args.no_window and not args.record:
                passes += 1
                if args.max_passes and passes >= args.max_passes:
                    break
                if any_live:
                    time.sleep(max(0.0, t_loop + 1.0 / args.hz - time.monotonic()))
                continue

            # ---- monitor
            panels = [draw_panel(frames.get(s), s, tracks[s], levels[s], side_fps[s], active[s],
                                 sources[s].stale(), sources[s].status)
                      for s in ("L", "R") if s in sources]
            view = np.hstack(panels)
            view = np.vstack([view, draw_status(view.shape[1], packet, level_hist, loop_hz,
                                                helmet is not None and not helmet.muted, serial_ok, yaw)])
            if args.record:
                if writer is None:
                    writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"mp4v"),
                                             args.hz, (view.shape[1], view.shape[0]))
                writer.write(view)
            if not args.no_window:
                cv2.imshow(win, view)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("m") and helmet:
                    helmet.muted = not helmet.muted
                if key == ord("r"):
                    for s in models:
                        models[s] = YOLO(args.model)
                        tracks[s].clear()

            passes += 1
            if args.max_passes and passes >= args.max_passes:
                break
            # pace live cameras to ~args.hz like the Pi loop; files run as fast as they can
            if any_live:
                time.sleep(max(0.0, t_loop + 1.0 / args.hz - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        if bt:
            bt.close()
        if helmet:
            helmet.close()
        if writer:
            writer.release()
        if log_f:
            log_f.close()
        for s in sources.values():
            s.close()
        if not args.no_window:
            cv2.destroyAllWindows()
        if args.log:
            print("Log written to", os.path.abspath(args.log))


if __name__ == "__main__":
    main()
