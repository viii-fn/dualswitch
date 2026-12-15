#!/usr/bin/env python3
"""
Terminal bridge: DualShock 4 (USB, hidraw) -> DualSense / PS5 controller (USB gadget)

Target: PlayStation 5 (USB) or PC (for testing).

This is a Linux USB-gadget prototype (same spirit as ds4_to_switch.py).
It reads a real DualShock 4 over hidraw and exposes a DualSense-compatible
USB HID gamepad through Linux's configfs HID gadget.

Important PS5 note:
  The PS5 performs a proprietary authentication handshake (report 0xF3 GET_FEATURE
  / report 0xF1 SET_FEATURE) before it accepts a DualSense for PS5 games.
  Without a valid auth response the controller may be limited or rejected for
  PS5 titles. This script supports an optional "donor" DualSense (--donor) so
  auth challenges received from the PS5 can be proxied to a genuine DualSense
  and the responses forwarded back. If you do not have a donor, the bridge will
  still present the pad and work for PC testing / basic HID input.

Requirements:
  - Linux with USB Device Controller (UDC) support (e.g. Raspberry Pi 4/Zero 2 W)
  - configfs mounted at /sys/kernel/config and libcomposite/hid gadget available
  - Root
  - A DualShock 4 connected via USB
  - (For PS5 auth passthrough) a genuine DualSense connected via USB

Run:
  sudo python3 src/ds4_to_ps5.py

Then plug the gadget USB port into the PS5 (or a PC).
Press Ctrl+C to quit (the script tears down the gadget).
"""
from __future__ import annotations

import argparse
import errno
import fcntl
import glob
import os
import select
import signal
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from typing import Optional

# -----------------------------
# Constants
# -----------------------------
DS4_VID = 0x054C
DS4_PIDS = {0x05C4, 0x09CC}

DS_VID = 0x054C
DS_PID = 0x0CE6  # DualSense

# DualSense USB report sizes
DS_USB_INPUT_REPORT_ID = 0x01
DS_USB_INPUT_SIZE = 64          # including report id
DS_USB_OUTPUT_REPORT_ID = 0x02
DS_USB_OUTPUT_SIZE = 63         # excluding report id (report payload)

# Feature reports used for PS5 auth
DS_AUTH_REPORT_F3 = 0xF3
DS_AUTH_REPORT_F1 = 0xF1
DS_AUTH_REPORT_F2 = 0xF2

HIDIOCGRAWINFO = 0x80084803
HIDIOCGRAWNAME_256 = 0x81004804

RUNTIME_DIR = "/tmp/dualswitch-ps5"
GADGET_NAME = "dualsense_ps5"
GADGET_ROOT = "/sys/kernel/config/usb_gadget"

# DualSense USB HID Report Descriptor
# Layout matches DualSenseReportBuilder.build() (64-byte USB input report, id 0x01).
# 63 bytes of input data after report id:
#   4 axes (LX,LY,RX,RY) + 2 triggers (L2,R2) + 1 seq + 1 hat/face + 1 buttons + 1 misc + 53 vendor
DUALSENSE_REPORT_DESCRIPTOR = bytes([
    0x05, 0x01,        # Usage Page (Generic Desktop Ctrls)
    0x09, 0x05,        # Usage (Game Pad)
    0xA1, 0x01,        # Collection (Application)
    0x85, 0x01,        #   Report ID (1)

    # Sticks: X, Y, Z, Rz (LX, LY, RX, RY)
    0x09, 0x30,        #   Usage (X)
    0x09, 0x31,        #   Usage (Y)
    0x09, 0x32,        #   Usage (Z)
    0x09, 0x35,        #   Usage (Rz)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x04,        #   Report Count (4)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Triggers: Rx, Ry (L2, R2)
    0x09, 0x33,        #   Usage (Rx)
    0x09, 0x34,        #   Usage (Ry)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x02,        #   Report Count (2)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Sequence counter / vendor byte
    0x06, 0x00, 0xFF,  #   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x20,        #   Usage (0x20)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x01,        #   Report Count (1)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # D-Pad (Hat switch) + 4 face buttons
    0x05, 0x01,        #   Usage Page (Generic Desktop Ctrls)
    0x09, 0x39,        #   Usage (Hat switch)
    0x15, 0x00,        #   Logical Minimum (0)
    0x25, 0x07,        #   Logical Maximum (7)
    0x35, 0x00,        #   Physical Minimum (0)
    0x46, 0x3B, 0x01,  #   Physical Maximum (315)
    0x65, 0x14,        #   Unit (Eng Rot: Degrees)
    0x75, 0x04,        #   Report Size (4)
    0x95, 0x01,        #   Report Count (1)
    0x81, 0x42,        #   Input (Data,Var,Abs,Null)
    0x65, 0x00,        #   Unit (None)

    0x05, 0x09,        #   Usage Page (Button)
    0x19, 0x01,        #   Usage Minimum (0x01)
    0x29, 0x04,        #   Usage Maximum (0x04)  (Square,Cross,Circle,Triangle)
    0x15, 0x00,        #   Logical Minimum (0)
    0x25, 0x01,        #   Logical Maximum (1)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x04,        #   Report Count (4)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Buttons: L1,R1,L2,R2,Create,Options,L3,R3
    0x19, 0x05,        #   Usage Minimum (0x05)
    0x29, 0x0C,        #   Usage Maximum (0x0C)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x08,        #   Report Count (8)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Buttons: PS, Touchpad, Mute + 5-bit padding
    0x19, 0x0D,        #   Usage Minimum (0x0D)
    0x29, 0x0F,        #   Usage Maximum (0x0F)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x03,        #   Report Count (3)
    0x81, 0x02,        #   Input (Data,Var,Abs)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x05,        #   Report Count (5)  (padding)
    0x81, 0x03,        #   Input (Const,Var,Abs)

    # Vendor payload (reserved + gyro/accel/touch/battery/etc) - 53 bytes (bytes 11..63)
    0x06, 0x00, 0xFF,  #   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x21,        #   Usage (0x21)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x35,        #   Report Count (53)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Output report 0x02 (rumble/lights) - common DualSense USB output
    0x85, 0x02,        #   Report ID (2)
    0x09, 0x22,        #   Usage (0x22)
    0x95, 0x3F,        #   Report Count (63)
    0x91, 0x02,        #   Output (Data,Var,Abs)

    # Feature reports for PS5 auth / config (minimal set)
    0x85, 0x05,        #   Report ID (5)
    0x09, 0x23,        #   Usage (0x23)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x08,        #   Report ID (8)
    0x09, 0x24,        #   Usage (0x24)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x09,        #   Report ID (9)
    0x09, 0x25,        #   Usage (0x25)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x20,        #   Report ID (0x20)
    0x09, 0x26,        #   Usage (0x26)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x21,        #   Report ID (0x21)
    0x09, 0x27,        #   Usage (0x27)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x22,        #   Report ID (0x22)
    0x09, 0x28,        #   Usage (0x28)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x80,        #   Report ID (0x80)
    0x09, 0x29,        #   Usage (0x29)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x81,        #   Report ID (0x81)
    0x09, 0x2A,        #   Usage (0x2A)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x82,        #   Report ID (0x82)
    0x09, 0x2B,        #   Usage (0x2B)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x83,        #   Report ID (0x83)
    0x09, 0x2C,        #   Usage (0x2C)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x84,        #   Report ID (0x84)
    0x09, 0x2D,        #   Usage (0x2D)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x85,        #   Report ID (0x85)
    0x09, 0x2E,        #   Usage (0x2E)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xA0,        #   Report ID (0xA0)
    0x09, 0x2F,        #   Usage (0x2F)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xE0,        #   Report ID (0xE0)
    0x09, 0x30,        #   Usage (0x30)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF0,        #   Report ID (0xF0)
    0x09, 0x31,        #   Usage (0x31)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF1,        #   Report ID (0xF1) - PS5 auth
    0x09, 0x32,        #   Usage (0x32)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF2,        #   Report ID (0xF2) - PS5 auth
    0x09, 0x33,        #   Usage (0x33)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF4,        #   Report ID (0xF4)
    0x09, 0x34,        #   Usage (0x34)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF5,        #   Report ID (0xF5)
    0x09, 0x35,        #   Usage (0x35)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0xC0,              # End Collection
])

# -----------------------------
# Utility
# -----------------------------

_BRIDGE_LOG_FILE = None


def init_bridge_log() -> None:
    global _BRIDGE_LOG_FILE
    try:
        os.makedirs(RUNTIME_DIR, exist_ok=True)
        _BRIDGE_LOG_FILE = open(os.path.join(RUNTIME_DIR, 'bridge.log'), 'a', buffering=1)
    except OSError:
        _BRIDGE_LOG_FILE = None


def log(msg: str) -> None:
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    print(line, flush=True)
    if _BRIDGE_LOG_FILE is not None:
        try:
            _BRIDGE_LOG_FILE.write(line + '\n')
        except OSError:
            pass


def warn(msg: str) -> None:
    log(f"WARN: {msg}")


def die(msg: str) -> None:
    log(f"ERROR: {msg}")
    sys.exit(1)


def run(cmd: list[str], check: bool = False) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, text=True, capture_output=True, stdin=subprocess.DEVNULL, check=check)


def clamp(v: int, lo: int, hi: int) -> int:
    return lo if v < lo else hi if v > hi else v


# -----------------------------
# DualShock 4 USB input (hidraw)
# -----------------------------

@dataclass
class DS4State:
    connected: bool = False
    lx: int = 128
    ly: int = 128
    rx: int = 128
    ry: int = 128
    l2: int = 0
    r2: int = 0
    dpad: int = 8  # 0..7, 8 neutral
    square: bool = False
    cross: bool = False
    circle: bool = False
    triangle: bool = False
    l1: bool = False
    r1: bool = False
    l2_btn: bool = False
    r2_btn: bool = False
    share: bool = False    # DS4 Share -> DualSense Create
    options: bool = False
    l3: bool = False
    r3: bool = False
    ps: bool = False
    tpad: bool = False


class DS4Reader:
    def __init__(self, device_path: Optional[str] = None):
        self.device_path = device_path
        self.fd: Optional[int] = None
        self.state = DS4State()
        self.lock = threading.Lock()

    def find_device(self) -> Optional[str]:
        if self.device_path and os.path.exists(self.device_path):
            return self.device_path
        for path in sorted(glob.glob('/dev/hidraw*')):
            fd = None
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                info = bytearray(8)
                fcntl.ioctl(fd, HIDIOCGRAWINFO, info)
                _bustype, vid, pid = struct.unpack('ihh', info)
                name_buf = bytearray(256)
                try:
                    fcntl.ioctl(fd, HIDIOCGRAWNAME_256, name_buf)
                except Exception:
                    pass
                name = name_buf.split(b'\x00', 1)[0].decode('utf-8', errors='ignore')
                if vid == DS4_VID and pid in DS4_PIDS:
                    log(f"Found DS4: {path} ({name}, vid=0x{vid:04X} pid=0x{pid:04X})")
                    return path
            except Exception:
                continue
            finally:
                if fd is not None:
                    try:
                        os.close(fd)
                    except Exception:
                        pass
        return None

    def open(self) -> bool:
        path = self.find_device()
        if not path:
            return False
        try:
            self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            self.device_path = path
            log(f"Opened DS4 at {path}")
            return True
        except Exception as e:
            warn(f"Failed to open {path}: {e}")
            self.fd = None
            return False

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = None
        with self.lock:
            self.state = DS4State(connected=False)

    def parse_report(self, data: bytes) -> None:
        if len(data) < 10:
            return
        rep = data[1:] if data[0] == 0x01 else data
        if len(rep) < 9:
            return

        lx, ly, rx, ry = rep[0], rep[1], rep[2], rep[3]
        b0, b1, b2 = rep[4], rep[5], rep[6]
        l2, r2 = rep[7], rep[8]

        with self.lock:
            s = self.state
            s.connected = True
            s.lx, s.ly, s.rx, s.ry = lx, ly, rx, ry
            s.l2, s.r2 = l2, r2
            s.dpad = b0 & 0x0F
            s.square = bool(b0 & 0x10)
            s.cross = bool(b0 & 0x20)
            s.circle = bool(b0 & 0x40)
            s.triangle = bool(b0 & 0x80)
            s.l1 = bool(b1 & 0x01)
            s.r1 = bool(b1 & 0x02)
            s.l2_btn = bool(b1 & 0x04)
            s.r2_btn = bool(b1 & 0x08)
            s.share = bool(b1 & 0x10)
            s.options = bool(b1 & 0x20)
            s.l3 = bool(b1 & 0x40)
            s.r3 = bool(b1 & 0x80)
            s.ps = bool(b2 & 0x01)
            s.tpad = bool(b2 & 0x02)

    def read_once(self) -> bool:
        if self.fd is None:
            return False
        try:
            data = os.read(self.fd, 512)
        except BlockingIOError:
            return False
        except OSError as e:
            warn(f"DS4 read error: {e}")
            self.close()
            return False
        if not data:
            return False
        self.parse_report(data)
        return True


# -----------------------------
# DualSense (PS5) USB report builder
# -----------------------------

class DualSenseReportBuilder:
    def __init__(self) -> None:
        self.seq = 0

    def build(self, ds4: DS4State) -> bytes:
        # 64-byte USB input report with report ID 0x01
        rep = bytearray(DS_USB_INPUT_SIZE)
        rep[0] = DS_USB_INPUT_REPORT_ID

        # Sticks (DS4 and DualSense share the same 0-255 convention, center 128)
        rep[1] = clamp(ds4.lx, 0, 255)
        rep[2] = clamp(ds4.ly, 0, 255)
        rep[3] = clamp(ds4.rx, 0, 255)
        rep[4] = clamp(ds4.ry, 0, 255)

        # Triggers
        rep[5] = clamp(ds4.l2, 0, 255)
        rep[6] = clamp(ds4.r2, 0, 255)

        # Sequence counter (byte 7). Increments per report.
        rep[7] = self.seq & 0xFF
        self.seq = (self.seq + 1) & 0xFF

        # Buttons / dpad (byte 8)
        dpad = ds4.dpad if 0 <= ds4.dpad <= 8 else 8
        b8 = dpad & 0x0F
        if ds4.square:
            b8 |= 0x10
        if ds4.cross:
            b8 |= 0x20
        if ds4.circle:
            b8 |= 0x40
        if ds4.triangle:
            b8 |= 0x80
        rep[8] = b8

        # Buttons (byte 9): L1 R1 L2 R2 Create Options L3 R3
        b9 = 0
        if ds4.l1:
            b9 |= 0x01
        if ds4.r1:
            b9 |= 0x02
        if ds4.l2_btn:
            b9 |= 0x04
        if ds4.r2_btn:
            b9 |= 0x08
        if ds4.share:      # DS4 Share -> DualSense Create
            b9 |= 0x10
        if ds4.options:
            b9 |= 0x20
        if ds4.l3:
            b9 |= 0x40
        if ds4.r3:
            b9 |= 0x80
        rep[9] = b9

        # Buttons (byte 10): PS, Touchpad, Mute (mute has no DS4 equivalent)
        b10 = 0
        if ds4.ps:
            b10 |= 0x01
        if ds4.tpad:
            b10 |= 0x02
        # bit2 mute = 0 (no mapping)
        # bits 3-6 reserved, bit 7 reserved/counter in some modes
        rep[10] = b10

        # Byte 11: reserved (0)
        rep[11] = 0x00

        # Bytes 12-15: timestamp/counters (leave zero for basic operation)
        # Bytes 16-27: gyro (6 bytes) + accel (6 bytes) - leave zero (no IMU mapped)
        # Bytes 28-31: sensor timestamps - zero
        # Byte 32: touch packet counter / state
        # Bytes 33+: touch points - set to "not touching" (finger ID bit 7 = 1)
        # Touch point 0 at offset 33 (4 bytes): index/idle + x/y
        # Touch point 1 at offset 37 (4 bytes)
        rep[33] = 0x80  # finger 0 not touching
        rep[37] = 0x80  # finger 1 not touching

        # Byte 48 (approx, battery/status area in USB report) - provide a sane default
        # USB DualSense report layout includes battery level/status around bytes 52-54.
        # Set battery to "full, USB powered" style safe defaults.
        rep[52] = 0x00
        rep[53] = 0x05  # battery level-ish / status placeholder (plugged)
        rep[54] = 0x00

        return bytes(rep)


# -----------------------------
# USB Gadget (configfs) manager
# -----------------------------

class DualSenseGadget:
    """
    Sets up a USB HID gadget that identifies as a Sony DualSense (PS5) controller.

    This uses Linux configfs + hid function. The resulting /dev/hidgN device is
    used to send input reports and receive output/feature requests.

    Notes:
    - Requires a USB device controller (UDC) (OTG port).
    - For PS5 use, plug the gadget's data USB port into the PS5.
    """

    def __init__(self, name: str = GADGET_NAME, udc: Optional[str] = None):
        self.name = name
        self.udc = udc
        self.gadget_dir = os.path.join(GADGET_ROOT, name)
        self.hidg_path: Optional[str] = None
        self.hidg_fd: Optional[int] = None
        self._created = False

    def _write(self, path: str, value: str | bytes) -> None:
        mode = 'wb' if isinstance(value, (bytes, bytearray)) else 'w'
        with open(path, mode) as f:
            f.write(value)

    def _mkdir(self, path: str) -> None:
        os.makedirs(path, exist_ok=True)

    def _find_udc(self) -> str:
        if self.udc:
            return self.udc
        udc_dir = '/sys/class/udc'
        if not os.path.isdir(udc_dir):
            raise FileNotFoundError(
                "No /sys/class/udc found. This system has no USB device controller (UDC). "
                "Run this on hardware with USB OTG/gadget support (e.g. Raspberry Pi 4)."
            )
        udcs = sorted(os.listdir(udc_dir))
        if not udcs:
            raise FileNotFoundError(
                "No UDC available in /sys/class/udc. Is the dwc2/UDC driver loaded?"
            )
        return udcs[0]

    def _cleanup_existing(self) -> None:
        # Best-effort tear down a previous stale gadget with our name.
        if not os.path.isdir(self.gadget_dir):
            return
        warn(f"Found existing gadget {self.gadget_dir}, cleaning up...")
        try:
            # Unbind UDC first
            udc_path = os.path.join(self.gadget_dir, 'UDC')
            try:
                cur = open(udc_path).read().strip()
                if cur:
                    self._write(udc_path, '\n')
            except Exception:
                pass
            # Remove config symlinks
            cfg = os.path.join(self.gadget_dir, 'configs/c.1')
            for name in os.listdir(cfg) if os.path.isdir(cfg) else []:
                p = os.path.join(cfg, name)
                if os.path.islink(p):
                    try:
                        os.unlink(p)
                    except Exception:
                        pass
            # Remove config/lang dirs
            for p in [
                os.path.join(cfg, 'strings/0x409'),
                cfg,
                os.path.join(self.gadget_dir, 'functions/hid.usb0'),
                os.path.join(self.gadget_dir, 'strings/0x409'),
                self.gadget_dir,
            ]:
                try:
                    if os.path.isdir(p):
                        os.rmdir(p)
                except Exception:
                    pass
        except Exception as e:
            warn(f"Cleanup of old gadget failed (continuing): {e}")

    def setup(self) -> None:
        if not os.path.isdir(GADGET_ROOT):
            raise FileNotFoundError(f"{GADGET_ROOT} not found. Mount configfs and load libcomposite (modprobe libcomposite).")

        self._cleanup_existing()

        udc = self._find_udc()
        log(f"Using UDC: {udc}")

        self._mkdir(self.gadget_dir)
        self._created = True

        # Device identity (DualSense)
        self._write(os.path.join(self.gadget_dir, 'idVendor'), f'0x{DS_VID:04x}')
        self._write(os.path.join(self.gadget_dir, 'idProduct'), f'0x{DS_PID:04x}')
        self._write(os.path.join(self.gadget_dir, 'bcdDevice'), '0x0100')
        self._write(os.path.join(self.gadget_dir, 'bcdUSB'), '0x0200')
        # bDeviceClass/bDeviceSubClass/bDeviceProtocol = 0 (defined at interface)
        self._write(os.path.join(self.gadget_dir, 'bDeviceClass'), '0x00')
        self._write(os.path.join(self.gadget_dir, 'bDeviceSubClass'), '0x00')
        self._write(os.path.join(self.gadget_dir, 'bDeviceProtocol'), '0x00')

        # Strings
        strings = os.path.join(self.gadget_dir, 'strings/0x409')
        self._mkdir(strings)
        self._write(os.path.join(strings, 'serialnumber'), '000000000000')
        self._write(os.path.join(strings, 'manufacturer'), 'Sony Interactive Entertainment')
        self._write(os.path.join(strings, 'product'), 'Wireless Controller')

        # Configuration
        cfg = os.path.join(self.gadget_dir, 'configs/c.1')
        self._mkdir(cfg)
        self._write(os.path.join(cfg, 'MaxPower'), '500')
        cfg_strings = os.path.join(cfg, 'strings/0x409')
        self._mkdir(cfg_strings)
        self._write(os.path.join(cfg_strings, 'configuration'), 'DualSense Configuration')

        # HID function
        fn = os.path.join(self.gadget_dir, 'functions/hid.usb0')
        self._mkdir(fn)
        self._write(os.path.join(fn, 'protocol'), '0')
        self._write(os.path.join(fn, 'subclass'), '0')
        self._write(os.path.join(fn, 'report_length'), str(DS_USB_INPUT_SIZE))
        # Write report descriptor
        with open(os.path.join(fn, 'report_desc'), 'wb') as f:
            f.write(DUALSENSE_REPORT_DESCRIPTOR)

        # Link function into config
        link = os.path.join(cfg, 'hid.usb0')
        if not os.path.exists(link):
            os.symlink(fn, link)

        # Bind UDC
        self._write(os.path.join(self.gadget_dir, 'UDC'), udc)
        log(f"USB gadget '{self.name}' bound to {udc} as DualSense (054C:0CE6)")

        # Find the hidg device node
        self.hidg_path = self._wait_for_hidg()
        log(f"HID gadget device: {self.hidg_path}")

    def _wait_for_hidg(self, timeout: float = 5.0) -> str:
        # After binding, the kernel creates /dev/hidgN. Find the newest one.
        deadline = time.time() + timeout
        while time.time() < deadline:
            candidates = sorted(glob.glob('/dev/hidg*'))
            if candidates:
                # Return the last (most recently created in typical single-gadget setups)
                return candidates[-1]
            time.sleep(0.1)
        raise FileNotFoundError("hidg device did not appear after binding gadget. Is the 'usb_f_hid' module loaded?")

    def open_hidg(self) -> None:
        if not self.hidg_path:
            raise RuntimeError("HID gadget path not known (setup not completed)")
        try:
            # Open read/write, nonblocking for reads
            self.hidg_fd = os.open(self.hidg_path, os.O_RDWR | os.O_NONBLOCK)
            log(f"Opened {self.hidg_path} for read/write")
        except Exception as e:
            raise RuntimeError(f"Failed to open {self.hidg_path}: {e}")

    def write_input_report(self, report: bytes) -> None:
        if self.hidg_fd is None:
            return
        try:
            os.write(self.hidg_fd, report)
        except BlockingIOError:
            # Host not reading; drop frame
            pass
        except OSError as e:
            # ENODEV/EIO can happen if host disconnected
            if e.errno in (errno.ENODEV, errno.EIO, errno.ESHUTDOWN):
                raise
            warn(f"hidg write error: {e}")

    def read_output_report(self) -> Optional[bytes]:
        """Read an output report from the host (rumble/lights), if any."""
        if self.hidg_fd is None:
            return None
        try:
            return os.read(self.hidg_fd, 512)
        except BlockingIOError:
            return None
        except OSError as e:
            if e.errno in (errno.ENODEV, errno.EIO, errno.ESHUTDOWN):
                raise
            return None

    def close(self) -> None:
        if self.hidg_fd is not None:
            try:
                os.close(self.hidg_fd)
            except Exception:
                pass
            self.hidg_fd = None

    def teardown(self) -> None:
        self.close()
        if not self._created or not os.path.isdir(self.gadget_dir):
            return
        log("Tearing down USB gadget...")
        try:
            udc_path = os.path.join(self.gadget_dir, 'UDC')
            try:
                cur = open(udc_path).read().strip()
                if cur:
                    self._write(udc_path, '\n')
            except Exception:
                pass
            time.sleep(0.1)

            cfg = os.path.join(self.gadget_dir, 'configs/c.1')
            link = os.path.join(cfg, 'hid.usb0')
            if os.path.islink(link):
                os.unlink(link)

            for p in [
                os.path.join(cfg, 'strings/0x409'),
                cfg,
                os.path.join(self.gadget_dir, 'functions/hid.usb0'),
                os.path.join(self.gadget_dir, 'strings/0x409'),
                self.gadget_dir,
            ]:
                try:
                    if os.path.isdir(p):
                        os.rmdir(p)
                except Exception:
                    pass
            log("USB gadget removed.")
        except Exception as e:
            warn(f"Gadget teardown incomplete: {e}")


# -----------------------------
# Optional DualSense donor for PS5 auth passthrough
# -----------------------------

class DualSenseDonor:
    """
    A real DualSense controller connected locally (USB hidraw) used as an
    authentication donor.

    The PS5 issues proprietary auth challenges (feature reports 0xF1/0xF2/0xF3).
    This class proxies those reports to/from a genuine DualSense so the bridge
    can answer the PS5 correctly.

    This is best-effort: it requires a kernel/hidg setup that exposes host
    feature-report requests to userspace. When not available, the donor is
    still opened and ready (and useful for manual/testing flows).
    """

    def __init__(self, device_path: Optional[str] = None):
        self.device_path = device_path
        self.fd: Optional[int] = None

    def find_device(self) -> Optional[str]:
        if self.device_path and os.path.exists(self.device_path):
            return self.device_path
        for path in sorted(glob.glob('/dev/hidraw*')):
            fd = None
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                info = bytearray(8)
                fcntl.ioctl(fd, HIDIOCGRAWINFO, info)
                _bustype, vid, pid = struct.unpack('ihh', info)
                if vid == DS_VID and pid == DS_PID:
                    log(f"Found DualSense donor: {path} (vid=0x{vid:04X} pid=0x{pid:04X})")
                    return path
            except Exception:
                continue
            finally:
                if fd is not None:
                    try:
                        os.close(fd)
                    except Exception:
                        pass
        return None

    def open(self) -> bool:
        path = self.find_device()
        if not path:
            return False
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
            self.device_path = path
            log(f"Opened DualSense donor at {path}")
            return True
        except Exception as e:
            warn(f"Failed to open donor {path}: {e}")
            self.fd = None
            return False

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = None

    def get_feature(self, report_id: int, length: int) -> Optional[bytes]:
        if self.fd is None:
            return None
        buf = bytearray(length)
        buf[0] = report_id
        # HIDIOCGFEATURE ioctl number: _IOC(_IOC_WRITE|_IOC_READ, 'H', 0x07, len)
        ioc = (3 << 30) | (length << 16) | (ord('H') << 8) | 0x07
        try:
            fcntl.ioctl(self.fd, ioc, buf)
            return bytes(buf)
        except Exception as e:
            warn(f"Donor GET_FEATURE 0x{report_id:02X} failed: {e}")
            return None

    def set_feature(self, data: bytes) -> bool:
        if self.fd is None or not data:
            return False
        buf = bytearray(data)
        length = len(buf)
        # HIDIOCSFEATURE ioctl number: _IOC(_IOC_WRITE|_IOC_READ, 'H', 0x06, len)
        ioc = (3 << 30) | (length << 16) | (ord('H') << 8) | 0x06
        try:
            fcntl.ioctl(self.fd, ioc, buf)
            return True
        except Exception as e:
            warn(f"Donor SET_FEATURE 0x{data[0]:02X} failed: {e}")
            return False


# -----------------------------
# Bridge
# -----------------------------

class Bridge:
    def __init__(self, ds4_path: Optional[str], donor_path: Optional[str], udc: Optional[str], hidg: Optional[str]):
        self.ds4 = DS4Reader(ds4_path)
        self.donor = DualSenseDonor(donor_path)
        self.gadget = DualSenseGadget(udc=udc)
        if hidg:
            self.gadget.hidg_path = hidg
        self.builder = DualSenseReportBuilder()
        self.running = True
        self._last_host_log = 0.0

    def stop(self, *_: object) -> None:
        self.running = False


    def _ensure_gadget_ready(self) -> None:
        """Create/bind the USB gadget and open hidg. Retries so the bridge stays
        alive and becomes visible as a PS5 controller as soon as UDC/gadget is ready."""
        warned = False
        while self.running:
            try:
                # Recreate gadget object on retry to reset internal state
                udc = self.gadget.udc
                name = self.gadget.name
                self.gadget = DualSenseGadget(name=name, udc=udc)
                self.gadget.setup()
                self.gadget.open_hidg()
                log("Gadget is up. It should now be visible as a DualSense (PS5) controller over USB.")
                return
            except SystemExit as e:
                # die() was used inside setup for some fatal cases; convert to retryable warning.
                if not warned:
                    warn(str(e))
                    warned = True
                log("Waiting for USB gadget/UDC to become available... (fix the issue above, then it will continue)")
                time.sleep(2.0)
            except Exception as e:
                if not warned:
                    warn(f"USB gadget not ready: {e}")
                    warned = True
                log("Waiting for USB gadget/UDC to become available... (load libcomposite/mount configfs/plug OTG)")
                time.sleep(2.0)
    def setup(self) -> None:
        # Setup USB gadget first so the device is visible as a PS5/DualSense controller
        # over USB, then continue once DS4 is connected.
        if self.gadget.hidg_path and os.path.exists(self.gadget.hidg_path):
            log(f"Using pre-configured hidg device: {self.gadget.hidg_path}")
            self.gadget.open_hidg()
        else:
            self._ensure_gadget_ready()
        if not self.running:
            return

        # Optional donor (only when explicitly requested)
        if self.donor.device_path is not None:
            if not self.donor.open():
                warn("DualSense donor not opened; PS5 auth passthrough will be unavailable.")
        else:
            log("No DualSense donor specified (optional). PS5 auth passthrough disabled.")
            log("Tip: connect a real DualSense and pass --donor /dev/hidrawX for auth passthrough.")

        # Open DS4 (keep waiting so we can continue once it is paired/plugged in)
        while self.running and not self.ds4.open():
            log("Waiting for DualShock 4 over USB (/dev/hidraw*)... (gadget is active)")
            time.sleep(1.0)

    def run(self) -> None:
        log("Bridge running. DS4 -> DualSense (USB gadget). Press Ctrl+C to stop.")
        log("Output is active as a DualSense over USB; it will keep running and re-announce on reconnect/pairing attempts.")
        log("Mapping: DS4 Cross/Circle/Square/Triangle -> DualSense Cross/Circle/Square/Triangle (same layout)")
        log("         DS4 Share -> DualSense Create, DS4 Options/PS/Touchpad -> Options/PS/Touchpad")
        next_report = time.monotonic()
        report_interval = 1.0 / 250.0  # 250Hz (DualSense USB native rate)

        while self.running:
            # Reconnect DS4 if needed
            if self.ds4.fd is None:
                if not self.ds4.open():
                    time.sleep(0.5)
                    next_report = time.monotonic()
                    continue

            # Drain DS4 input
            drained = False
            for _ in range(32):
                if not self.ds4.read_once():
                    break
                drained = True
            if not drained and self.ds4.fd is None:
                # read error closed it
                continue

            # Read any output reports from host (rumble/lights) - best effort
            try:
                out = self.gadget.read_output_report()
            except OSError as e:
                if e.errno in (errno.ENODEV, errno.EIO, errno.ESHUTDOWN):
                    warn("USB host disconnected (hidg). Waiting for reconnect...")
                    self.gadget.close()
                    # Wait for gadget/hidg to come back
                    time.sleep(1.0)
                    try:
                        if self.gadget.hidg_path and os.path.exists(self.gadget.hidg_path):
                            self.gadget.open_hidg()
                            log("Reconnected to hidg device.")
                        else:
                            log("hidg device gone; re-running gadget setup.")
                            self.gadget.teardown()
                            self.gadget = DualSenseGadget(udc=self.gadget.udc)
                            self.gadget.setup()
                            self.gadget.open_hidg()
                    except SystemExit:
                        raise
                    except Exception as re:
                        warn(f"Reconnect failed: {re}")
                        time.sleep(1.0)
                    next_report = time.monotonic()
                    continue
                out = None

            if out:
                now = time.monotonic()
                if now - self._last_host_log > 2.0:
                    log(f"Host output report: id=0x{out[0]:02X} len={len(out)} (rumble/light update)")
                    self._last_host_log = now

            # Send input report at fixed rate
            now = time.monotonic()
            if now >= next_report:
                with self.ds4.lock:
                    state = DS4State(**self.ds4.state.__dict__)
                report = self.builder.build(state)
                try:
                    self.gadget.write_input_report(report)
                except OSError as e:
                    if e.errno in (errno.ENODEV, errno.EIO, errno.ESHUTDOWN):
                        warn("USB host disconnected during write.")
                        next_report = time.monotonic() + 0.5
                        continue
                    warn(f"Write failed: {e}")
                # schedule next tick (catch up if we fell behind)
                next_report += report_interval
                if now - next_report > report_interval * 4:
                    next_report = now + report_interval
            else:
                # Sleep until next report or a small poll interval
                sleep_for = min(0.002, max(0.0, next_report - now))
                if sleep_for > 0:
                    time.sleep(sleep_for)

    def shutdown(self) -> None:
        log("Shutting down...")
        try:
            self.ds4.close()
        except Exception:
            pass
        try:
            self.donor.close()
        except Exception:
            pass
        try:
            self.gadget.teardown()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Bridge a DualShock 4 (USB) to a DualSense (PS5) over a Linux USB gadget."
    )
    parser.add_argument('--ds4', help='DS4 hidraw device path (e.g. /dev/hidraw2). Auto-detect if omitted.')
    parser.add_argument('--donor', help='Real DualSense hidraw device for PS5 auth passthrough (optional).')
    parser.add_argument('--udc', help='USB Device Controller name (from /sys/class/udc). Auto-detect if omitted.')
    parser.add_argument('--hidg', help='Use an existing /dev/hidgN device instead of creating a gadget.')
    args = parser.parse_args()

    if os.geteuid() != 0:
        die("Run as root (sudo).")

    init_bridge_log()
    log("=== DS4 -> DualSense (PS5) bridge (USB gadget prototype) ===")

    bridge = Bridge(ds4_path=args.ds4, donor_path=args.donor, udc=args.udc, hidg=args.hidg)

    def handle_signal(_sig, _frame):
        bridge.stop()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        bridge.setup()
        if bridge.running:
            bridge.run()
    finally:
        bridge.shutdown()


if __name__ == '__main__':
    main()
