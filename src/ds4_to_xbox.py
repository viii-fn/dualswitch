#!/usr/bin/env python3
"""
Terminal bridge: DualShock 4 (USB, hidraw) -> Virtual Xbox 360 controller (uinput)

Target: Linux PC (games/Steam that expect an Xbox pad).

Requires: Linux, python3-evdev (python-evdev), root or uinput access.
Run:
  sudo python3 src/ds4_to_xbox.py

Then plug the DualShock 4 into this laptop via USB. A virtual Xbox 360-style
controller will appear and DS4 inputs will be forwarded.
Press Ctrl+C to quit.
"""
from __future__ import annotations

import argparse
import fcntl
import glob
import os
import select
import signal
import struct
import sys
import time
from dataclasses import dataclass
from typing import Optional

from evdev import UInput, AbsInfo, ecodes as e

DS4_VID = 0x054C
DS4_PIDS = {0x05C4, 0x09CC}

HIDIOCGRAWINFO = 0x80084803
HIDIOCGRAWNAME_256 = 0x81004804


def log(msg: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def warn(msg: str) -> None:
    log(f"WARN: {msg}")


def die(msg: str) -> None:
    log(f"ERROR: {msg}")
    sys.exit(1)


def clamp(v: int, lo: int, hi: int) -> int:
    return lo if v < lo else hi if v > hi else v


def ds_to_s16(v: int) -> int:
    # DS4 0..255 center 128 -> signed 16-bit -32768..32767
    v = clamp(v, 0, 255)
    return int(round((v - 128) * 32767 / 127))


def ds_trigger(v: int) -> int:
    # DS4 0..255 -> 0..1023 (common Xbox trigger range)
    v = clamp(v, 0, 255)
    return int(round(v * 1023 / 255))


@dataclass
class DS4State:
    connected: bool = False
    lx: int = 128
    ly: int = 128
    rx: int = 128
    ry: int = 128
    l2: int = 0
    r2: int = 0
    dpad: int = 8
    square: bool = False
    cross: bool = False
    circle: bool = False
    triangle: bool = False
    l1: bool = False
    r1: bool = False
    l2_btn: bool = False
    r2_btn: bool = False
    share: bool = False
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
        except Exception as ex:
            warn(f"Failed to open {path}: {ex}")
            self.fd = None
            return False

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = None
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
        except OSError as ex:
            warn(f"DS4 read error: {ex}")
            self.close()
            return False
        if not data:
            return False
        self.parse_report(data)
        return True


DPAD_MAP = {
    0: (0, -1),  # N
    1: (1, -1),  # NE
    2: (1, 0),   # E
    3: (1, 1),   # SE
    4: (0, 1),   # S
    5: (-1, 1),  # SW
    6: (-1, 0),  # W
    7: (-1, -1), # NW
    8: (0, 0),   # neutral
}


class XboxBridge:
    def __init__(self, ds4_path: Optional[str] = None):
        self.ds4 = DS4Reader(ds4_path)
        self.ui: Optional[UInput] = None
        self.running = True
        self._last = {}

    def stop(self, *_):
        self.running = False

    def setup(self) -> None:
        caps = {
            e.EV_KEY: [
                e.BTN_SOUTH,   # A / Cross
                e.BTN_EAST,    # B / Circle
                e.BTN_NORTH,   # Y / Triangle
                e.BTN_WEST,    # X / Square
                e.BTN_TL,
                e.BTN_TR,
                e.BTN_SELECT,  # Back / Share
                e.BTN_START,   # Start / Options
                e.BTN_MODE,    # Guide / PS
                e.BTN_THUMBL,
                e.BTN_THUMBR,
            ],
            e.EV_ABS: [
                (e.ABS_X, AbsInfo(value=0, min=-32768, max=32767, fuzz=16, flat=128, resolution=0)),
                (e.ABS_Y, AbsInfo(value=0, min=-32768, max=32767, fuzz=16, flat=128, resolution=0)),
                (e.ABS_RX, AbsInfo(value=0, min=-32768, max=32767, fuzz=16, flat=128, resolution=0)),
                (e.ABS_RY, AbsInfo(value=0, min=-32768, max=32767, fuzz=16, flat=128, resolution=0)),
                (e.ABS_Z, AbsInfo(value=0, min=0, max=1023, fuzz=0, flat=0, resolution=0)),    # LT
                (e.ABS_RZ, AbsInfo(value=0, min=0, max=1023, fuzz=0, flat=0, resolution=0)),   # RT
                (e.ABS_HAT0X, AbsInfo(value=0, min=-1, max=1, fuzz=0, flat=0, resolution=0)),
                (e.ABS_HAT0Y, AbsInfo(value=0, min=-1, max=1, fuzz=0, flat=0, resolution=0)),
            ],
        }
        try:
            self.ui = UInput(caps, name='Microsoft X-Box 360 pad', bustype=e.BUS_USB,
                             vendor=0x045e, product=0x028e, version=0x110)
        except PermissionError:
            die("Permission denied creating uinput device. Run as root (sudo) or ensure /dev/uinput is accessible.")
        except Exception as ex:
            die(f"Failed to create virtual Xbox controller (uinput): {ex}")

        log("Created virtual Xbox 360 controller (uinput).")
        log("Plug in your DualShock 4 over USB. Press Ctrl+C to quit.")

    def _emit(self, etype, code, value):
        key = (etype, code)
        if self._last.get(key) == value:
            return
        self._last[key] = value
        self.ui.write(etype, code, value)

    def sync(self, s: DS4State) -> None:
        if self.ui is None:
            return
        # Buttons
        self._emit(e.EV_KEY, e.BTN_SOUTH, 1 if s.cross else 0)
        self._emit(e.EV_KEY, e.BTN_EAST, 1 if s.circle else 0)
        self._emit(e.EV_KEY, e.BTN_WEST, 1 if s.square else 0)
        self._emit(e.EV_KEY, e.BTN_NORTH, 1 if s.triangle else 0)
        self._emit(e.EV_KEY, e.BTN_TL, 1 if s.l1 else 0)
        self._emit(e.EV_KEY, e.BTN_TR, 1 if s.r1 else 0)
        self._emit(e.EV_KEY, e.BTN_SELECT, 1 if s.share else 0)
        self._emit(e.EV_KEY, e.BTN_START, 1 if s.options else 0)
        self._emit(e.EV_KEY, e.BTN_THUMBL, 1 if s.l3 else 0)
        self._emit(e.EV_KEY, e.BTN_THUMBR, 1 if s.r3 else 0)
        self._emit(e.EV_KEY, e.BTN_MODE, 1 if s.ps else 0)

        # Sticks
        self._emit(e.EV_ABS, e.ABS_X, ds_to_s16(s.lx))
        self._emit(e.EV_ABS, e.ABS_Y, ds_to_s16(s.ly))
        self._emit(e.EV_ABS, e.ABS_RX, ds_to_s16(s.rx))
        self._emit(e.EV_ABS, e.ABS_RY, ds_to_s16(s.ry))

        # Triggers
        self._emit(e.EV_ABS, e.ABS_Z, ds_trigger(s.l2))
        self._emit(e.EV_ABS, e.ABS_RZ, ds_trigger(s.r2))

        # Dpad
        hx, hy = DPAD_MAP.get(s.dpad, (0, 0))
        self._emit(e.EV_ABS, e.ABS_HAT0X, hx)
        self._emit(e.EV_ABS, e.ABS_HAT0Y, hy)

        self.ui.syn()

    def run(self) -> None:
        log("Bridge running. DS4 -> Virtual Xbox 360 controller.")
        last_try = 0.0
        while self.running:
            now = time.time()
            if self.ds4.fd is None and now - last_try > 1.0:
                last_try = now
                if not self.ds4.open():
                    log("Waiting for DualShock 4 over USB (/dev/hidraw*)...")
                    time.sleep(1.0)
                    continue

            # drain input
            got = False
            for _ in range(32):
                if not self.ds4.read_once():
                    break
                got = True

            if self.ds4.state.connected:
                self.sync(self.ds4.state)

            if not got:
                time.sleep(0.002)

    def cleanup(self) -> None:
        try:
            self.ds4.close()
        except Exception:
            pass
        if self.ui is not None:
            try:
                self.ui.close()
            except Exception:
                pass
            self.ui = None


def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge DS4 (USB) to a virtual Xbox 360 controller (uinput)")
    parser.add_argument('--ds4', help='DS4 hidraw device (e.g. /dev/hidraw0). Auto-detect if omitted.')
    args = parser.parse_args()

    if os.geteuid() != 0:
        # uinput usually needs root
        warn("Not running as root; uinput may fail. If it does, rerun with sudo.")

    bridge = XboxBridge(ds4_path=args.ds4)
    signal.signal(signal.SIGINT, bridge.stop)
    signal.signal(signal.SIGTERM, bridge.stop)
    try:
        bridge.setup()
        bridge.run()
    finally:
        bridge.cleanup()
        log("Exited.")


if __name__ == '__main__':
    main()
