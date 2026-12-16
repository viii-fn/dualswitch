#!/usr/bin/env python3
"""
Terminal bridge: DualShock 4 (USB) -> DualSense (PS5) controller (Bluetooth)
Target: PlayStation 5 (and PC for testing)

Requires: Linux, BlueZ (/usr/lib/bluetooth/bluetoothd), python3-dbus, python3-gi, root.
Run:
  sudo python3 src/ds4_to_ps5.py

Then on the PS5: Settings -> Accessories -> General -> Bluetooth Accessories.
The device appears as "Wireless Controller" (DualSense). Put the PS5 in pairing mode and select it.

Notes:
- This script automatically manages an isolated bluetoothd instance with:
  - `--compat` (SDP socket enabled)
  - `--noplugin=input,audio,a2dp,avrcp,...` (frees L2CAP PSM 17/19)
  - Temporary config setting Name='Wireless Controller', Class=0x002508,
    DeviceID=usb:054C:0CE6:0100 (Sony DualSense PnP ID)
- On exit (Ctrl+C), it restores systemd's normal bluetooth.service.
"""
from __future__ import annotations

import argparse
import atexit
import errno
import fcntl
import glob
import os
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import zlib
from dataclasses import dataclass
from typing import Optional

# -----------------------------
# Constants
# -----------------------------
DS4_VID = 0x054C
DS4_PIDS = {0x05C4, 0x09CC}

# DualSense (real controller) IDs - used for optional auth donor
DS_VID = 0x054C
DS_PID = 0x0CE6

TARGET_NAME = "Wireless Controller"
TARGET_CLASS = 0x002508  # Limited Discoverable + Peripheral + Gamepad
TARGET_VID = 0x054C
TARGET_PID = 0x0CE6

PSM_HID_CONTROL = 17
PSM_HID_INTERRUPT = 19

HIDIOCGRAWINFO = 0x80084803
HIDIOCGRAWNAME_256 = 0x81004804

RUNTIME_DIR = "/tmp/dualswitch-ps5"
ADAPTER_STATE_DIRS = tuple(dict.fromkeys((RUNTIME_DIR, '/tmp/dualswitch', '/tmp/dualswitch-ps5')))
HOST_MAC_FILE = os.path.join(RUNTIME_DIR, 'last_ps5_mac')

# Switch button masks
# byte 3 (right)
SW_Y = 0x01
SW_X = 0x02
SW_B = 0x04
SW_A = 0x08
SW_SR_R = 0x10
SW_SL_R = 0x20
SW_R = 0x40
SW_ZR = 0x80
# byte 4 (shared)
SW_MINUS = 0x01
SW_PLUS = 0x02
SW_RSTICK = 0x04
SW_LSTICK = 0x08
SW_HOME = 0x10
SW_CAPTURE = 0x20
# byte 5 (left)
SW_DOWN = 0x01
SW_UP = 0x02
SW_RIGHT = 0x04
SW_LEFT = 0x08
SW_SR_L = 0x10
SW_SL_L = 0x20
SW_L = 0x40
SW_ZL = 0x80

HAT = {
    (0, 0): 0x08,   # neutral
    (0, -1): 0x00,  # up
    (1, -1): 0x01,  # up-right
    (1, 0): 0x02,   # right
    (1, 1): 0x03,   # down-right
    (0, 1): 0x04,   # down
    (-1, 1): 0x05,  # down-left
    (-1, 0): 0x06,  # left
    (-1, -1): 0x07, # up-left
}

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


def valid_mac(mac: Optional[str]) -> bool:
    if not mac:
        return False
    parts = mac.strip().split(':')
    return (
        len(parts) == 6
        and all(len(p) == 2 for p in parts)
        and all(c in '0123456789abcdefABCDEF' for p in parts for c in p)
    )


def mac_str_to_bytes(mac: str) -> bytes:
    parts = mac.strip().split(':')
    if len(parts) != 6:
        return bytes.fromhex('001122334455')
    return bytes(int(p, 16) for p in parts)


def load_last_host_mac() -> Optional[str]:
    try:
        with open(HOST_MAC_FILE) as f:
            mac = f.read().strip()
        if valid_mac(mac):
            return mac.upper()
    except OSError:
        pass
    return None


def save_last_host_mac(mac: Optional[str]) -> None:
    if not valid_mac(mac):
        return
    try:
        os.makedirs(RUNTIME_DIR, exist_ok=True)
        with open(HOST_MAC_FILE, 'w') as f:
            f.write(mac.strip().upper() + '\n')
    except OSError:
        pass


def mac_bytes_reversed(mac: str) -> bytes:
    return mac_str_to_bytes(mac)[::-1]


def pack_stick(x: int, y: int) -> bytes:
    # x,y: 0..4095
    x &= 0xFFF
    y &= 0xFFF
    b0 = x & 0xFF
    b1 = ((x >> 8) & 0x0F) | ((y & 0x0F) << 4)
    b2 = (y >> 4) & 0xFF
    return bytes([b0, b1, b2])


def axis_ds_to_sw(v: int) -> int:
    # DS 0..255 (center ~128) -> Switch 0..4095 (center 2048 = 0x800)
    if v == 128:
        return 0x800
    if v < 128:
        return clamp(int(round(v * 0x800 / 128)), 0, 0x800)
    return clamp(0x800 + int(round((v - 128) * 0x7FF / 127)), 0x800, 0xFFF)


def axis_ds_to_sw_inv(v: int) -> int:
    return 0xFFF - axis_ds_to_sw(v)


# -----------------------------
# Authentic Nintendo Switch Pro Controller SDP record
# -----------------------------
# 0x0001 ServiceClassIDList = 0x1124 (HumanInterfaceDeviceServiceClassID)
# 0x0009 BluetoothProfileDescriptorList = [[0x1124, 0x0100]]
# 0x0206 HIDDescriptorList = DualSense HID Report Descriptor

# Minimal DualSense HID report descriptor for Bluetooth (input report 0x31, output 0x31)
# This is a pragmatic descriptor covering the main controls.
DUALSENSE_BT_HID_DESCRIPTOR = bytes([
    0x05, 0x01,        # Usage Page (Generic Desktop Ctrls)
    0x09, 0x05,        # Usage (Game Pad)
    0xA1, 0x01,        # Collection (Application)
    0x85, 0x31,        #   Report ID (49)

    # 2 bytes vendor/tag + seq
    0x06, 0x00, 0xFF,  #   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x20,        #   Usage (0x20)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x02,        #   Report Count (2)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Sticks X,Y,Z,Rz
    0x05, 0x01,        #   Usage Page (Generic Desktop Ctrls)
    0x09, 0x30,        #   Usage (X)
    0x09, 0x31,        #   Usage (Y)
    0x09, 0x32,        #   Usage (Z)
    0x09, 0x35,        #   Usage (Rz)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x04,        #   Report Count (4)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Triggers L2,R2
    0x09, 0x33,        #   Usage (Rx)
    0x09, 0x34,        #   Usage (Ry)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x02,        #   Report Count (2)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # seq counter
    0x06, 0x00, 0xFF,  #   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x21,        #   Usage (0x21)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x01,        #   Report Count (1)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Hat + 4 face buttons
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
    0x29, 0x04,        #   Usage Maximum (0x04)
    0x15, 0x00,        #   Logical Minimum (0)
    0x25, 0x01,        #   Logical Maximum (1)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x04,        #   Report Count (4)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # 8 buttons
    0x19, 0x05,        #   Usage Minimum (0x05)
    0x29, 0x0C,        #   Usage Maximum (0x0C)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x08,        #   Report Count (8)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # PS/Tpad/Mute + 5 padding
    0x19, 0x0D,        #   Usage Minimum (0x0D)
    0x29, 0x0F,        #   Usage Maximum (0x0F)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x03,        #   Report Count (3)
    0x81, 0x02,        #   Input (Data,Var,Abs)
    0x75, 0x01,        #   Report Size (1)
    0x95, 0x05,        #   Report Count (5)
    0x81, 0x03,        #   Input (Const,Var,Abs)

    # Vendor payload (rest of 78-byte report: 78-1(report id)-12(header/buttons)=65 bytes)
    0x06, 0x00, 0xFF,  #   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x22,        #   Usage (0x22)
    0x15, 0x00,        #   Logical Minimum (0)
    0x26, 0xFF, 0x00,  #   Logical Maximum (255)
    0x75, 0x08,        #   Report Size (8)
    0x95, 0x41,        #   Report Count (65)
    0x81, 0x02,        #   Input (Data,Var,Abs)

    # Output report 0x31 (BT rumble/lights) - 77 bytes payload
    0x85, 0x31,        #   Report ID (49)
    0x09, 0x23,        #   Usage (0x23)
    0x95, 0x4D,        #   Report Count (77)
    0x91, 0x02,        #   Output (Data,Var,Abs)

    # Feature reports used by PS5 auth / identification
    0x85, 0x05,        #   Report ID (5)
    0x09, 0x24,        #   Usage (0x24)
    0x95, 0x29,        #   Report Count (41)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x09,        #   Report ID (9)
    0x09, 0x25,        #   Usage (0x25)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0x20,        #   Report ID (0x20)
    0x09, 0x26,        #   Usage (0x26)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF1,        #   Report ID (0xF1) auth
    0x09, 0x27,        #   Usage (0x27)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF2,        #   Report ID (0xF2) auth
    0x09, 0x28,        #   Usage (0x28)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0x85, 0xF3,        #   Report ID (0xF3) auth (GET)
    0x09, 0x29,        #   Usage (0x29)
    0x95, 0x3F,        #   Report Count (63)
    0xB1, 0x02,        #   Feature (Data,Var,Abs)

    0xC0,              # End Collection
])

HID_REPORT_DESCRIPTOR_HEX = DUALSENSE_BT_HID_DESCRIPTOR.hex()

HID_REPORT_DESCRIPTOR_HEX = DUALSENSE_BT_HID_DESCRIPTOR.hex()

SDP_XML = f'''<?xml version="1.0" encoding="UTF-8" ?>
<record>
  <attribute id="0x0001">
    <sequence>
      <uuid value="0x1124"/>
    </sequence>
  </attribute>
  <attribute id="0x0004">
    <sequence>
      <sequence>
        <uuid value="0x0100"/>
        <uint16 value="0x0011"/>
      </sequence>
      <sequence>
        <uuid value="0x0011"/>
      </sequence>
    </sequence>
  </attribute>
  <attribute id="0x0005">
    <sequence>
      <uuid value="0x1002"/>
    </sequence>
  </attribute>
  <attribute id="0x0006">
    <sequence>
      <uint16 value="0x656e"/>
      <uint16 value="0x006a"/>
      <uint16 value="0x0100"/>
    </sequence>
  </attribute>
  <attribute id="0x0009">
    <sequence>
      <sequence>
        <uuid value="0x1124"/>
        <uint16 value="0x0100"/>
      </sequence>
    </sequence>
  </attribute>
  <attribute id="0x000d">
    <sequence>
      <sequence>
        <sequence>
          <uuid value="0x0100"/>
          <uint16 value="0x0013"/>
        </sequence>
        <sequence>
          <uuid value="0x0011"/>
        </sequence>
      </sequence>
    </sequence>
  </attribute>
  <attribute id="0x0100">
    <text value="Wireless Gamepad"/>
  </attribute>
  <attribute id="0x0101">
    <text value="Gamepad"/>
  </attribute>
  <attribute id="0x0102">
    <text value="Nintendo"/>
  </attribute>
  <attribute id="0x0200">
    <uint16 value="0x0100"/>
  </attribute>
  <attribute id="0x0201">
    <uint16 value="0x0111"/>
  </attribute>
  <attribute id="0x0202">
    <uint8 value="0x08"/>
  </attribute>
  <attribute id="0x0203">
    <uint8 value="0x00"/>
  </attribute>
  <attribute id="0x0204">
    <boolean value="true"/>
  </attribute>
  <attribute id="0x0205">
    <boolean value="true"/>
  </attribute>
  <attribute id="0x0206">
    <sequence>
      <sequence>
        <uint8 value="0x22"/>
        <text encoding="hex" value="{HID_REPORT_DESCRIPTOR_HEX}"/>
      </sequence>
    </sequence>
  </attribute>
  <attribute id="0x0207">
    <sequence>
      <sequence>
        <uint16 value="0x0409"/>
        <uint16 value="0x0100"/>
      </sequence>
    </sequence>
  </attribute>
  <attribute id="0x020b">
    <uint16 value="0x0100"/>
  </attribute>
  <attribute id="0x020c">
    <uint16 value="0x0C80"/>
  </attribute>
  <attribute id="0x020d">
    <boolean value="false"/>
  </attribute>
  <attribute id="0x020e">
    <boolean value="true"/>
  </attribute>
  <attribute id="0x020f">
    <uint16 value="0x0640"/>
  </attribute>
  <attribute id="0x0210">
    <uint16 value="0x0320"/>
  </attribute>
</record>
'''


# -----------------------------
# Managed BlueZ daemon + D-Bus Agent/Profile
# -----------------------------

def find_bluetoothd() -> str:
    for candidate in (
        shutil.which('bluetoothd'),
        '/usr/lib/bluetooth/bluetoothd',
        '/usr/libexec/bluetooth/bluetoothd',
    ):
        if candidate and os.path.exists(candidate):
            return candidate
    die("Could not find bluetoothd binary.")
    return ''


class BlueZManager:
    """Manages an isolated bluetoothd + D-Bus Agent1 + HID Profile1 SDP record."""

    def __init__(self, manage_daemon: bool = True):
        self.manage_daemon = manage_daemon
        self.proc: Optional[subprocess.Popen] = None
        self.log_file = None
        self.was_service_active = False
        self.was_service_masked = False
        self.bus = None
        self.mainloop = None
        self.glib_thread: Optional[threading.Thread] = None
        self.profile_path = '/dualswitch/procontroller'
        self.agent_path = '/dualswitch/agent'
        self.profile_registered = False
        self.agent_registered = False
        self.saved_adapter_state: dict[str, str] = {}

    def _capture_adapter_state(self) -> None:
        """Remember the system adapter state before the script hides/changes it."""
        state: dict[str, str] = {}
        try:
            r = run(['busctl', '--system', 'get-property', 'org.bluez', '/org/bluez/hci0',
                     'org.bluez.Adapter1', 'Alias'])
            if r.returncode == 0:
                parts = r.stdout.strip().split(None, 1)
                if len(parts) == 2:
                    state['Alias'] = parts[1].strip('"')
            for prop in ('Name', 'Powered', 'Discoverable', 'Pairable',
                         'DiscoverableTimeout', 'PairableTimeout'):
                r = run(['busctl', '--system', 'get-property', 'org.bluez', '/org/bluez/hci0',
                         'org.bluez.Adapter1', prop])
                if r.returncode == 0:
                    parts = r.stdout.strip().split(None, 1)
                    if len(parts) == 2:
                        state[prop] = parts[1].strip('"')
        except Exception:
            pass
        try:
            r = run(['hciconfig', 'hci0'])
            for line in r.stdout.splitlines():
                s = line.strip()
                if s.startswith('Class:'):
                    state['HciClass'] = s.split(':', 1)[1].strip()
                    break
        except Exception:
            pass
        self.saved_adapter_state = state
        try:
            os.makedirs(RUNTIME_DIR, exist_ok=True)
            with open(os.path.join(RUNTIME_DIR, 'adapter_state'), 'w') as f:
                for k, v in state.items():
                    f.write(f'{k}={v}\n')
        except Exception:
            pass

    @staticmethod
    def _load_saved_adapter_state() -> dict[str, str]:
        # Either bridge may have saved state; use the newest snapshot.
        best_path = None
        best_mtime = -1.0
        for d in ADAPTER_STATE_DIRS:
            path = os.path.join(d, 'adapter_state')
            try:
                mtime = os.path.getmtime(path)
            except OSError:
                continue
            if mtime > best_mtime:
                best_mtime = mtime
                best_path = path
        if not best_path:
            return {}
        state: dict[str, str] = {}
        try:
            with open(best_path) as f:
                for line in f:
                    if '=' in line:
                        k, v = line.rstrip('\n').split('=', 1)
                        state[k] = v
        except Exception:
            pass
        return state

    @staticmethod
    def _restore_adapter_state(state: dict[str, str]) -> None:
        if not state:
            for d in ADAPTER_STATE_DIRS:
                try:
                    os.remove(os.path.join(d, 'adapter_state'))
                except OSError:
                    pass
            return
        log("Restoring Bluetooth adapter alias/class/name...")
        props = [
            ('Alias', 's'), ('Name', 's'), ('Powered', 'b'),
            ('Discoverable', 'b'), ('Pairable', 'b'),
            ('DiscoverableTimeout', 'u'), ('PairableTimeout', 'u'),
        ]
        for prop, sig in props:
            val = state.get(prop)
            if val is None:
                continue
            try:
                run(['busctl', '--system', 'set-property', 'org.bluez', '/org/bluez/hci0',
                     'org.bluez.Adapter1', prop, sig, val])
            except Exception:
                pass
        hci_class = state.get('HciClass')
        if hci_class:
            try:
                run(['hciconfig', 'hci0', 'class', hci_class])
            except Exception:
                pass
        name = state.get('Name') or state.get('Alias')
        if name:
            try:
                run(['btmgmt', 'name', name])
            except Exception:
                pass
        for d in ADAPTER_STATE_DIRS:
            try:
                os.remove(os.path.join(d, 'adapter_state'))
            except OSError:
                pass

    def _wait_no_bluetoothd(self, timeout: float = 5.0) -> None:
        deadline = time.time() + timeout
        while time.time() < deadline:
            r = run(['pgrep', '-x', 'bluetoothd'])
            if r.returncode != 0:
                return
            time.sleep(0.1)

    def start_daemon(self) -> None:
        if not self.manage_daemon:
            return

        atexit.register(BlueZManager.repair_system_bluetooth)
        self._capture_adapter_state()

        r_act = run(['systemctl', 'is-active', 'bluetooth'])
        r_en = run(['systemctl', 'is-enabled', 'bluetooth'])
        prior_marker = (
            os.path.exists(os.path.join(RUNTIME_DIR, 'service_managed'))
            or os.path.exists(os.path.join(RUNTIME_DIR, 'main.conf'))
        )
        if prior_marker:
            # Recover original state if a previous run crashed before cleanup()
            self.was_service_active = True
            self.was_service_masked = False
        else:
            self.was_service_active = (r_act.stdout.strip() == 'active')
            self.was_service_masked = (r_en.stdout.strip() == 'masked')

        os.makedirs(RUNTIME_DIR, exist_ok=True)
        with open(os.path.join(RUNTIME_DIR, 'service_managed'), 'w') as f:
            f.write('1\n')

        log("Stopping system bluetooth.service temporarily (will restore on exit)...")
        if not self.was_service_masked:
            run(['systemctl', 'mask', '--now', 'bluetooth'])
        else:
            run(['systemctl', 'stop', 'bluetooth'])

        run(['pkill', '-x', 'bluetoothd'])
        self._wait_no_bluetoothd(3.0)
        if run(['pgrep', '-x', 'bluetoothd']).returncode == 0:
            run(['pkill', '-9', '-x', 'bluetoothd'])
            self._wait_no_bluetoothd(2.0)

        os.makedirs(RUNTIME_DIR, exist_ok=True)
        conf_path = os.path.join(RUNTIME_DIR, 'main.conf')
        with open(conf_path, 'w') as f:
            f.write(
                "[General]\n"
                f"Name = {TARGET_NAME}\n"
                f"Class = 0x{TARGET_CLASS:06X}\n"
                f"DeviceID = usb:{TARGET_VID:04X}:{TARGET_PID:04X}:0100\n"
                "ControllerMode = bredr\n"
                "DiscoverableTimeout = 0\n"
                "PairableTimeout = 0\n"
                "AlwaysPairable = true\n"
                "JustWorksRepairing = always\n"
                "FastConnectable = true\n"
                "ReverseServiceDiscovery = false\n"
                "RefreshDiscovery = false\n"
                "TemporaryTimeout = 0\n"
            )

        btd = find_bluetoothd()
        log_path = os.path.join(RUNTIME_DIR, 'bluetoothd.log')
        self.log_file = open(log_path, 'w')

        disabled_plugins = ','.join([
            'input', 'audio', 'a2dp', 'avrcp', 'network', 'policy',
            'autopair', 'hostname', 'battery', 'deviceinfo', 'scanparam',
            'bap', 'bass', 'tmap', 'gmap', 'csip', 'micp', 'midi', 'asha',
        ])
        cmd = [
            btd, '-n', '-C', '-d',
            '-P', disabled_plugins,
            '-f', conf_path,
        ]
        log(f"Starting isolated bluetoothd ({btd})...")
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.DEVNULL,
            stdout=self.log_file,
            stderr=subprocess.STDOUT,
        )

        # Wait for org.bluez on system D-Bus (attach GLib mainloop BEFORE first SystemBus() call)
        import dbus
        from dbus.mainloop.glib import DBusGMainLoop
        DBusGMainLoop(set_as_default=True)
        bus = dbus.SystemBus()
        deadline = time.time() + 6.0
        while time.time() < deadline:
            if self.proc.poll() is not None:
                die(f"bluetoothd exited early (rc={self.proc.returncode}). Check {log_path}")
            try:
                if bus.name_has_owner('org.bluez'):
                    # Give adapter a moment to register
                    time.sleep(0.4)
                    return
            except Exception:
                pass
            time.sleep(0.1)
        die(f"Timed out waiting for org.bluez on D-Bus. Check {log_path}")

    def setup_dbus_and_sdp(self) -> str:
        import dbus
        import dbus.service
        from dbus.mainloop.glib import DBusGMainLoop
        from gi.repository import GLib

        DBusGMainLoop(set_as_default=True)
        self.bus = dbus.SystemBus()

        # Capture before any adapter properties are changed, even with --no-daemon.
        if not self.saved_adapter_state:
            atexit.register(BlueZManager.repair_system_bluetooth)
            self._capture_adapter_state()

        class AutoAcceptAgent(dbus.service.Object):
            @dbus.service.method('org.bluez.Agent1', in_signature='', out_signature='')
            def Release(self):
                pass

            @dbus.service.method('org.bluez.Agent1', in_signature='os', out_signature='')
            def AuthorizeService(self, device, uuid):
                log(f"Agent: AuthorizeService {device} uuid={uuid}")

            @dbus.service.method('org.bluez.Agent1', in_signature='o', out_signature='s')
            def RequestPinCode(self, device):
                log(f"Agent: RequestPinCode {device} -> 0000")
                return '0000'

            @dbus.service.method('org.bluez.Agent1', in_signature='o', out_signature='u')
            def RequestPasskey(self, device):
                log(f"Agent: RequestPasskey {device} -> 0")
                return dbus.UInt32(0)

            @dbus.service.method('org.bluez.Agent1', in_signature='ouq', out_signature='')
            def DisplayPasskey(self, device, passkey, entered):
                log(f"Agent: DisplayPasskey {device} {passkey:06d}")

            @dbus.service.method('org.bluez.Agent1', in_signature='os', out_signature='')
            def DisplayPinCode(self, device, pincode):
                log(f"Agent: DisplayPinCode {device} {pincode}")

            @dbus.service.method('org.bluez.Agent1', in_signature='ou', out_signature='')
            def RequestConfirmation(self, device, passkey):
                log(f"Agent: RequestConfirmation {device} {passkey:06d} (auto-accepted)")

            @dbus.service.method('org.bluez.Agent1', in_signature='o', out_signature='')
            def RequestAuthorization(self, device):
                log(f"Agent: RequestAuthorization {device} (auto-accepted)")

            @dbus.service.method('org.bluez.Agent1', in_signature='', out_signature='')
            def Cancel(self):
                log("Agent: Cancel")

        class HidSdpProfile(dbus.service.Object):
            @dbus.service.method('org.bluez.Profile1', in_signature='', out_signature='')
            def Release(self):
                pass

            @dbus.service.method('org.bluez.Profile1', in_signature='oha{sv}', out_signature='')
            def NewConnection(self, path, fd, properties):
                log(f"Profile1: NewConnection {path}")

            @dbus.service.method('org.bluez.Profile1', in_signature='o', out_signature='')
            def RequestDisconnection(self, path):
                log(f"Profile1: RequestDisconnection {path}")

        self._agent_obj = AutoAcceptAgent(self.bus, self.agent_path)
        self._profile_obj = HidSdpProfile(self.bus, self.profile_path)

        # Register Agent1
        agent_mgr = dbus.Interface(
            self.bus.get_object('org.bluez', '/org/bluez'),
            'org.bluez.AgentManager1',
        )
        agent_mgr.RegisterAgent(self.agent_path, 'NoInputNoOutput')
        agent_mgr.RequestDefaultAgent(self.agent_path)
        self.agent_registered = True
        log("Registered BlueZ pairing agent (NoInputNoOutput).")

        # Register HID SDP record via ProfileManager1 (without PSM so bluetoothd doesn't bind PSM 17)
        prof_mgr = dbus.Interface(
            self.bus.get_object('org.bluez', '/org/bluez'),
            'org.bluez.ProfileManager1',
        )
        opts = {
            'ServiceRecord': SDP_XML,
            'Role': 'server',
            'RequireAuthentication': False,
            'RequireAuthorization': False,
        }
        prof_mgr.RegisterProfile(
            self.profile_path,
            '00001124-0000-1000-8000-00805f9b34fb',
            opts,
        )
        self.profile_registered = True
        log("Registered DualSense/Wireless Controller HID SDP record via BlueZ ProfileManager1.")

        # Start GLib mainloop so D-Bus Agent/Profile callbacks are served promptly
        self.mainloop = GLib.MainLoop()
        self.glib_thread = threading.Thread(target=self.mainloop.run, daemon=True)
        self.glib_thread.start()

        # Find adapter via ObjectManager
        om = dbus.Interface(
            self.bus.get_object('org.bluez', '/'),
            'org.freedesktop.DBus.ObjectManager',
        )
        adapter_path = None
        adapter_mac = None
        deadline = time.time() + 5.0
        while time.time() < deadline and not adapter_path:
            objs = om.GetManagedObjects()
            for path, ifaces in objs.items():
                if 'org.bluez.Adapter1' in ifaces:
                    adapter_path = str(path)
                    adapter_mac = str(ifaces['org.bluez.Adapter1'].get('Address', ''))
                    break
            if not adapter_path:
                time.sleep(0.1)

        if not adapter_path or not adapter_mac:
            die("No Bluetooth adapter found under org.bluez.")

        # Configure adapter via D-Bus properties (explicit ssv signature avoids introspection race)
        props = dbus.Interface(
            self.bus.get_object('org.bluez', adapter_path, introspect=False),
            'org.freedesktop.DBus.Properties',
        )
        props.Set('org.bluez.Adapter1', 'Powered', dbus.Boolean(True), signature='ssv')
        props.Set('org.bluez.Adapter1', 'Alias', dbus.String(TARGET_NAME), signature='ssv')
        props.Set('org.bluez.Adapter1', 'DiscoverableTimeout', dbus.UInt32(0), signature='ssv')
        props.Set('org.bluez.Adapter1', 'PairableTimeout', dbus.UInt32(0), signature='ssv')
        props.Set('org.bluez.Adapter1', 'Pairable', dbus.Boolean(True), signature='ssv')
        props.Set('org.bluez.Adapter1', 'Discoverable', dbus.Boolean(True), signature='ssv')

        # Ensure Class is 0x002508 and name is Pro Controller on HCI level too
        hci_idx = adapter_path.rsplit('hci', 1)[-1]
        hci_dev = f'hci{hci_idx}' if hci_idx.isdigit() else 'hci0'
        run(['btmgmt', 'name', TARGET_NAME])
        run(['hciconfig', hci_dev, 'class', f'0x{TARGET_CLASS:06X}'])
        run(['hciconfig', hci_dev, 'piscan'])

        # Log effective adapter state and SDP services
        r_hci = run(['hciconfig', hci_dev])
        for line in r_hci.stdout.splitlines():
            s = line.strip()
            if s.startswith(('Name:', 'Class:', 'UP ', 'BD Address:')):
                log(f"HCI: {s}")

        r_sdp = run(['sdptool', 'browse', 'local'])
        if r_sdp.returncode == 0:
            services = [
                ln.strip() for ln in r_sdp.stdout.splitlines()
                if 'Service Name:' in ln or '0x057e' in ln.lower() or '0x2009' in ln.lower() or '0x1124' in ln.lower() or '0x1200' in ln.lower()
            ]
            if services:
                log("Local SDP summary: " + " | ".join(services[:8]))

        return adapter_mac

    def trust_device(self, mac: str) -> None:
        if not self.bus or not mac:
            return
        try:
            import dbus
            dev_path = f"/org/bluez/hci0/dev_{mac.upper().replace(':', '_')}"
            props = dbus.Interface(
                self.bus.get_object('org.bluez', dev_path, introspect=False),
                'org.freedesktop.DBus.Properties',
            )
            props.Set('org.bluez.Device1', 'Trusted', dbus.Boolean(True), signature='ssv')
            log(f"Marked {mac} as Trusted in BlueZ.")
        except Exception:
            pass

    def stop(self) -> None:
        if getattr(self, '_cleaned', False):
            return
        self._cleaned = True
        try:
            if self.bus:
                try:
                    import dbus
                    if self.profile_registered:
                        prof_mgr = dbus.Interface(
                            self.bus.get_object('org.bluez', '/org/bluez'),
                            'org.bluez.ProfileManager1',
                        )
                        prof_mgr.UnregisterProfile(self.profile_path)
                except Exception:
                    pass
                try:
                    import dbus
                    if self.agent_registered:
                        agent_mgr = dbus.Interface(
                            self.bus.get_object('org.bluez', '/org/bluez'),
                            'org.bluez.AgentManager1',
                        )
                        agent_mgr.UnregisterAgent(self.agent_path)
                except Exception:
                    pass

            if self.mainloop:
                try:
                    self.mainloop.quit()
                except Exception:
                    pass

            if self.proc:
                log("Stopping isolated bluetoothd...")
                try:
                    self.proc.terminate()
                    self.proc.wait(timeout=3.0)
                except Exception:
                    try:
                        self.proc.kill()
                        self.proc.wait(timeout=2.0)
                    except Exception:
                        pass
                self.proc = None

            if self.log_file:
                try:
                    self.log_file.close()
                except Exception:
                    pass
                self.log_file = None
        finally:
            if self.manage_daemon:
                self._restore_system_bluetooth()

    def _restore_system_bluetooth(self) -> None:
        log("Restoring system bluetooth.service...")
        state = self.saved_adapter_state or BlueZManager._load_saved_adapter_state()
        # Unmask/start unconditionally (best-effort): leaving bluetooth masked is worse.
        run(['systemctl', 'unmask', 'bluetooth'])
        # Stop any lingering isolated bluetoothd so the system daemon can bind HCI.
        try:
            r = run(['pgrep', '-a', 'bluetoothd'])
            if '-noplugin=' in (r.stdout or '') or RUNTIME_DIR in (r.stdout or ''):
                run(['pkill', '-x', 'bluetoothd'])
                self._wait_no_bluetoothd(2.0)
        except Exception:
            pass
        run(['systemctl', 'start', 'bluetooth'])
        try:
            r = run(['systemctl', 'is-active', 'bluetooth'])
            if r.stdout.strip() != 'active':
                run(['systemctl', 'restart', 'bluetooth'])
        except Exception:
            pass
        BlueZManager._restore_adapter_state(state)
        for fname in ('service_managed', 'main.conf'):
            try:
                os.remove(os.path.join(RUNTIME_DIR, fname))
            except OSError:
                pass

    @staticmethod
    def repair_system_bluetooth() -> None:
        """Best-effort restore system bluetooth (for --restore / atexit)."""
        state = BlueZManager._load_saved_adapter_state()
        try:
            run(['systemctl', 'unmask', 'bluetooth'])
        except Exception:
            pass
        try:
            r = run(['pgrep', '-a', 'bluetoothd'])
            out = (r.stdout or '')
            if '-noplugin=' in out or RUNTIME_DIR in out or '/tmp/dualswitch-ps5' in out:
                run(['pkill', '-x', 'bluetoothd'])
                time.sleep(0.5)
        except Exception:
            pass
        try:
            run(['systemctl', 'start', 'bluetooth'])
        except Exception:
            pass
        try:
            r = run(['systemctl', 'is-active', 'bluetooth'])
            if r.stdout.strip() != 'active':
                run(['systemctl', 'restart', 'bluetooth'])
        except Exception:
            pass
        BlueZManager._restore_adapter_state(state)
        for d in (RUNTIME_DIR, '/tmp/dualswitch-ps5'):
            for fname in ('service_managed', 'main.conf'):
                try:
                    os.remove(os.path.join(d, fname))
                except OSError:
                    pass


    def cleanup(self) -> None:
        self.stop()


# -----------------------------
# L2CAP HID sockets (server side = controller/device)
# -----------------------------

# Linux: SOL_BLUETOOTH / BT_POWER. Bluetooth sockets force the ACL into active
# mode by default, which cancels sniff mode on every send. The Switch puts the
# link into sniff mode (Sniff Attempt 1) once the controller is registered as a
# real player, and treats the resulting "Mode Change Event" error as fatal: it
# tears the HID channels down about a second later. That is exactly what made
# the link die the moment you left "Change Grip/Order". Clearing BT_POWER stops
# the kernel from forcing active mode and the link survives.
SOL_BLUETOOTH = 274
BT_POWER = 9


def allow_sniff(s: socket.socket) -> None:
    try:
        s.setsockopt(SOL_BLUETOOTH, BT_POWER, 0)
    except OSError as e:
        warn(f"setsockopt(BT_POWER, 0) failed: {e}")


def make_l2cap_listen(addr: str, psm: int) -> socket.socket:
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    allow_sniff(s)
    # Keep kernel default BT_SECURITY_LOW (level=1, key_size=0)
    try:
        s.bind((addr, psm))
    except OSError as e:
        if e.errno == errno.EACCES:
            die(f"Permission denied binding L2CAP PSM {psm}. Run as root (sudo).")
        if e.errno == errno.EADDRINUSE:
            die(f"L2CAP PSM {psm} is already in use (another HID service/bluetoothd input plugin is holding it).")
        raise
    s.listen(2)
    s.setblocking(False)
    return s


def accept_l2cap(server: socket.socket) -> Optional[tuple[socket.socket, tuple]]:
    try:
        conn, addr = server.accept()
        conn.setblocking(False)
        # Must be set on the accepted socket: this is the one that sends.
        allow_sniff(conn)
        return conn, addr
    except BlockingIOError:
        return None
    except Exception as e:
        warn(f"accept failed: {e}")
        return None


# -----------------------------
# DualSense (PS5) state / report
# -----------------------------

@dataclass
class DS5State:
    lx: int = 0x80
    ly: int = 0x80
    rx: int = 0x80
    ry: int = 0x80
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
    create: bool = False
    options: bool = False
    l3: bool = False
    r3: bool = False
    ps: bool = False
    tpad: bool = False
    mute: bool = False


def _crc32_seeded(seed: int, data: bytes) -> int:
    # PS BT reports use CRC32 over (seed_byte + data).
    # Input (controller->host) seed = 0xA1, Output (host->controller) seed = 0xA2.
    return zlib.crc32(bytes([seed & 0xFF]) + data) & 0xFFFFFFFF


def build_dualsense_bt_report(state: DS5State, seq: int) -> bytes:
    """Build a DualSense Bluetooth input report (0x31), 78 bytes total.

    Layout (matches Linux hid-playstation.c dualsense_input_report over BT):
      [0]    0x31  report id
      [1]    seq   (low bits used as counter; bit0 set for BT input)
      [2..]  dualsense_input_report fields (starts at x)
      [-4..] CRC32 over (0xA2 || report[0:74])
    """
    rep = bytearray(78)
    rep[0] = 0x31  # report id
    rep[1] = (seq & 0xFF)  # sequence

    # dualsense_input_report starts at offset 2
    # 2: x, 3: y, 4: rx, 5: ry, 6: z(L2), 7: rz(R2)
    rep[2] = clamp(state.lx, 0, 255)
    rep[3] = clamp(state.ly, 0, 255)
    rep[4] = clamp(state.rx, 0, 255)
    rep[5] = clamp(state.ry, 0, 255)
    rep[6] = clamp(state.l2, 0, 255)
    rep[7] = clamp(state.r2, 0, 255)
    rep[8] = 0x00  # seq counter / vendor byte

    # buttons[0]: hat (low nibble) + square/cross/circle/triangle (high nibble)
    dpad = state.dpad if 0 <= state.dpad <= 8 else 8
    b8 = dpad & 0x0F
    if state.square:
        b8 |= 0x10
    if state.cross:
        b8 |= 0x20
    if state.circle:
        b8 |= 0x40
    if state.triangle:
        b8 |= 0x80
    rep[9] = b8

    # buttons[1]: L1 R1 L2 R2 Create Options L3 R3
    b9 = 0
    if state.l1:
        b9 |= 0x01
    if state.r1:
        b9 |= 0x02
    if state.l2_btn:
        b9 |= 0x04
    if state.r2_btn:
        b9 |= 0x08
    if state.create:
        b9 |= 0x10
    if state.options:
        b9 |= 0x20
    if state.l3:
        b9 |= 0x40
    if state.r3:
        b9 |= 0x80
    rep[10] = b9

    # buttons[2]: PS, Touchpad, Mute, etc.
    b10 = 0
    if state.ps:
        b10 |= 0x01
    if state.tpad:
        b10 |= 0x02
    if state.mute:
        b10 |= 0x04
    rep[11] = b10

    # rep[12] reserved / seq
    rep[12] = 0x00

    # Timestamps / sensors / touch - leave zeroed.
    # Touch points: mark inactive (bit 7 set) so host doesn't read garbage as touches.
    # dualsense touch point layout varies; set common inactive marker bytes.
    # touch_data starts later in the struct; safest to mark obvious contact bytes as inactive.
    for off in (33, 37, 41, 45):
        if off < 74:
            rep[off] = 0x80

    # Battery/status bytes (best-effort sane defaults: USB-powered/fullish)
    # status0 at offset 53 in full report used by some layouts; keep conservative.
    rep[53] = 0x05  # battery level-ish
    rep[54] = 0x00

    # CRC32 over (seed 0xA1 + bytes[0:74]) for input reports
    crc = _crc32_seeded(0xA1, bytes(rep[:74]))
    rep[74] = crc & 0xFF
    rep[75] = (crc >> 8) & 0xFF
    rep[76] = (crc >> 16) & 0xFF
    rep[77] = (crc >> 24) & 0xFF
    return bytes(rep)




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
        self.lock = threading.Lock()
        self._last_rumble = (-1, -1)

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

    def set_rumble(self, large: int, small: int) -> None:
        """Best-effort DS4 rumble over USB HID (report 0x05)."""
        if self.fd is None:
            return
        large = clamp(int(large), 0, 255)
        small = clamp(int(small), 0, 255)
        if (large, small) == self._last_rumble:
            return
        self._last_rumble = (large, small)
        pkt = bytearray(32)
        pkt[0] = 0x05
        pkt[1] = 0x07  # flags: rumble + light
        pkt[2] = 0x00
        pkt[4] = small  # right/small motor
        pkt[5] = large  # left/large motor
        # lightbar (soft blue) so user sees it's active
        pkt[6] = 0x00  # R
        pkt[7] = 0x40  # G
        pkt[8] = 0xFF  # B
        try:
            os.write(self.fd, bytes(pkt))
        except Exception:
            pass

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


def parse_dualsense_rumble(data: bytes):
    """Extract (large, small) rumble from a DualSense BT output report (best-effort).

    Handles common 0x31 output report layouts. Returns None if not a rumble report.
    """
    if not data:
        return None
    # HIDP data report: 0xA2 <report_id> ...
    if data[0] == 0xA2 and len(data) >= 6:
        rid = data[1]
        payload = data[2:]  # starts at report payload (after report id)
    elif data[0] in (0x31, 0x01, 0x02):
        rid = data[0]
        payload = data[1:]
    else:
        # unknown
        return None

    if rid != 0x31 or len(payload) < 6:
        return None

    # Common DualSense BT 0x31 output layout:
    # payload[0]=seq/tag, payload[1]=tag, payload[2]=flag, payload[3]=flag2,
    # payload[4]=right/small motor, payload[5]=left/large motor
    # (offsets can vary by mode; this is a pragmatic default)
    small = payload[4]
    large = payload[5]
    return (large, small)


def apply_mapping(ds4: DS4State, ds5: DS5State) -> None:
    # 1:1 mapping; DS4 Share becomes DualSense Create
    ds5.lx, ds5.ly, ds5.rx, ds5.ry = ds4.lx, ds4.ly, ds4.rx, ds4.ry
    ds5.l2, ds5.r2 = ds4.l2, ds4.r2
    ds5.dpad = ds4.dpad if 0 <= ds4.dpad <= 8 else 8
    ds5.square = ds4.square
    ds5.cross = ds4.cross
    ds5.circle = ds4.circle
    ds5.triangle = ds4.triangle
    ds5.l1 = ds4.l1
    ds5.r1 = ds4.r1
    ds5.l2_btn = ds4.l2_btn
    ds5.r2_btn = ds4.r2_btn
    ds5.create = ds4.share
    ds5.options = ds4.options
    ds5.l3 = ds4.l3
    ds5.r3 = ds4.r3
    ds5.ps = ds4.ps
    ds5.tpad = ds4.tpad
    ds5.mute = False

# -----------------------------
# Optional DualSense donor for PS5 auth passthrough
# -----------------------------

class DualSenseDonor:
    """A real DualSense connected locally (USB hidraw) used as an auth donor.

    PS5 auth (feature reports 0xF1/0xF2/0xF3 etc.) is proxied to/from this
    genuine controller so the bridge can answer challenges correctly.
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

    def get_feature(self, report_id: int, length: int = 64) -> Optional[bytes]:
        if self.fd is None:
            return None
        buf = bytearray(length)
        buf[0] = report_id
        # HIDIOCGFEATURE: _IOC(_IOC_WRITE|_IOC_READ, 'H', 0x07, len)
        ioc = (3 << 30) | ((length & 0x3FFF) << 16) | (ord('H') << 8) | 0x07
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
        # HIDIOCSFEATURE: _IOC(_IOC_WRITE|_IOC_READ, 'H', 0x06, len)
        ioc = (3 << 30) | ((length & 0x3FFF) << 16) | (ord('H') << 8) | 0x06
        try:
            fcntl.ioctl(self.fd, ioc, buf)
            return True
        except Exception as e:
            warn(f"Donor SET_FEATURE 0x{data[0]:02X} failed: {e}")
            return False



# -----------------------------
# DualSense (PS5) Bluetooth HID emulator
# -----------------------------

class DualSenseEmulator:
    def __init__(self, donor: Optional[DualSenseDonor] = None):
        self.ctrl: Optional[socket.socket] = None
        self.it: Optional[socket.socket] = None
        self.ctrl_addr = None
        self.it_addr = None
        self.state = DS5State()
        self.lock = threading.Lock()
        self.running = True
        self.seq = 0
        self.host_mac: Optional[str] = None
        self.donor = donor
        self._last_feature_warn = 0.0

    def set_state(self, st: DS5State) -> None:
        with self.lock:
            self.state = st

    def send_report(self) -> None:
        if not self.it:
            return
        with self.lock:
            st = DS5State(**self.state.__dict__)
            seq = self.seq
            self.seq = (self.seq + 1) & 0xFF
        pkt = bytes([0xA1, 0x31]) + build_dualsense_bt_report(st, seq)[1:]  # A1 + report id + payload
        # build_dualsense_bt_report already includes report id 0x31 as first byte
        pkt = bytes([0xA1]) + build_dualsense_bt_report(st, seq)
        try:
            self.it.send(pkt)
        except BlockingIOError:
            pass
        except OSError:
            raise

    def connected(self) -> bool:
        return self.it is not None

    def close_channels(self) -> None:
        for attr in ('it', 'ctrl'):
            s = getattr(self, attr)
            if s is not None:
                try:
                    s.close()
                except Exception:
                    pass
                setattr(self, attr, None)
        self.ctrl_addr = None
        self.it_addr = None

    def _send_ctrl(self, payload: bytes) -> None:
        if not self.ctrl or not payload:
            return
        try:
            self.ctrl.send(payload)
        except Exception:
            pass

    def handle_control(self, data: bytes) -> None:
        # HID control handling. PS5 uses GET/SET_REPORT feature reports over the control channel,
        # including proprietary auth (0xF1/0xF2/0xF3). When a real DualSense donor is connected,
        # proxy feature reports to it so responses are authentic.
        if not data:
            return
        ptype = data[0] & 0xF0
        # Some stacks use (type | param) in data[0], report id in data[1]
        report_id = data[1] if len(data) > 1 else (data[0] & 0x0F)

        if ptype == 0x40:  # GET_REPORT
            size_map = {
                0x01: 0x40, 0x02: 0x40, 0x03: 0x40, 0x04: 0x40, 0x05: 41,
                0x08: 0x40, 0x09: 0x40, 0x0A: 0x40, 0x20: 0x40,
                0xF1: 0x40, 0xF2: 0x40, 0xF3: 0x40, 0xF4: 0x40, 0xF5: 0x40,
            }
            want_len = size_map.get(report_id, 0x40)
            log(f"CTRL GET_REPORT id=0x{report_id:02X} len={len(data)} want={want_len}")

            resp = None
            if self.donor and self.donor.fd is not None:
                # Proxy ANY feature report to donor (covers auth + calibration/serial/etc.)
                resp = self.donor.get_feature(report_id, want_len)
                if resp is not None:
                    if len(resp) < 1:
                        resp = None
                    elif resp[0] != report_id:
                        resp = bytes([report_id]) + resp[1:]
                    if resp is not None:
                        log(f"  -> proxied GET_REPORT 0x{report_id:02X} via donor ({len(resp)} bytes)")

            if resp is None:
                buf = bytearray(want_len)
                buf[0] = report_id
                # Minimal best-effort fallbacks (NOT sufficient for PS5 auth)
                if report_id == 0x20:
                    # report 0x20: connection/identity info; leave mostly zero
                    pass
                resp = bytes(buf)
                if report_id in (0xF1, 0xF2, 0xF3):
                    log("  -> NO DONOR for PS5 auth report 0x%02X. PS5 will likely reject. Use --donor /dev/hidrawX (real DualSense)." % report_id)

            header = 0xA3  # DATA | FEATURE
            self._send_ctrl(bytes([header]) + resp)
            return

        if ptype == 0x50:  # SET_REPORT
            payload = data[1:] if len(data) > 1 else data
            log(f"CTRL SET_REPORT id=0x{report_id:02X} len={len(data)}")

            if self.donor and self.donor.fd is not None and len(payload) > 0:
                ok = self.donor.set_feature(payload)
                if ok:
                    log(f"  -> proxied SET_REPORT 0x{report_id:02X} via donor")
                else:
                    log(f"  -> donor SET_REPORT 0x{report_id:02X} failed")
            elif report_id in (0xF1, 0xF2, 0xF3):
                log("  -> NO DONOR for PS5 auth SET_REPORT. Use --donor /dev/hidrawX (real DualSense).")

            # ACK
            try:
                if self.ctrl:
                    self.ctrl.send(bytes([0x00]))
            except Exception:
                pass
            return

        if ptype == 0x70:  # SET_IDLE / SET_PROTOCOL style control
            log(f"CTRL HID control 0x{data[0]:02X} len={len(data)}")
            try:
                if self.ctrl:
                    self.ctrl.send(bytes([0x00]))
            except Exception:
                pass
            return

        if ptype == 0x80:  # GET_IDLE (rare)
            log(f"CTRL GET_IDLE 0x{data[0]:02X}")
            self._send_ctrl(bytes([0x00]))
            return

        log(f"CTRL pkt type=0x{data[0]:02X} id=0x{report_id:02X} len={len(data)}")


class Bridge:
    def __init__(self, ds4_path: Optional[str] = None, manage_daemon: bool = True, reconnect_mac: Optional[str] = None,
                 donor_path: Optional[str] = None):
        self.ds4 = DS4Reader(ds4_path)
        self.donor = DualSenseDonor(donor_path)
        self.bluez = BlueZManager(manage_daemon=manage_daemon)
        self.emu: Optional[DualSenseEmulator] = None
        self.adapter_mac = ''
        self.ctrl_server: Optional[socket.socket] = None
        self.it_server: Optional[socket.socket] = None
        self.running = True
        self.last_host_mac: Optional[str] = reconnect_mac or load_last_host_mac()
        self._was_connected = False
        self._reconnect_pending = False
        self._reconnect_at = 0.0
        self._reconnect_attempts = 0
        self._reconnect_lock = threading.Lock()
        self._reconnect_thread: Optional[threading.Thread] = None
        self._pending_pair: Optional[tuple[socket.socket, socket.socket, str]] = None

    def stop(self, *_) -> None:
        self.running = False

    def setup(self) -> None:
        if os.geteuid() != 0:
            die("Need root. Run with: sudo python3 src/ds4_to_ps5.py")

        init_bridge_log()

        # DualSense donor is auto-detected; --donor only pins a specific hidraw path.
        if self.donor.open():
            log(f"DualSense donor ready at {self.donor.device_path} (auth passthrough enabled).")
        else:
            warn("No DualSense donor found. PS5 auth passthrough will NOT work.")
            warn("Plug an auth-capable DualSense into USB, or pass --donor /dev/hidrawX to pin one.")

        self.bluez.start_daemon()
        self.adapter_mac = self.bluez.setup_dbus_and_sdp()

        log(f"Opening L2CAP HID servers on {self.adapter_mac} (PSM 17 control, PSM 19 interrupt)...")
        self.ctrl_server = make_l2cap_listen(self.adapter_mac, PSM_HID_CONTROL)
        self.it_server = make_l2cap_listen(self.adapter_mac, PSM_HID_INTERRUPT)
        log("L2CAP servers listening.")
        if self.last_host_mac:
            self._reconnect_pending = True
            self._reconnect_at = time.time() + 0.5
            self._reconnect_attempts = 0
        log("")
        log("=== READY ===")
        log("1) Plug any auth-capable DualSense into USB; it is auto-detected as the auth donor.")
        log("2) Plug your DualShock 4 into USB; DS4 input is what the PS5 will receive.")
        log("3) First pairing: on PS5, Settings -> Accessories -> General -> Bluetooth Accessories, select 'Wireless Controller'.")
        log("4) Later runs reconnect automatically to the saved PS5 MAC (or pass --reconnect-mac to override).")
        log("NOTE: PS5 auth (0xF1-F3) is proxied through the donor. Input always comes from the DS4, not the donor.")
        log("Press Ctrl+C to quit.")
        log("")

    def _start_reconnect_worker(self, host_mac: str) -> None:
        if self._reconnect_thread and self._reconnect_thread.is_alive():
            return
        def worker():
            ctrl_s = None
            it_s = None
            try:
                log(f"Attempting L2CAP reconnect to host {host_mac} (PSM 17/19)...")
                ctrl_s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
                ctrl_s.settimeout(3.0)
                ctrl_s.bind((self.adapter_mac, 0))
                ctrl_s.connect((host_mac, PSM_HID_CONTROL))
                ctrl_s.setblocking(False)
                allow_sniff(ctrl_s)
                it_s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
                it_s.settimeout(3.0)
                it_s.bind((self.adapter_mac, 0))
                it_s.connect((host_mac, PSM_HID_INTERRUPT))
                it_s.setblocking(False)
                allow_sniff(it_s)
                with self._reconnect_lock:
                    if self.emu and not self.emu.connected():
                        self._pending_pair = (ctrl_s, it_s, host_mac)
                        ctrl_s = None
                        it_s = None
            except OSError as e:
                log(f"Reconnect attempt to {host_mac} failed: {e}")
            finally:
                for sock in (ctrl_s, it_s):
                    if sock is not None:
                        try:
                            sock.close()
                        except Exception:
                            pass
        self._reconnect_thread = threading.Thread(target=worker, daemon=True)
        self._reconnect_thread.start()

    def _consume_pending_reconnect(self) -> None:
        with self._reconnect_lock:
            pair = self._pending_pair
            self._pending_pair = None
        if not pair or not self.emu:
            return
        ctrl_s, it_s, host_mac = pair
        if self.emu.connected():
            for sock in (ctrl_s, it_s):
                try:
                    sock.close()
                except Exception:
                    pass
            return
        self.emu.ctrl = ctrl_s
        self.emu.ctrl_addr = (host_mac, PSM_HID_CONTROL)
        self.emu.it = it_s
        self.emu.it_addr = (host_mac, PSM_HID_INTERRUPT)
        self.emu.host_mac = host_mac
        self.last_host_mac = host_mac
        save_last_host_mac(host_mac)
        log(f"Reconnected to host {host_mac} (L2CAP).")

    def run(self) -> None:
        self.emu = DualSenseEmulator(donor=self.donor)
        last_report = 0.0
        last_ds4_try = 0.0
        last_donor_try = 0.0

        log("Bridge loop running (Bluetooth, DualSense profile).")

        while self.running:
            now = time.time()

            # Donor can be plugged in after the bridge is already running.
            if self.donor.fd is None and now - last_donor_try > 1.0:
                last_donor_try = now
                if self.donor.open():
                    log(f"DualSense donor connected at {self.donor.device_path}.")

            # Accept incoming connections (PS5 connecting to us)
            readable = []
            if self.ctrl_server:
                readable.append(self.ctrl_server)
            if self.it_server:
                readable.append(self.it_server)
            if self.emu.ctrl:
                readable.append(self.emu.ctrl)
            if self.emu.it:
                readable.append(self.emu.it)
            if self.ds4.fd is not None:
                pass  # ds4 is polled via read_once

            try:
                rlist, _, _ = select.select(readable, [], [], 0.005)
            except Exception:
                rlist = []

            for s in rlist:
                try:
                    if s is self.ctrl_server:
                        c, addr = s.accept()
                        c.setblocking(False)
                        allow_sniff(c)
                        self.emu.ctrl = c
                        self.emu.ctrl_addr = addr
                        self.emu.host_mac = addr[0]
                        self.last_host_mac = addr[0]
                        save_last_host_mac(addr[0])
                        log(f"PS5/host connected HID Control (PSM 17) from {addr[0]}")
                        self._reconnect_pending = False
                        self._reconnect_attempts = 0
                    elif s is self.it_server:
                        c, addr = s.accept()
                        c.setblocking(False)
                        allow_sniff(c)
                        self.emu.it = c
                        self.emu.it_addr = addr
                        self.emu.host_mac = addr[0]
                        self.last_host_mac = addr[0]
                        save_last_host_mac(addr[0])
                        log(f"PS5/host connected HID Interrupt (PSM 19) from {addr[0]} - controller is LIVE")
                        self._reconnect_pending = False
                        self._reconnect_attempts = 0
                    elif s is self.emu.ctrl:
                        data = s.recv(1024)
                        if not data:
                            raise OSError("ctrl closed")
                        self.emu.handle_control(data)
                    elif s is self.emu.it:
                        data = s.recv(1024)
                        if not data:
                            raise OSError("it closed")
                        # Output report (rumble/lights) from PS5
                        if len(data) > 0:
                            log(f"Host output report id=0x{data[0]:02X} len={len(data)}")
                            rumble = parse_dualsense_rumble(data)
                            if rumble is not None:
                                large, small = rumble
                                self.ds4.set_rumble(large, small)
                except BlockingIOError:
                    pass
                except OSError as e:
                    if s is self.emu.ctrl or s is self.emu.it:
                        warn(f"HID channel disconnected: {e}")
                        self.emu.close_channels()
                    else:
                        warn(f"Socket error: {e}")

            # DS4 connect/poll
            if self.ds4.fd is None and now - last_ds4_try > 1.0:
                last_ds4_try = now
                if not self.ds4.open():
                    # keep quiet-ish but visible
                    pass
            for _ in range(16):
                if not self.ds4.read_once():
                    break

            # Send reports when connected
            if self.emu.connected() and now - last_report >= 1.0 / 250.0:
                last_report = now
                with self.ds4.lock:
                    ds4s = DS4State(**self.ds4.state.__dict__)
                ds5 = DS5State()
                apply_mapping(ds4s, ds5)
                self.emu.set_state(ds5)
                try:
                    self.emu.send_report()
                except OSError as e:
                    warn(f"Send failed (host likely disconnected): {e}")
                    self.emu.close_channels()

            # Reconnect logic
            connected = self.emu.connected()
            if connected:
                self._was_connected = True
                self._reconnect_pending = False
                self._reconnect_attempts = 0
            else:
                if self._was_connected and self.last_host_mac and not self._reconnect_pending:
                    log(f"Host disconnected. Will try to reconnect to {self.last_host_mac}...")
                    self._reconnect_pending = True
                    self._reconnect_at = now + 1.0
                    self._reconnect_attempts = 0
                if self._reconnect_pending and now >= self._reconnect_at and self.last_host_mac:
                    self._reconnect_attempts += 1
                    self._reconnect_at = now + min(5.0, 1.0 + self._reconnect_attempts * 0.5)
                    self._start_reconnect_worker(self.last_host_mac)
                self._consume_pending_reconnect()

    def cleanup(self) -> None:
        log("Cleaning up...")
        try:
            if self.emu:
                self.emu.close_channels()
        except Exception:
            pass
        for s in (self.ctrl_server, self.it_server):
            if s:
                try:
                    s.close()
                except Exception:
                    pass
        try:
            self.ds4.close()
        except Exception:
            pass
        try:
            self.bluez.cleanup()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge DualShock 4 (USB) to DualSense (PS5) over Bluetooth")
    parser.add_argument('--ds4', help='DS4 hidraw device (e.g. /dev/hidraw0). Auto-detect if omitted.')
    parser.add_argument('--donor', help='Pin a specific DualSense hidraw for auth; auto-detected if omitted.')
    parser.add_argument('--no-daemon', action='store_true', help='Do not manage bluetoothd (debug only).')
    parser.add_argument('--reconnect-mac', help='PS5/host MAC to reconnect to (overrides the saved MAC).')
    parser.add_argument('--restore', action='store_true', help='Repair system Bluetooth (unmask/start) and exit.')
    args = parser.parse_args()

    if args.restore:
        init_bridge_log()
        log("Repairing system Bluetooth service...")
        BlueZManager.repair_system_bluetooth()
        log("Bluetooth repair attempted. Check: systemctl is-active bluetooth")
        return

    if os.geteuid() != 0:
        die("Run as root (sudo).")

    bridge = Bridge(ds4_path=args.ds4, manage_daemon=not args.no_daemon, reconnect_mac=args.reconnect_mac,
                    donor_path=args.donor)

    def _sig(*_):
        bridge.stop()
    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        bridge.setup()
        bridge.run()
    finally:
        bridge.cleanup()


if __name__ == '__main__':
    main()
