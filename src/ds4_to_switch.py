#!/usr/bin/env python3
"""
Lightweight terminal bridge: DualShock 4 (USB) -> Nintendo Switch Pro Controller (Bluetooth)
Target: Nintendo Switch 1 (OG)

Requires: Linux, BlueZ (/usr/lib/bluetooth/bluetoothd), python3-dbus, python3-gi, root.
Run:
  sudo python3 src/ds4_to_switch.py

Then on the Switch: Controllers -> Change Grip/Order.

Notes:
- This script automatically manages an isolated bluetoothd instance with:
  - `--compat` (SDP socket enabled)
  - `--noplugin=input,audio,a2dp,avrcp,...` (frees L2CAP PSM 17/19 and prevents
    audio endpoints from changing the adapter Device Class away from Gamepad)
  - Temporary config setting Name='Pro Controller', Class=0x002508,
    DeviceID=usb:057E:2009:0100 (Nintendo Switch Pro Controller PnP ID)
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
from dataclasses import dataclass
from typing import Optional

# -----------------------------
# Constants
# -----------------------------
DS4_VID = 0x054C
DS4_PIDS = {0x05C4, 0x09CC}

PRO_CONTROLLER_NAME = "Pro Controller"
PRO_CONTROLLER_CLASS = 0x002508  # Limited Discoverable + Peripheral + Gamepad
PRO_CONTROLLER_VID = 0x057E
PRO_CONTROLLER_PID = 0x2009

PSM_HID_CONTROL = 17
PSM_HID_INTERRUPT = 19

HIDIOCGRAWINFO = 0x80084803
HIDIOCGRAWNAME_256 = 0x81004804

RUNTIME_DIR = "/tmp/dualswitch"
ADAPTER_STATE_DIRS = tuple(dict.fromkeys((RUNTIME_DIR, '/tmp/dualswitch', '/tmp/dualswitch-ps5')))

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


def mac_str_to_bytes(mac: str) -> bytes:
    parts = mac.strip().split(':')
    if len(parts) != 6:
        return bytes.fromhex('001122334455')
    return bytes(int(p, 16) for p in parts)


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
# 0x0206 HIDDescriptorList = Switch Pro Controller HID Report Descriptor
HID_REPORT_DESCRIPTOR_HEX = (
    "050115000904A1018530050105091901290A150025017501950A550065008102"
    "0509190B290E150025017501950481027501950281030B01000100A1000B3000"
    "01000B310001000B320001000B35000100150027FFFF0000751095048102C00B"
    "39000100150025073500463B0165147504950181020509190F29121500250175"
    "01950481027508953481030600FF852109017508953F8103858109027508953F"
    "8103850109037508953F9183851009047508953F9183858009057508953F9183"
    "858209067508953F9183C0"
)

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
        self._cleaned = False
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
                f"Name = {PRO_CONTROLLER_NAME}\n"
                f"Class = 0x{PRO_CONTROLLER_CLASS:06X}\n"
                f"DeviceID = usb:{PRO_CONTROLLER_VID:04X}:{PRO_CONTROLLER_PID:04X}:0100\n"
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
        log("Registered Switch Pro Controller HID SDP record via BlueZ ProfileManager1.")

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
        props.Set('org.bluez.Adapter1', 'Alias', dbus.String(PRO_CONTROLLER_NAME), signature='ssv')
        props.Set('org.bluez.Adapter1', 'DiscoverableTimeout', dbus.UInt32(0), signature='ssv')
        props.Set('org.bluez.Adapter1', 'PairableTimeout', dbus.UInt32(0), signature='ssv')
        props.Set('org.bluez.Adapter1', 'Pairable', dbus.Boolean(True), signature='ssv')
        props.Set('org.bluez.Adapter1', 'Discoverable', dbus.Boolean(True), signature='ssv')

        # Ensure Class is 0x002508 and name is Pro Controller on HCI level too
        hci_idx = adapter_path.rsplit('hci', 1)[-1]
        hci_dev = f'hci{hci_idx}' if hci_idx.isdigit() else 'hci0'
        run(['btmgmt', 'name', PRO_CONTROLLER_NAME])
        run(['hciconfig', hci_dev, 'class', f'0x{PRO_CONTROLLER_CLASS:06X}'])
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
# Switch Pro Controller emulation
# -----------------------------

SUBCMD_REPLY = 0x21
INPUT_FULL = 0x30
INPUT_SIMPLE = 0x3F

# Real Pro Controller SPI Flash (default erased = 0xFF)
SPI_ROM = bytearray([0xFF] * 0x100000)


def init_spi_rom() -> None:
    # Serial number: 0x6000..0x600F = 0xFF (none)
    # Controller type: 0x03 = Pro Controller
    SPI_ROM[0x6012] = 0x03
    SPI_ROM[0x6013] = 0xA0

    # Color exists flag: 0x02 (body, buttons, left grip, right grip)
    SPI_ROM[0x601B] = 0x02

    def put_s16(addr: int, v: int) -> None:
        SPI_ROM[addr:addr + 2] = struct.pack('<h', v)

    # Factory 6-axis IMU calibration: 0x6020..0x6037 (24 bytes)
    # Accel origin (X,Y,Z) & sensitivity (16384 = 1g)
    put_s16(0x6020, 0)
    put_s16(0x6022, 0)
    put_s16(0x6024, 0)
    put_s16(0x6026, 0x4000)
    put_s16(0x6028, 0x4000)
    put_s16(0x602A, 0x4000)
    # Gyro origin (X,Y,Z) & sensitivity (0x343B = authentic Pro Controller value)
    put_s16(0x602C, 0)
    put_s16(0x602E, 0)
    put_s16(0x6030, 0)
    put_s16(0x6032, 0x343B)
    put_s16(0x6034, 0x343B)
    put_s16(0x6036, 0x343B)

    # Left stick factory calibration: 0x603D..0x6045 (9 bytes: above, center, below)
    # Right stick factory calibration: 0x6046..0x604E (9 bytes: center, below, above)
    above = pack_stick(0x700, 0x700)
    center = pack_stick(0x800, 0x800)
    below = pack_stick(0x700, 0x700)
    SPI_ROM[0x603D:0x6046] = above + center + below
    SPI_ROM[0x6046:0x604F] = above + center + below

    # Pro Controller colors: 0x6050..0x605B
    SPI_ROM[0x6050:0x6053] = bytes([0x32, 0x32, 0x32])  # body
    SPI_ROM[0x6053:0x6056] = bytes([0xE6, 0xE6, 0xE6])  # buttons
    SPI_ROM[0x6056:0x6059] = bytes([0x46, 0x46, 0x46])  # left grip
    SPI_ROM[0x6059:0x605C] = bytes([0x46, 0x46, 0x46])  # right grip

    # 6-axis horizontal offset: 0x6080..0x6085
    SPI_ROM[0x6080:0x6086] = bytes(6)

    # Stick device parameters 1 & 2 (0x6086..0x6097, 0x6098..0x60A9)
    # Authentic Pro Controller parameters (deadzone ~0x0AE, range ratios)
    stick_params = bytes.fromhex("0F3061AE90D9D41454411554C7799C333663")
    SPI_ROM[0x6086:0x6098] = stick_params
    SPI_ROM[0x6098:0x60AA] = stick_params

    # User calibration (0x8010..0x803F) stays 0xFF so Switch uses factory calibration.
    log("SPI ROM initialized.")


@dataclass
class ControllerState:
    buttons_r: int = 0       # Y X B A SRR SLR R ZR
    buttons_shared: int = 0  # - + RStick LStick Home Cap
    buttons_l: int = 0       # Down Up Right Left SRL SLL L ZL
    hat: int = 0x08
    lx: int = 0x800
    ly: int = 0x800
    rx: int = 0x800
    ry: int = 0x800
    battery: int = 0x08      # 8 = full


class SwitchProEmulator:
    def __init__(self, adapter_mac: str):
        self.adapter_mac = adapter_mac
        self.ctrl: Optional[socket.socket] = None
        self.it: Optional[socket.socket] = None
        self.ctrl_addr = None
        self.it_addr = None
        self.state = ControllerState()
        self.state_lock = threading.Lock()
        self.timer = 0
        self.packet_count = 0
        self.player_led = 0x01
        self.input_report_mode = INPUT_SIMPLE  # starts in 0x3F until Switch sends subcmd 0x03 0x30
        self.imu_enabled = False
        self.rumble_enabled = True
        self.spi_flash = SPI_ROM
        self._last_simple_send = 0.0
        self._last_full_tx = 0.0
        self._subcmd_quiet_until = 0.0
        # The Switch stays silent after the L2CAP channels open until it gets
        # at least one input report; then it starts the HID subcommand
        # handshake. joycontrol sends an empty report once per second.
        self._got_output = False
        self._probe_next = 0.0

    def close_connections(self, reason: str = "") -> None:
        was_connected = self.ctrl is not None or self.it is not None
        for name in ('ctrl', 'it'):
            s = getattr(self, name)
            if s:
                try:
                    s.close()
                except Exception:
                    pass
                setattr(self, name, None)
        self.ctrl_addr = None
        self.it_addr = None
        self.input_report_mode = INPUT_SIMPLE
        self._last_simple_send = 0.0
        self._got_output = False
        self._probe_next = 0.0
        if was_connected:
            msg = f"Switch disconnected ({reason}) - waiting for reconnect..." if reason else "Switch disconnected (waiting for reconnect)..."
            log(msg)

    def connected(self) -> bool:
        return self.ctrl is not None and self.it is not None

    def send_ctrl(self, data: bytes) -> None:
        if not self.ctrl:
            return
        try:
            self.ctrl.send(data)
        except BlockingIOError:
            pass
        except OSError as e:
            warn(f"send_ctrl failed: {e}")
            self.close_connections(f"send_ctrl OSError: {e}")

    def send_report(self, data: bytes) -> None:
        if not self.it:
            return
        try:
            self.it.send(data)
        except BlockingIOError:
            pass
        except OSError as e:
            if e.errno in (errno.ENOTCONN, errno.ECONNRESET, errno.EPIPE, errno.ESHUTDOWN):
                warn(f"send_report failed: {e}")
                self.close_connections(f"send_report OSError: {e}")
            else:
                warn(f"send_report error: {e}")

    def next_timer(self) -> int:
        t = self.timer
        self.timer = (self.timer + 1) & 0xFF
        return t

    def _snapshot_state(self) -> ControllerState:
        with self.state_lock:
            return ControllerState(
                buttons_r=self.state.buttons_r,
                buttons_shared=self.state.buttons_shared,
                buttons_l=self.state.buttons_l,
                hat=self.state.hat,
                lx=self.state.lx, ly=self.state.ly,
                rx=self.state.rx, ry=self.state.ry,
                battery=self.state.battery,
            )

    def make_input_report(self, subcmd_reply: Optional[bytes] = None) -> bytes:
        st = self._snapshot_state()
        timer = self.next_timer()
        # Byte 3: high nibble = battery level, low nibble = 0x0E.
        # 0x8E is what a real Pro Controller reports (battery full + connected).
        batt_con = ((st.battery & 0x0F) << 4) | 0x0E

        ls = pack_stick(st.lx, st.ly)
        rs = pack_stick(st.rx, st.ry)

        # 0x21 subcommand replies are 51 bytes (0xA1 + 50); 0x30 is 50 (0xA1 + 49).
        size = 51 if subcmd_reply is not None else 50
        buf = bytearray(size)
        buf[0] = 0xA1
        buf[1] = SUBCMD_REPLY if subcmd_reply is not None else INPUT_FULL
        buf[2] = timer
        buf[3] = batt_con
        buf[4] = st.buttons_r
        buf[5] = st.buttons_shared
        buf[6] = st.buttons_l
        buf[7:10] = ls
        buf[10:13] = rs
        buf[13] = 0x80  # vibrator input report (0x80 like a real Pro Controller)

        if subcmd_reply is not None:
            # ACK at 14, subcommand id at 15, reply data from 16 (max 35 bytes).
            buf[14:14 + len(subcmd_reply)] = subcmd_reply[:37]
            return bytes(buf)

        # 3 IMU frames (12 bytes each: accX, accY, accZ, gyroX, gyroY, gyroZ)
        # Put 1g on Z axis (0x1000 = 4096) so IMU reads as upright and stationary
        if self.imu_enabled:
            frame = struct.pack('<hhhhhh', 0, 0, 0x1000, 0, 0, 0)
            buf[14:26] = frame
            buf[26:38] = frame
            buf[38:50] = frame

        return bytes(buf)

    def make_simple_input_report(self) -> bytes:
        st = self._snapshot_state()
        # 0x3F "simple" report per dekuNukem:
        #   0xA1, 0x3F, byte1(dpad/SL/SR), byte2(minus/plus/sticks/home/cap/L/R/ZL/ZR),
        #   hat, left stick (2x u16le), right stick (2x u16le) = 13 bytes total.
        b1 = 0
        if st.buttons_l & SW_DOWN:  b1 |= 0x01
        if st.buttons_l & SW_RIGHT: b1 |= 0x02
        if st.buttons_l & SW_LEFT:  b1 |= 0x04
        if st.buttons_l & SW_UP:    b1 |= 0x08
        if st.buttons_l & SW_SR_L:  b1 |= 0x10
        if st.buttons_l & SW_SL_L:  b1 |= 0x20

        b2 = 0
        if st.buttons_shared & SW_MINUS:  b2 |= 0x01
        if st.buttons_shared & SW_PLUS:   b2 |= 0x02
        if st.buttons_shared & SW_LSTICK: b2 |= 0x04
        if st.buttons_shared & SW_RSTICK: b2 |= 0x08
        if st.buttons_shared & SW_HOME:   b2 |= 0x10
        if st.buttons_shared & SW_CAPTURE:b2 |= 0x20
        if (st.buttons_l & SW_L) or (st.buttons_r & SW_R):     b2 |= 0x40
        if (st.buttons_l & SW_ZL) or (st.buttons_r & SW_ZR):   b2 |= 0x80

        lx16 = clamp(st.lx << 4, 0, 0xFFFF)
        ly16 = clamp((0xFFF - st.ly) << 4, 0, 0xFFFF)
        rx16 = clamp(st.rx << 4, 0, 0xFFFF)
        ry16 = clamp((0xFFF - st.ry) << 4, 0, 0xFFFF)

        return struct.pack(
            '<BBBBBHHHH',
            0xA1, INPUT_SIMPLE,
            b1, b2, st.hat,
            lx16, ly16, rx16, ry16,
        )

    def handle_subcommand(self, subcmd_id: int, data: bytes) -> bytes:
        """Build subcommand reply payload [ack, subcmd_id, ...data] (max 36 bytes)."""
        ack = 0x80
        payload = b''

        if subcmd_id == 0x01:  # Manual BT pairing
            ack = 0x81
            step = data[0] if data else 0x01
            if step == 0x01:
                mac_rev = mac_bytes_reversed(self.adapter_mac)
                name = PRO_CONTROLLER_NAME.encode('ascii')[:20].ljust(20, b'\x00')
                payload = bytes([0x01]) + mac_rev + bytes([0x00, 0x03]) + name
            else:
                payload = bytes([step])
            log(f"Subcmd: manual pairing step=0x{step:02X}")

        elif subcmd_id == 0x02:  # Request device info
            ack = 0x82
            mac = mac_str_to_bytes(self.adapter_mac)  # forward order
            info = bytearray(12)
            info[0] = 0x03  # firmware major
            info[1] = 0x48  # firmware minor (3.72)
            info[2] = 0x03  # type: Pro Controller
            info[3] = 0x02  # unknown
            info[4:10] = mac
            info[10] = 0x01
            info[11] = 0x01  # colors stored in SPI
            payload = bytes(info)
            log("Subcmd: device info")

        elif subcmd_id == 0x03:  # Set input report mode
            mode = data[0] if data else INPUT_FULL
            self.input_report_mode = mode
            log(f"Subcmd: set input report mode -> 0x{mode:02X}")

        elif subcmd_id == 0x04:  # Trigger buttons elapsed time
            # joycontrol's proven pairing hack: report 3000 ms so the Switch
            # assigns (and keeps) a player number instead of dropping the link.
            ack = 0x83
            payload = struct.pack('<7H', 300, 300, 0, 0, 0, 0, 0)

        elif subcmd_id == 0x06:  # Set HCI state
            arg = data[0] if data else 0
            log(f"Subcmd: set HCI state {arg}")

        elif subcmd_id == 0x07:  # Reset pairing info
            log("Subcmd: reset pairing info")

        elif subcmd_id == 0x08:  # Set shipment low power state
            log("Subcmd: shipment low power")

        elif subcmd_id == 0x10:  # SPI flash read
            addr = struct.unpack('<I', bytes(data[0:4]))[0] if len(data) >= 4 else 0
            size = min(data[4] if len(data) >= 5 else 0, 0x1D)
            ack = 0x90
            if addr + size <= len(self.spi_flash):
                spi_data = self.spi_flash[addr:addr + size]
            else:
                spi_data = bytes([0xFF] * size)
            payload = bytes(data[0:5]) + bytes(spi_data)
            log(f"Subcmd: SPI read addr=0x{addr:05X} size={size}")

        elif subcmd_id == 0x11:  # SPI flash write
            addr = struct.unpack('<I', bytes(data[0:4]))[0] if len(data) >= 4 else 0
            size = data[4] if len(data) >= 5 else 0
            wdata = bytes(data[5:5 + size])
            if addr + size <= len(self.spi_flash):
                self.spi_flash[addr:addr + size] = wdata
            payload = bytes(5)

        elif subcmd_id == 0x20:  # Reset MCU
            log("Subcmd: reset MCU")

        elif subcmd_id == 0x21:  # Set MCU config
            ack = 0xA0
            payload = bytes([1, 0, 255, 0, 8, 0, 27, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                             0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 200])
            log("Subcmd: set MCU config")

        elif subcmd_id == 0x22:  # Set MCU state
            arg = data[0] if data else 0
            log(f"Subcmd: set MCU state {arg}")

        elif subcmd_id == 0x30:  # Set player lights
            led = data[0] if data else 0
            self.player_led = led
            log(f"Subcmd: set player lights 0x{led:02X}")

        elif subcmd_id == 0x31:  # Get player lights
            ack = 0xB0
            payload = bytes([self.player_led])

        elif subcmd_id == 0x38:  # Set HOME light
            pass

        elif subcmd_id == 0x40:  # Enable IMU (6-axis)
            self.imu_enabled = bool(data[0]) if data else True
            log(f"Subcmd: IMU enable={self.imu_enabled}")

        elif subcmd_id == 0x41:  # Set IMU sensitivity
            log("Subcmd: set IMU sensitivity")

        elif subcmd_id == 0x42:  # Write IMU registers
            pass

        elif subcmd_id == 0x43:  # Read IMU registers
            ack = 0xC0
            cnt = data[2] if len(data) > 2 else 0
            payload = bytes(data[:2]) + bytes(max(0, cnt))

        elif subcmd_id == 0x48:  # Enable vibration
            self.rumble_enabled = bool(data[0]) if data else True
            log(f"Subcmd: rumble enable={self.rumble_enabled}")

        elif subcmd_id == 0x50:  # Get regulated voltage
            ack = 0xD0
            payload = struct.pack('<H', 0x05D0) + bytes([0x00])

        else:
            log(f"Subcmd: unknown 0x{subcmd_id:02X} data={data[:8].hex()}")

        return (bytes([ack, subcmd_id]) + payload)[:36]

    def handle_hid_output(self, report: bytes) -> None:
        if not report:
            return
        if not self._got_output:
            self._got_output = True
            log("Switch started HID handshake.")
            self._reconnect_attempts = 0
            self._reconnect_pending = False
        if report[0] == 0xA2:
            report = report[1:]
        if not report:
            return
        rid = report[0]

        if rid in (0x01, 0x11):  # Rumble + subcommand
            if len(report) < 11:
                log(f"PSM19 short subcmd report id=0x{rid:02X} data={report.hex()}")
                return
            subcmd_id = report[10]
            subcmd_data = report[11:]
            reply = self.handle_subcommand(subcmd_id, subcmd_data)
            # Send 0x21 subcommand reply immediately (takes this tick's slot)
            pkt = self.make_input_report(subcmd_reply=reply)
            now = time.monotonic()
            self._last_full_tx = now
            # Stay quiet for 0.3s after a subcommand reply (joycontrol does this
            # to avoid flooding the Switch during pairing/handshake).
            self._subcmd_quiet_until = now + 0.3
            self.send_report(pkt)
            self.packet_count += 1

        elif rid == 0x10:  # Rumble only
            pass

        elif rid in (0x12, 0x80, 0x82):
            log(f"PSM19 output report id=0x{rid:02X} len={len(report)} data={report[:16].hex()}")

        else:
            log(f"Unhandled HID output report id=0x{rid:02X} len={len(report)} data={report[:16].hex()}")

    def process_ctrl(self) -> bool:
        if not self.ctrl:
            return False
        try:
            data = self.ctrl.recv(1024)
        except BlockingIOError:
            return False
        except OSError as e:
            self.close_connections(f"PSM17 recv OSError: {e}")
            return False
        if not data:
            self.close_connections("PSM17 EOF by Switch")
            return False

        trans = data[0] >> 4
        param = data[0] & 0x0F
        log(f"PSM17 recv trans=0x{trans:X} param=0x{param:X} len={len(data)} hex={data[:20].hex()}")

        if trans == 0x01:  # HID_CONTROL
            if param == 0x05:  # VIRTUAL_CABLE_UNPLUG
                self.close_connections("PSM17 VIRTUAL_CABLE_UNPLUG")
        elif trans == 0x04:  # GET_REPORT
            if self.input_report_mode == INPUT_SIMPLE:
                self.send_ctrl(self.make_simple_input_report())
            else:
                self.send_ctrl(self.make_input_report())
        elif trans == 0x05:  # SET_REPORT
            if len(data) > 1:
                self.handle_hid_output(data[1:])
            self.send_ctrl(b'\x00')  # HANDSHAKE_SUCCESS
        elif trans == 0x06:  # GET_PROTOCOL
            self.send_ctrl(b'\xA0\x01')  # Report protocol
        elif trans == 0x07:  # SET_PROTOCOL
            self.send_ctrl(b'\x00')
        elif trans == 0x08:  # GET_IDLE
            self.send_ctrl(b'\xA0\x00')
        elif trans == 0x09:  # SET_IDLE
            self.send_ctrl(b'\x00')
        else:
            log(f"PSM17 unknown HIDP trans=0x{trans:X} param=0x{param:X} data={data.hex()}")
        return True

    def process_it(self) -> bool:
        if not self.it:
            return False
        try:
            data = self.it.recv(1024)
        except BlockingIOError:
            return False
        except OSError as e:
            self.close_connections(f"PSM19 recv OSError: {e}")
            return False
        if not data:
            self.close_connections("PSM19 EOF by Switch")
            return False
        self.handle_hid_output(data)
        return True

    def tick(self) -> None:
        if not self.connected():
            return
        now = time.monotonic()
        # Until the Switch answers, nudge it with an input report: the console
        # does not initiate the HID handshake on its own.
        #
        # IMPORTANT: send a *valid* report. A real Pro Controller in simple HID
        # mode (0x3F) pushes well-formed 0x3F packets; junk reports (report id
        # 0x00) are what made the console hang up again about a second after
        # reopening the channels. Keep the rate modest so the ACL does not back
        # up while the link sits in sniff mode.
        if not self._got_output:
            if now >= self._probe_next:
                self._probe_next = now + 0.1
                self.send_report(self.make_simple_input_report())
                self.packet_count += 1
            return
        # Do not interleave 0x30 reports with a subcommand exchange.
        if now < self._subcmd_quiet_until:
            return
        if self.input_report_mode == INPUT_SIMPLE:
            return
        if now - self._last_full_tx < 0.014:
            return
        self._last_full_tx = now
        report = self.make_input_report()
        self.send_report(report)
        self.packet_count += 1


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
# Mapping DS4 -> Switch Pro Controller
# -----------------------------

def apply_mapping(ds4: DS4State, sw: ControllerState) -> None:
    sw.buttons_r = 0
    sw.buttons_shared = 0
    sw.buttons_l = 0

    if ds4.cross:
        sw.buttons_r |= SW_B
    if ds4.circle:
        sw.buttons_r |= SW_A
    if ds4.square:
        sw.buttons_r |= SW_Y
    if ds4.triangle:
        sw.buttons_r |= SW_X
    if ds4.r1:
        sw.buttons_r |= SW_R
    if ds4.r2_btn or ds4.r2 > 200:
        sw.buttons_r |= SW_ZR

    if ds4.options:
        sw.buttons_shared |= SW_PLUS
    if ds4.share:
        sw.buttons_shared |= SW_MINUS
    if ds4.r3:
        sw.buttons_shared |= SW_RSTICK
    if ds4.l3:
        sw.buttons_shared |= SW_LSTICK
    if ds4.ps:
        sw.buttons_shared |= SW_HOME
    if ds4.tpad:
        sw.buttons_shared |= SW_CAPTURE

    hat = ds4.dpad if 0 <= ds4.dpad <= 8 else 0x08
    sw.hat = hat
    if hat in (0x07, 0x00, 0x01):
        sw.buttons_l |= SW_UP
    if hat in (0x01, 0x02, 0x03):
        sw.buttons_l |= SW_RIGHT
    if hat in (0x03, 0x04, 0x05):
        sw.buttons_l |= SW_DOWN
    if hat in (0x05, 0x06, 0x07):
        sw.buttons_l |= SW_LEFT

    if ds4.l1:
        sw.buttons_l |= SW_L
    if ds4.l2_btn or ds4.l2 > 200:
        sw.buttons_l |= SW_ZL

    sw.lx = axis_ds_to_sw(ds4.lx)
    sw.ly = axis_ds_to_sw_inv(ds4.ly)
    sw.rx = axis_ds_to_sw(ds4.rx)
    sw.ry = axis_ds_to_sw_inv(ds4.ry)


# -----------------------------
# Main loop
# -----------------------------

class Bridge:
    def __init__(self, ds4_path: Optional[str] = None, manage_daemon: bool = True, reconnect_mac: Optional[str] = None,
                 reconnect_only: bool = False):
        self.ds4 = DS4Reader(ds4_path)
        self.bluez = BlueZManager(manage_daemon=manage_daemon)
        self.reconnect_only = reconnect_only
        self.emu: Optional[SwitchProEmulator] = None
        self.adapter_mac = ''
        self.ctrl_server: Optional[socket.socket] = None
        self.it_server: Optional[socket.socket] = None
        self.running = True
        self.last_switch_mac: Optional[str] = reconnect_mac
        self._was_switch_connected = False
        self._reconnect_pending = False
        self._reconnect_at = 0.0
        self._reconnect_attempts = 0
        self._reconnect_lock = threading.Lock()
        self._reconnect_thread: Optional[threading.Thread] = None
        self._pending_pair: Optional[tuple[socket.socket, socket.socket, str]] = None
        self._last_incoming = 0.0

    def stop(self, *_) -> None:
        self.running = False

    def setup(self) -> None:
        if os.geteuid() != 0:
            die("Need root to manage Bluetooth/L2CAP PSMs. Run with: sudo python3 src/ds4_to_switch.py")

        init_bridge_log()

        self.bluez.start_daemon()
        self.adapter_mac = self.bluez.setup_dbus_and_sdp()
        init_spi_rom()

        log(f"Opening L2CAP HID servers on {self.adapter_mac} (PSM 17 control, PSM 19 interrupt)...")
        self.ctrl_server = make_l2cap_listen(self.adapter_mac, PSM_HID_CONTROL)
        self.it_server = make_l2cap_listen(self.adapter_mac, PSM_HID_INTERRUPT)
        log("L2CAP servers listening.")
        if self.last_switch_mac:
            self._reconnect_pending = True
            self._reconnect_at = time.time() + 0.5
            self._reconnect_attempts = 0
        log("")
        log("=== READY ===")
        log("On your Nintendo Switch 1: go to 'Controllers' -> 'Change Grip/Order'.")
        log("The Switch should discover this machine as 'Pro Controller'.")
        log("Connect a DualShock 4 over USB. Press Ctrl+C to quit.")
        log("")

    def _start_reconnect_worker(self, switch_mac: str) -> None:
        if self._reconnect_thread and self._reconnect_thread.is_alive():
            return

        def worker():
            ctrl_s = None
            it_s = None
            try:
                log(f"Attempting L2CAP reconnect to Switch {switch_mac} (PSM 17/19)...")
                ctrl_s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
                ctrl_s.settimeout(3.0)
                ctrl_s.bind((self.adapter_mac, 0))
                ctrl_s.connect((switch_mac, PSM_HID_CONTROL))
                ctrl_s.setblocking(False)
                allow_sniff(ctrl_s)

                it_s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
                it_s.settimeout(3.0)
                it_s.bind((self.adapter_mac, 0))
                it_s.connect((switch_mac, PSM_HID_INTERRUPT))
                it_s.setblocking(False)
                allow_sniff(it_s)

                with self._reconnect_lock:
                    if self.emu and not self.emu.connected():
                        self._pending_pair = (ctrl_s, it_s, switch_mac)
                        ctrl_s = None
                        it_s = None
            except OSError as e:
                log(f"Reconnect attempt to {switch_mac} failed: {e}")
            finally:
                for sock in (ctrl_s, it_s):
                    if sock is not None:
                        try:
                            sock.close()
                        except Exception:
                            pass

        self._reconnect_thread = threading.Thread(target=worker, daemon=True)
        self._reconnect_thread.start()

    def _request_sniff(self, switch_mac: str) -> None:
        # The Switch requests sniff mode after the controller is registered.
        # On this Realtek adapter the Switch-proposed sniff params can be
        # rejected (Mode Change status 0x20 -> Switch drops the link). Proactively
        # enter sniff with conservative params so the link is already sniffing.
        def worker():
            try:
                time.sleep(2.0)
                if not self.emu or not self.emu.connected():
                    return
                # Find ACL handle for the switch.
                r = os.popen("hcitool con 2>/dev/null").read()
                handle = None
                for line in r.splitlines():
                    if switch_mac.upper() in line.upper() and "handle" in line.lower():
                        m = re.search(r"handle\s+(\d+)", line, re.IGNORECASE)
                        if m:
                            handle = int(m.group(1))
                            break
                if handle is None:
                    return
                # HCI Sniff Mode: OGF=0x02 OCF=0x0003
                # params: handle, max_interval, min_interval, attempt, timeout (LE)
                # Use conservative values (slots): max=800, min=400, attempt=4, timeout=1
                def le16(v): return v & 0xFF, (v >> 8) & 0xFF
                h = le16(handle); mx=le16(800); mn=le16(400); at=le16(4); to=le16(1)
                cmd = f"hcitool cmd 0x02 0x0003 0x{h[0]:02x} 0x{h[1]:02x} 0x{mx[0]:02x} 0x{mx[1]:02x} 0x{mn[0]:02x} 0x{mn[1]:02x} 0x{at[0]:02x} 0x{at[1]:02x} 0x{to[0]:02x} 0x{to[1]:02x}"
                os.system(cmd + " >/dev/null 2>&1")
                log(f"Requested sniff mode for handle {handle} ({switch_mac})")
            except Exception as e:
                warn(f"sniff request failed: {e}")
        threading.Thread(target=worker, daemon=True).start()

    def _consume_pending_reconnect(self) -> None:
        with self._reconnect_lock:
            pair = self._pending_pair
            self._pending_pair = None
        if not pair or not self.emu:
            return
        ctrl_s, it_s, switch_mac = pair
        if self.emu.connected():
            for sock in (ctrl_s, it_s):
                try:
                    sock.close()
                except Exception:
                    pass
            return
        self.emu.ctrl = ctrl_s
        self.emu.ctrl_addr = (switch_mac, PSM_HID_CONTROL)
        self.emu.it = it_s
        self.emu.it_addr = (switch_mac, PSM_HID_INTERRUPT)
        self._reconnect_pending = False
        self._was_switch_connected = True
        log(f"Reconnected to Switch {switch_mac} (PSM 17 & 19). Sending input reports...")
        self._request_sniff(switch_mac)

    def cleanup(self) -> None:
        log("Cleaning up...")
        for srv in (self.ctrl_server, self.it_server):
            if srv:
                try:
                    srv.close()
                except Exception:
                    pass
        if self.emu:
            self.emu.close_connections()
        self.ds4.close()
        self.bluez.stop()
        log("Bye.")

    def accept_connections(self) -> None:
        if not self.emu:
            return
        if self.ctrl_server and self.emu.ctrl is None:
            res = accept_l2cap(self.ctrl_server)
            if res:
                conn, addr = res
                self.emu.ctrl = conn
                self.emu.ctrl_addr = addr
                self._last_incoming = time.time()
                if isinstance(addr, tuple) and addr:
                    self.last_switch_mac = addr[0]
                    self._trust_async(addr[0])
                log(f"Switch connected HID Control (PSM 17) from {addr}")
        if self.it_server and self.emu.it is None:
            res = accept_l2cap(self.it_server)
            if res:
                conn, addr = res
                self.emu.it = conn
                self.emu.it_addr = addr
                self._last_incoming = time.time()
                if isinstance(addr, tuple) and addr:
                    self.last_switch_mac = addr[0]
                self._reconnect_pending = False
                self._reconnect_attempts = 0
                self._was_switch_connected = True
                log(f"Switch connected HID Interrupt (PSM 19) from {addr}")
                log("Switch link established (both channels). Sending input reports...")

    def _trust_async(self, mac: str) -> None:
        # BlueZ D-Bus calls can take hundreds of milliseconds; never do them
        # inline with an accept, the console starts its HID handshake right
        # after the channels are up and expects replies within milliseconds.
        def worker():
            try:
                self.bluez.trust_device(mac)
            except Exception:
                pass

        threading.Thread(target=worker, daemon=True).start()

    def loop(self) -> None:
        self.emu = SwitchProEmulator(self.adapter_mac)
        last_ds4_try = 0.0
        last_status = 0.0
        tick_interval = 1.0 / 60.0
        next_tick = time.monotonic() + tick_interval

        while self.running:
            now_mono = time.monotonic()
            now_wall = time.time()

            if self.ds4.fd is None and (now_wall - last_ds4_try) > 2.0:
                last_ds4_try = now_wall
                self.ds4.open()

            # Build select list
            rlist = []
            for s in (self.ctrl_server, self.it_server, self.emu.ctrl, self.emu.it):
                if s is not None:
                    rlist.append(s)
            if self.ds4.fd is not None:
                rlist.append(self.ds4.fd)

            timeout = max(0.001, min(0.05, next_tick - now_mono))
            try:
                readable, _, _ = select.select(rlist, [], [], timeout)
            except (InterruptedError, ValueError):
                readable = []

            if self.ctrl_server in readable or self.it_server in readable:
                self.accept_connections()

            self._consume_pending_reconnect()

            # Detect disconnect -> trigger automatic outgoing reconnect back to Switch
            if self._was_switch_connected and not self.emu.connected():
                self._was_switch_connected = False
                if self.last_switch_mac:
                    self._reconnect_pending = True
                    # Give the console a moment: it often re-opens the HID
                    # channels on its own right after leaving Change Grip/Order.
                    self._reconnect_at = now_wall + 6.0
                    self._reconnect_attempts = 0

            if self._reconnect_pending and not self.emu.connected() and self.last_switch_mac:
                # If the console is paging us on its own, let it. Two devices
                # paging each other at the same time causes paging collisions
                # and half-open connections the console immediately drops.
                console_knocking = (now_wall - self._last_incoming) < 10.0
                if now_wall >= self._reconnect_at and self._reconnect_attempts < 4 and not console_knocking:
                    self._reconnect_attempts += 1
                    self._reconnect_at = now_wall + 8.0
                    self._start_reconnect_worker(self.last_switch_mac)
                elif self._reconnect_attempts >= 4:
                    self._reconnect_pending = False
                    log("Gave up outgoing reconnect; still listening for the Switch.")

            if self.ds4.fd is not None and self.ds4.fd in readable:
                for _ in range(64):
                    if not self.ds4.read_once():
                        break

            with self.ds4.lock:
                ds4s = DS4State(**self.ds4.state.__dict__)
            with self.emu.state_lock:
                apply_mapping(ds4s, self.emu.state)

            if self.emu.ctrl and self.emu.ctrl in readable:
                for _ in range(16):
                    if not self.emu.process_ctrl():
                        break
            if self.emu.it and self.emu.it in readable:
                for _ in range(16):
                    if not self.emu.process_it():
                        break

            now_mono = time.monotonic()
            if now_mono >= next_tick:
                self.emu.tick()
                next_tick += tick_interval
                if next_tick < now_mono - 0.1:
                    next_tick = now_mono + tick_interval

            if now_wall - last_status > 5.0:
                last_status = now_wall
                swc = "yes" if self.emu.connected() else "no"
                ds4c = "yes" if (self.ds4.fd is not None) else "no"
                log(
                    f"status: switch_connected={swc} ds4_connected={ds4c} "
                    f"mode=0x{self.emu.input_report_mode:02X} packets={self.emu.packet_count}"
                )

    def run(self) -> None:
        try:
            self.setup()
            self.loop()
        except KeyboardInterrupt:
            log("Interrupted.")
        finally:
            self.cleanup()


def main() -> None:
    parser = argparse.ArgumentParser(description="DS4 -> Switch Pro Controller (Linux terminal prototype)")
    parser.add_argument('--ds4', help='Path to DS4 hidraw device (auto-detect if omitted)', default=None)
    parser.add_argument('--reconnect', help='Switch BD_ADDR to reconnect to directly (e.g. 04:03:D6:A0:6F:B9)', default=None)
    parser.add_argument('--no-manage-bluetoothd', action='store_true',
                        help='Do not stop/restart bluetooth.service; use already-running bluetoothd')
    parser.add_argument('--restore', action='store_true',
                        help='Repair system Bluetooth (unmask/start) and exit.')
    args = parser.parse_args()

    if args.restore:
        init_bridge_log()
        log("Repairing system Bluetooth service...")
        BlueZManager.repair_system_bluetooth()
        log("Bluetooth repair attempted. Check: systemctl is-active bluetooth")
        return

    bridge = Bridge(
        ds4_path=args.ds4,
        manage_daemon=not args.no_manage_bluetoothd,
        reconnect_mac=args.reconnect,
    )
    signal.signal(signal.SIGINT, bridge.stop)
    signal.signal(signal.SIGTERM, bridge.stop)
    bridge.run()


if __name__ == '__main__':
    main()
