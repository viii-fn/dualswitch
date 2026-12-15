#!/usr/bin/env python3
"""
Lightweight terminal bridge: DualShock 4 (USB) -> Nintendo Switch Pro Controller (Bluetooth)
Target: Nintendo Switch 1 (OG)

Requires: Linux, BlueZ (bluetoothd running), python3-dbus, python3-gi, root.
Run:
  sudo python3 src/ds4_to_switch.py

Then on the Switch: Controllers -> Change Grip/Order (or pair a new controller).

Notes:
- This is a terminal prototype (no GUI, no remapping). Default mapping only.
- It makes this machine advertise as a Nintendo Switch Pro Controller over Bluetooth Classic.
- You may need to disconnect other Bluetooth devices from the adapter during testing.
"""
from __future__ import annotations

import argparse
import errno
import fcntl
import glob
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass

# -----------------------------
# Constants
# -----------------------------
DS4_VID = 0x054C
DS4_PIDS = {0x05C4, 0x09CC}

PRO_CONTROLLER_NAME = "Pro Controller"
PRO_CONTROLLER_CLASS = 0x000508  # Gamepad/Joystick + Peripheral

PSM_HID_CONTROL = 17
PSM_HID_INTERRUPT = 19

HIDIOCGRAWINFO = 0x80084803
HIDIOCGRAWNAME_256 = 0x81004804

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

def log(msg: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def warn(msg: str) -> None:
    log(f"WARN: {msg}")


def die(msg: str) -> None:
    log(f"ERROR: {msg}")
    sys.exit(1)


def run(cmd: list[str], check: bool = False) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, text=True, capture_output=True, check=check)


def clamp(v: int, lo: int, hi: int) -> int:
    return lo if v < lo else hi if v > hi else v


def le16(v: int) -> bytes:
    return struct.pack('<H', v & 0xFFFF)


def le32(v: int) -> bytes:
    return struct.pack('<I', v & 0xFFFFFFFF)


def mac_str_to_bytes(mac: str) -> bytes:
    parts = mac.strip().split(':')
    if len(parts) != 6:
        return bytes.fromhex('001122334455')
    return bytes(int(p, 16) for p in parts)


def mac_bytes_reversed(mac: str) -> bytes:
    # Switch SPI stores MAC in reverse byte order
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
    # DS 0..255 center 128 -> Switch 0..4095 center 2048
    return clamp(int(round(v * 4095 / 255)), 0, 4095)


def axis_ds_to_sw_inv(v: int) -> int:
    return 4095 - axis_ds_to_sw(v)


# -----------------------------
# SDP record for Nintendo Switch Pro Controller
# -----------------------------
# Minimal but functional SDP record identifying as a Switch Pro Controller HID device.
# Uses the Pro Controller's HID report descriptor.
SDP_XML = r'''<?xml version="1.0" encoding="UTF-8" ?>
<record>
  <attribute id="0x0001">
    <sequence>
      <uuid value="0x0011"/>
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
        <uuid value="0x0011"/>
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
    <text value="Wireless Gamepad"/>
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
        <text encoding="hex" value="05010905A10115002501350045017501950E05091901290B810295038101050125074601B8750495016500050719002AFF0081027508950481030600FF852109017508953F8103858109027508953F8103850109037508953F9183851009047508953F9183858009057508953F9183858209067508953F9183C0"/>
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
    <uint16 value="0x1F40"/>
  </attribute>
  <attribute id="0x020d">
    <boolean value="true"/>
  </attribute>
  <attribute id="0x020e">
    <boolean value="false"/>
  </attribute>
  <attribute id="0x020f">
    <uint16 value="0x0640"/>
  </attribute>
  <attribute id="0x0210">
    <uint16 value="0x0C80"/>
  </attribute>
</record>
'''

# -----------------------------
# BlueZ adapter setup
# -----------------------------

def get_adapter_path() -> str:
    # default adapter
    r = run(['bluetoothctl', 'list'])
    for line in r.stdout.splitlines():
        # "Controller AA:BB:CC:DD:EE:FF Name [default]"
        if 'Controller' in line:
            parts = line.split()
            if len(parts) >= 2:
                mac = parts[1]
                return f"/org/bluez/hci{mac_to_hci_index(mac)}"
    # fallback
    return '/org/bluez/hci0'


def mac_to_hci_index(mac: str) -> int:
    # best-effort: query hciconfig
    r = run(['hciconfig'])
    cur = None
    for line in r.stdout.splitlines():
        if line.startswith('hci'):
            cur = line.split(':')[0].strip()
        if cur and mac.lower() in line.lower():
            try:
                return int(cur.replace('hci', ''))
            except Exception:
                pass
    return 0


def get_adapter_mac() -> str:
    # Try bluetoothctl first (if bluetoothd is running)
    r = run(['bluetoothctl', 'list'])
    for line in r.stdout.splitlines():
        if 'Controller' in line:
            parts = line.split()
            if len(parts) >= 2:
                return parts[1].strip()
    # Fallback: hciconfig
    r = run(['hciconfig'])
    for line in r.stdout.splitlines():
        line = line.strip()
        if 'BD Address:' in line:
            return line.split('BD Address:')[1].strip().split()[0]
    # Fallback: btmgmt info
    r = run(['btmgmt', 'info'])
    for line in r.stdout.splitlines():
        line = line.strip()
        if line.lower().startswith('addr') and ':' in line:
            # e.g. "addr 40:B8:9A:3B:EC:04 (public)"
            parts = line.split()
            for p in parts:
                if p.count(':') == 5:
                    return p.strip()
    return '00:00:00:00:00:00'


def setup_adapter(adapter_mac: str) -> dict:
    """Configure adapter to look like a Switch Pro Controller. Returns original state for restore."""
    log(f"Configuring Bluetooth adapter {adapter_mac} as '{PRO_CONTROLLER_NAME}' (class 0x{PRO_CONTROLLER_CLASS:06X})")

    original = {}

    # Save original alias/class where possible (best-effort; works only if bluetoothd is running)
    r = run(['bluetoothctl', 'show'])
    for line in r.stdout.splitlines():
        line = line.strip()
        if line.startswith('Alias:'):
            original['alias'] = line.split(':', 1)[1].strip()
        if line.startswith('Class:'):
            original['class'] = line.split(':', 1)[1].strip()
        if line.startswith('Discoverable:'):
            original['discoverable'] = 'yes' in line.lower()
        if line.startswith('Pairable:'):
            original['pairable'] = 'yes' in line.lower()

    # Prefer btmgmt (kernel mgmt socket; works even without bluetoothd).
    # Avoid power-cycling the adapter here because it can disrupt a manually started bluetoothd.
    cmds = [
        ['btmgmt', 'name', PRO_CONTROLLER_NAME, PRO_CONTROLLER_NAME[:8]],
        ['btmgmt', 'class', '5', '8'],  # major=peripheral(5), minor=gamepad(8) -> 0x000508
        ['btmgmt', 'connectable', 'on'],
        ['btmgmt', 'discov', 'yes'],
        ['btmgmt', 'pairable', 'on'],
        ['btmgmt', 'power', 'on'],
    ]
    for cmd in cmds:
        r = run(cmd)
        if r.returncode != 0:
            msg = (r.stderr or r.stdout).strip()
            if msg:
                warn(f"{' '.join(cmd)} -> {msg}")

    # Also set via bluetoothctl if bluetoothd is running (nice-to-have)
    run(['bluetoothctl', 'system-alias', PRO_CONTROLLER_NAME])
    run(['bluetoothctl', 'discoverable', 'on'])
    run(['bluetoothctl', 'pairable', 'on'])

    time.sleep(0.3)
    log("Adapter configured.")
    return original


def restore_adapter(original: dict) -> None:
    log("Restoring adapter settings...")
    if 'alias' in original:
        run(['bluetoothctl', 'system-alias', original['alias']])
    else:
        run(['bluetoothctl', 'system-alias', ''])
    run(['bluetoothctl', 'discoverable', 'off'])
    # restore class best-effort
    run(['btmgmt', 'discov', 'no'])

# -----------------------------
# SDP registration (via dbus to bluetoothd's ServiceRecord/ or via sdptool)
# -----------------------------

def register_sdp_record() -> Optional[str]:
    """Register HID SDP record. Returns a handle/token for cleanup, or None."""
    # Write XML to a temp file (for sdptool fallback)
    path = '/tmp/opencode/dualswitch_pro_controller_sdp.xml'
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(SDP_XML)

    # Try sdptool first (requires bluetoothd --compat)
    r = run(['sdptool', 'add', path])
    out = (r.stdout or '').strip()
    errout = (r.stderr or '').strip()
    if r.returncode == 0:
        log(f"SDP record registered via sdptool: {out or 'ok'}")
        return 'sdptool'

    warn(f"sdptool add failed (rc={r.returncode}): {errout or out or '(no output)'}")

    # Fallback: register as a BlueZ profile with the SDP XML record.
    # This requires bluetoothd running (the script assumes it is).
    try:
        import dbus
        bus = dbus.SystemBus()
        mgr = dbus.Interface(bus.get_object('org.bluez', '/org/bluez'), 'org.bluez.ProfileManager1')
        opts = {
            'ServiceRecord': SDP_XML,
            'Role': 'server',
            'RequireAuthentication': False,
            'RequireAuthorization': False,
        }
        profile_path = '/dualswitch/procontroller'
        mgr.RegisterProfile(profile_path, '00001124-0000-1000-8000-00805f9b34fb', opts)
        log("SDP record registered via BlueZ ProfileManager1.")
        return 'dbus:' + profile_path
    except Exception as e:
        warn(f"BlueZ ProfileManager1 SDP registration failed: {e}")

    warn("Could not register SDP record. Fresh Switch pairing will likely fail.")
    warn("Make sure bluetoothd was started with --compat: sudo /usr/lib/bluetooth/bluetoothd --compat --noplugin=input")
    return None

def unregister_sdp_record(token: Optional[str]) -> None:
    if token == 'sdptool':
        # remove local records we added (best effort)
        r = run(['sdptool', 'browse', 'local'])
        # Can't easily know handle; try removing common dynamic handles not safe.
        # sdptool del <handle> would be better but we didn't capture it.
        log("SDP record left registered (sdptool handle unknown); it will clear on bluetoothd restart.")


# -----------------------------
# L2CAP HID sockets (server side = the controller/device)
# -----------------------------

def make_l2cap_listen(addr: str, psm: int) -> socket.socket:
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    # Try to set security level low so Switch can connect (BlueZ handles pairing)
    try:
        # BT_SECURITY = 4, BT_SECURITY_SDP = 0
        BT_SECURITY = 4
        s.setsockopt(socket.SOL_BLUETOOTH if hasattr(socket, 'SOL_BLUETOOTH') else 274, BT_SECURITY, 0)
    except Exception:
        pass
    try:
        s.bind((addr, psm))
    except OSError as e:
        if e.errno == errno.EACCES:
            die(f"Permission denied binding L2CAP PSM {psm}. Run as root (sudo).")
        if e.errno == errno.EADDRINUSE:
            die(
                f"L2CAP PSM {psm} is in use (BlueZ 'input' plugin is holding it).\n"
                f"  Fix (run in a separate terminal, or before starting this script):\n"
                f"    sudo systemctl stop bluetooth\n"
                f"    sudo bluetoothd --compat --noplugin=input &\n"
                f"    sleep 1\n"
                f"  Then run this script again:\n"
                f"    sudo python3 src/ds4_to_switch.py\n"
                f"  When done, restore normal Bluetooth:\n"
                f"    sudo killall bluetoothd; sudo systemctl start bluetooth"
            )
        raise
    s.listen(1)
    s.setblocking(False)
    return s


def accept_l2cap(server: socket.socket) -> Optional[tuple[socket.socket, tuple]]:
    try:
        conn, addr = server.accept()
        conn.setblocking(False)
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

# SPI memory map (minimal)
SPI_ROM = bytearray(0x100000)  # 1MB sparse


def init_spi_rom(adapter_mac: str) -> None:
    # Controller type: Pro Controller
    SPI_ROM[0x6012] = 0x03
    # MAC address (reverse)
    macr = mac_bytes_reversed(adapter_mac)
    SPI_ROM[0x6015:0x601B] = macr
    # Serial-ish
    SPI_ROM[0x601B:0x6021] = b'\x00' * 6

    # IMU calibration (factory) - neutral values that look sane
    # accel origin/scale
    def put_u16(addr: int, v: int):
        SPI_ROM[addr:addr+2] = struct.pack('<H', v & 0xFFFF)
    def put_s16(addr: int, v: int):
        SPI_ROM[addr:addr+2] = struct.pack('<h', v)

    # Accelerometer calibration 0x6020..0x6037
    # origin XYZ then sensitivity XYZ (defaults around 0x4000 / neutral)
    # Use neutral calibration: origin 0, sensitivity 16384 (1g)
    put_s16(0x6020, 0)      # acc origin X
    put_s16(0x6022, 0)      # acc origin Y
    put_s16(0x6024, 0)      # acc origin Z
    put_s16(0x6026, 0x4000) # acc sens X
    put_s16(0x6028, 0x4000) # acc sens Y
    put_s16(0x602A, 0x4000) # acc sens Z
    put_s16(0x602C, 0x4000) # acc coeff X
    put_s16(0x602E, 0x4000) # acc coeff Y
    put_s16(0x6030, 0x4000) # acc coeff Z

    # Gyro calibration 0x603D..0x6054
    put_s16(0x603D, 0)  # gyro origin X
    put_s16(0x603F, 0)  # gyro origin Y
    put_s16(0x6041, 0)  # gyro origin Z
    put_s16(0x6043, 0x343B)  # gyro sens X
    put_s16(0x6045, 0x343B)  # gyro sens Y
    put_s16(0x6047, 0x343B)  # gyro sens Z
    put_s16(0x6049, 0x343B)  # gyro coeff X
    put_s16(0x604B, 0x343B)  # gyro coeff Y
    put_s16(0x604D, 0x343B)  # gyro coeff Z

    # Stick calibration (factory) left 0x603D? Actually stick cal is at 0x603D/0x6046 in some maps.
    # The canonical map:
    # 0x603D - 0x6045: left stick factory calibration
    # 0x6046 - 0x604E: right stick factory calibration
    # But addresses overlap with gyro in some docs - use the common dekuNukem map:
    # Left stick cal:  0x603D (6 bytes)
    # Right stick cal: 0x6046 (6 bytes)
    # Stick params: 0x6086, 0x6098, 0x6107 etc
    # To be safe fill both plausible regions with centered calibration.

    def encode_stick_cal(cx=0x800, cy=0x800, max_above=0x600, max_below=0x600):
        # 6 bytes packed 12-bit: max_above_x, max_above_y, cx, cy, max_below_x, max_below_y
        # format used by Switch:
        # b0: cal_x_max[7:0]
        # b1: cal_x_max[11:8] | cal_y_max[3:0]<<4
        # b2: cal_y_max[11:4]
        # b3: cal_x_center[7:0]
        # b4: cal_x_center[11:8] | cal_y_center[3:0]<<4
        # b5: cal_y_center[11:4]
        # b6: cal_x_min[7:0]  (max_below)
        # b7: cal_x_min[11:8] | cal_y_min[3:0]<<4
        # b8: cal_y_min[11:4]
        # but factory stores 6 bytes per stick in a compact form; easier to also write user cal.
        b = bytearray(9)
        b[0] = max_above & 0xFF
        b[1] = ((max_above >> 8) & 0x0F) | ((max_above & 0x0F) << 4)
        b[2] = (max_above >> 4) & 0xFF
        b[3] = cx & 0xFF
        b[4] = ((cx >> 8) & 0x0F) | ((cy & 0x0F) << 4)
        b[5] = (cy >> 4) & 0xFF
        b[6] = max_below & 0xFF
        b[7] = ((max_below >> 8) & 0x0F) | ((max_below & 0x0F) << 4)
        b[8] = (max_below >> 4) & 0xFF
        return bytes(b)

    # Common encoding (the 6-byte form used at 0x603D/0x6046):
    def encode_stick_cal_6(cx=0x800, cy=0x800):
        # [xmax_ymax_hi, ymax_lo|xmax_hi??] this is messy; use the known-good 6 byte encoding:
        # data[0] = (x_max & 0xFF0) >> 4?  Easier: use a known neutral calibration blob.
        # Neutral 6-byte cal (center 0x800, range 0xA00-ish) commonly used:
        return bytes([0x00, 0x80, 0x00, 0x80, 0x00, 0x80])  # not perfect but harmless as fallback

    # Known-good neutral factory stick calibration (6 bytes each)
    # left:  0x603D..0x6042, right: 0x6046..0x604B
    # Format (6 bytes):
    # d0 = max_x & 0xFF
    # d1 = (max_x>>8) | ((max_y&0x0F)<<4)
    # d2 = (max_y>>4)
    # d3 = center_x & 0xFF
    # d4 = (center_x>>8) | ((center_y&0x0F)<<4)
    # d5 = center_y>>4  -- this is only 6 bytes (max+center) in some layouts; 
    # actually real layout is 9 bytes / 3 words: above, center, below.
    neutral9 = bytes([
        0xB2, 0x6C, 0x8B,  # above (approx)
        0x00, 0x88, 0x80,  # center ~0x800
        0xB2, 0x6C, 0x8B,  # below
    ])
    # Write at common locations
    SPI_ROM[0x603D:0x6046] = neutral9
    SPI_ROM[0x6046:0x604F] = neutral9
    # User stick calibration (0x8010/0x801B) with magic 0xA1B2 prefix indicating present
    user_cal = bytes([0xB2, 0xA1]) + neutral9  # magic + 9 bytes
    SPI_ROM[0x8010:0x8010+len(user_cal)] = user_cal
    SPI_ROM[0x801B:0x801B+len(user_cal)] = user_cal

    # IMU user calibration magic (0x8026/0x8035) - 0xA1B2 = present
    SPI_ROM[0x8026:0x8028] = bytes([0xB2, 0xA1])
    SPI_ROM[0x8028:0x8035] = SPI_ROM[0x6020:0x602D]  # copy factory accel
    SPI_ROM[0x8035:0x8037] = bytes([0xB2, 0xA1])
    SPI_ROM[0x8037:0x8044] = SPI_ROM[0x603D-0x20+0x20:0x603D-0x20+0x2D] if False else SPI_ROM[0x603D:0x604A]

    # Color/body (0x6050 region)
    SPI_ROM[0x6050:0x6053] = bytes([0xFF, 0xFF, 0xFF])  # body color
    SPI_ROM[0x6053:0x6056] = bytes([0x44, 0x44, 0x44])  # buttons
    SPI_ROM[0x6056:0x6059] = bytes([0xFF, 0xFF, 0xFF])  # left grip
    SPI_ROM[0x6059:0x605C] = bytes([0xFF, 0xFF, 0xFF])  # right grip

    log("SPI ROM initialized (calibration/MAC stub).")


@dataclass
class ControllerState:
    buttons_r: int = 0  # Y X B A SRR SLR R ZR
    buttons_shared: int = 0  # - + RStick LStick Home Cap
    buttons_l: int = 0  # Down Up Right Left SRL SLL L ZL
    hat: int = 0x08
    lx: int = 0x800
    ly: int = 0x800
    rx: int = 0x800
    ry: int = 0x800
    # battery: 0-8 (8=full), charging bit
    battery: int = 0x08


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
        self.running = True
        self.player_led = 0x01  # player 1
        self.input_report_mode = 0x30
        self.imu_enabled = False
        self.rumble_enabled = True
        self.last_cmd = 0x00
        self.subcmd_reply_queue: list[bytes] = []
        self.spi_flash = SPI_ROM

    def close_connections(self) -> None:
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
        self.subcmd_reply_queue.clear()
        self.input_report_mode = 0x30
        log("Switch disconnected (waiting for reconnect)...")

    def connected(self) -> bool:
        return self.ctrl is not None and self.it is not None

    def send_report(self, data: bytes) -> None:
        if not self.it:
            return
        try:
            self.it.send(data)
        except BlockingIOError:
            # drop if buffer full (better than blocking the loop)
            pass
        except OSError as e:
            warn(f"send_report failed: {e}")
            self.close_connections()

    def next_timer(self) -> int:
        t = self.timer
        self.timer = (self.timer + 1) & 0xFF
        return t

    def make_input_report(self, include_subcmd_reply: Optional[bytes] = None) -> bytes:
        with self.state_lock:
            st = ControllerState(
                buttons_r=self.state.buttons_r,
                buttons_shared=self.state.buttons_shared,
                buttons_l=self.state.buttons_l,
                hat=self.state.hat,
                lx=self.state.lx, ly=self.state.ly,
                rx=self.state.rx, ry=self.state.ry,
                battery=self.state.battery,
            )

        timer = self.next_timer()
        # Battery + connection info (byte 2): high nibble battery, low nibble connection
        # 0x8E = full/pro/usb? common values: 0x91 (full, joy/pro), 0x8E
        batt_con = ((st.battery & 0x0F) << 4) | 0x01  # battery level + pro controller

        # 0x30 standard full report (60 bytes total including report id)
        buf = bytearray(64)
        buf[0] = 0xA1  # HID input report
        buf[1] = 0x30  # report id
        buf[2] = timer
        buf[3] = batt_con
        buf[4] = st.buttons_r
        buf[5] = st.buttons_shared
        buf[6] = st.buttons_l
        # left stick (3 bytes) + right stick (3 bytes)
        ls = pack_stick(st.lx, st.ly)
        rs = pack_stick(st.rx, st.ry)
        buf[7:10] = ls
        buf[10:13] = rs
        buf[13] = 0x00  # vibrator input

        if include_subcmd_reply is not None:
            # subcommand reply goes at offset 14.. (after 0x30 header fields)
            # format: [subcmd_reply_id][subcmd_id][data...]
            # For 0x21 replies, report ID stays 0x21 or we embed in 0x30? 
            # Actually: when replying to subcommand, send report 0x21
            reply = bytearray(64)
            reply[0] = 0xA1
            reply[1] = SUBCMD_REPLY
            reply[2] = timer
            reply[3] = batt_con
            reply[4] = st.buttons_r
            reply[5] = st.buttons_shared
            reply[6] = st.buttons_l
            reply[7:10] = ls
            reply[10:13] = rs
            reply[13] = 0x00
            # subcommand reply data starts at byte 14
            # byte 14: ACK byte (0x80 | subcmd_id for ack, 0x90 for info) + subcmd id
            reply[14:14+len(include_subcmd_reply)] = include_subcmd_reply[:(64-14)]
            return bytes(reply)

        # IMU data (3 frames * 12 bytes) at offset 14? for 0x30 report:
        # offset 13 is vibrator, 14..49 IMU data (6 samples). fill with zeros.
        # bytes 14-49: IMU data (neutral)
        # leave as zeros (no motion) - acceptable for basic input

        return bytes(buf[:49])  # 0x30 report is 48 bytes payload + 0xA1

    def make_simple_input_report(self) -> bytes:
        # 0x3F simplified input report (for early init) - not always needed
        with self.state_lock:
            st = self.state
        buf = bytearray(16)
        buf[0] = 0xA1
        buf[1] = 0x3F
        buf[2] = st.buttons_r
        buf[3] = st.buttons_shared
        buf[4] = st.buttons_l
        buf[5] = HAT.get((0,0), 0x08)  # hat
        buf[6:10] = pack_stick(st.lx, st.ly)[:4] # not correct for 0x3F but unused
        return bytes(buf)

    def handle_subcommand(self, subcmd_id: int, data: bytes) -> bytes:
        """Build subcommand reply payload (starting at report byte 14)."""
        # ACK format: byte14 = 0x80 | (is_info? something) ; actually:
        # reply byte 14: ack type (0x80 = standard ack, 0x90 = SPI read etc) 
        # byte 15: subcommand id echoed
        ack = 0x80
        payload = b''

        if subcmd_id == 0x01:  # Manual BT pairing
            ack = 0x81
            payload = bytes([0x01, 0x00])  # trigger pairing
            log("Subcmd: manual pairing")

        elif subcmd_id == 0x02:  # Request device info
            ack = 0x82
            # 12 bytes device info
            mac = mac_bytes_reversed(self.adapter_mac)
            info = bytearray(12)
            info[0:2] = struct.pack('<H', 0x0003)  # firmware version (low/high)
            info[2] = 0x03  # type: Pro Controller
            info[3] = 0x02  # unknown
            info[4:10] = mac
            info[10] = 0x01  # unknown
            info[11] = 0x02  # colors in SPI
            payload = bytes(info)
            log("Subcmd: device info")

        elif subcmd_id == 0x03:  # Set input report mode
            mode = data[0] if data else 0x30
            self.input_report_mode = mode
            log(f"Subcmd: set input report mode -> 0x{mode:02X}")

        elif subcmd_id == 0x04:  # Trigger buttons elapsed time
            # return 7x u16 little endian (ms) for L,R,ZL,ZR,SL,SR,Home
            payload = bytes(14)

        elif subcmd_id == 0x06:  # Set HCI state (disconnect/page/pair/turn off)
            arg = data[0] if data else 0
            log(f"Subcmd: set HCI state {arg}")

        elif subcmd_id == 0x07:  # Reset pairing info
            log("Subcmd: reset pairing info")

        elif subcmd_id == 0x08:  # Set shipment low power state
            log("Subcmd: shipment low power")

        elif subcmd_id == 0x10:  # SPI flash read
            addr = struct.unpack('<I', bytes(data[0:4]))[0] if len(data) >= 4 else 0
            size = data[4] if len(data) >= 5 else 0
            size = min(size, 0x1D)  # max payload
            ack = 0x90
            spi_data = self.spi_flash[addr:addr+size] if addr + size <= len(self.spi_flash) else bytes(size)
            payload = bytes(data[0:5]) + bytes(spi_data)
            # don't spam log for every SPI read
            if addr in (0x6000, 0x6010, 0x6020, 0x603D, 0x6050, 0x6080, 0x8010):
                log(f"Subcmd: SPI read addr=0x{addr:05X} size={size}")

        elif subcmd_id == 0x11:  # SPI flash write
            addr = struct.unpack('<I', bytes(data[0:4]))[0] if len(data) >= 4 else 0
            size = data[4] if len(data) >= 5 else 0
            wdata = bytes(data[5:5+size])
            if addr + size <= len(self.spi_flash):
                self.spi_flash[addr:addr+size] = wdata
            ack = 0x80
            payload = bytes([0x00, 0x00, 0x00, 0x00, 0x00])  # status

        elif subcmd_id == 0x12:  # SPI sector erase
            log("Subcmd: SPI sector erase")

        elif subcmd_id == 0x20:  # Reset MCU
            log("Subcmd: reset MCU")

        elif subcmd_id == 0x21:  # Set MCU config
            log("Subcmd: set MCU config")

        elif subcmd_id == 0x22:  # Set MCU state
            arg = data[0] if data else 0
            log(f"Subcmd: set MCU state {arg}")

        elif subcmd_id == 0x30:  # Set player lights
            led = data[0] if data else 0
            self.player_led = led
            log(f"Subcmd: set player lights 0x{led:02X}")

        elif subcmd_id == 0x31:  # Get player lights
            payload = bytes([self.player_led])

        elif subcmd_id == 0x38:  # Set HOME light
            pass

        elif subcmd_id == 0x40:  # Enable IMU (6-axis)
            self.imu_enabled = bool(data[0]) if data else True
            log(f"Subcmd: IMU enable={self.imu_enabled}")

        elif subcmd_id == 0x41:  # Set IMU sensitivity
            log("Subcmd: set IMU sensitivity")

        elif subcmd_id == 0x42:  # Write IMU registers
            log("Subcmd: write IMU registers")

        elif subcmd_id == 0x43:  # Read IMU registers
            ack = 0xC0
            payload = bytes(data[:3]) + bytes(max(0, (data[2] if len(data) > 2 else 0)))

        elif subcmd_id == 0x48:  # Enable vibration
            self.rumble_enabled = bool(data[0]) if data else True
            log(f"Subcmd: rumble enable={self.rumble_enabled}")

        elif subcmd_id == 0x50:  # Get voltage
            ack = 0xD0
            # 3 bytes: voltage (u16le) + something
            payload = struct.pack('<H', 0x05D0) + bytes([0x00])  # ~1.5V? nominal

        else:
            log(f"Subcmd: unknown 0x{subcmd_id:02X} data={data[:8].hex()}")

        # Build reply payload: [ack, subcmd_id, ...payload]
        return bytes([ack, subcmd_id]) + payload

    def handle_hid_output(self, report: bytes) -> None:
        if not report:
            return
        # Reports may come as [report_id, ...] or with A2 prefix
        if report[0] == 0xA2:
            report = report[1:]
        if len(report) < 2:
            return
        rid = report[0]

        if rid == 0x01:  # Rumble + subcommand
            # [0x01, timer, rumble_l(4), rumble_r(4), subcmd_id, subcmd_data...]
            if len(report) < 11:
                return
            # timer = report[1]
            # rumble data report[2:10]
            subcmd_id = report[10]
            subcmd_data = report[11:]
            reply = self.handle_subcommand(subcmd_id, subcmd_data)
            self.subcmd_reply_queue.append(reply)

        elif rid == 0x10:  # Rumble only (some modes)
            pass

        elif rid == 0x11:  # Rumble + NFC/IR (not supported, but ack subcommand if present)
            if len(report) >= 11:
                subcmd_id = report[10]
                subcmd_data = report[11:]
                reply = self.handle_subcommand(subcmd_id, subcmd_data)
                self.subcmd_reply_queue.append(reply)

        elif rid == 0x12:  # unknown
            pass

        elif rid == 0x80:  # NFC/IR output
            pass

        else:
            # Might be a raw request without 0xA2
            if rid in (0x01, 0x10, 0x11):
                pass
            else:
                # try to log uncommon
                pass

    def process_ctrl(self) -> None:
        if not self.ctrl:
            return
        try:
            data = self.ctrl.recv(1024)
        except BlockingIOError:
            return
        except OSError:
            self.close_connections()
            return
        if not data:
            self.close_connections()
            return
        # Control channel carries SET_REPORT/GET_REPORT style HID control messages.
        # For emulation we mainly need to respond to GET_REPORT requests.
        # Common: 0xA1/0xA2 prefixed HIDP transactions.
        # Minimal handling: if it's a GET_REPORT request for report 0x81/0x01 etc, reply.
        if len(data) >= 2:
            # Some stacks send HIDP control transactions: [type, param, ...]
            # We keep it simple and also feed to output handler.
            self.handle_hid_output(data)

    def process_it(self) -> None:
        if not self.it:
            return
        try:
            data = self.it.recv(1024)
        except BlockingIOError:
            return
        except OSError:
            self.close_connections()
            return
        if not data:
            self.close_connections()
            return
        self.handle_hid_output(data)

    def tick(self) -> None:
        """Send one input report if connected."""
        if not self.connected():
            return
        reply = None
        if self.subcmd_reply_queue:
            reply = self.subcmd_reply_queue.pop(0)
        report = self.make_input_report(include_subcmd_reply=reply)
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
    dpad: int = 8  # 0-7 directions, 8 neutral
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
        self.running = True

    def find_device(self) -> Optional[str]:
        if self.device_path and os.path.exists(self.device_path):
            return self.device_path
        for path in sorted(glob.glob('/dev/hidraw*')):
            try:
                fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
                info = bytearray(8)
                fcntl.ioctl(fd, HIDIOCGRAWINFO, info)
                _bustype, vid, pid = struct.unpack('ihh', info)
                name_buf = bytearray(256)
                try:
                    fcntl.ioctl(fd, HIDIOCGRAWNAME_256, name_buf)
                except Exception:
                    pass
                name = name_buf.split(b'\x00', 1)[0].decode('utf-8', errors='ignore')
                os.close(fd)
                if vid == DS4_VID and pid in DS4_PIDS:
                    log(f"Found DS4: {path} ({name}, vid=0x{vid:04X} pid=0x{pid:04X})")
                    return path
            except Exception:
                continue
        return None

    def open(self) -> bool:
        path = self.find_device()
        if not path:
            return False
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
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
        # DS4 USB report: id 0x01, then payload
        if len(data) < 10:
            return
        rep = data
        if rep[0] == 0x01:
            rep = rep[1:]
        elif rep[0] != 0x01 and len(data) == 64:
            # some stacks
            pass
        if len(rep) < 9:
            return
        lx = rep[0]
        ly = rep[1]
        rx = rep[2]
        ry = rep[3]
        b0 = rep[4]
        b1 = rep[5]
        b2 = rep[6]
        l2 = rep[7]
        r2 = rep[8]

        dpad = b0 & 0x0F
        square = bool(b0 & 0x10)
        cross = bool(b0 & 0x20)
        circle = bool(b0 & 0x40)
        triangle = bool(b0 & 0x80)

        l1 = bool(b1 & 0x01)
        r1 = bool(b1 & 0x02)
        l2_btn = bool(b1 & 0x04)
        r2_btn = bool(b1 & 0x08)
        share = bool(b1 & 0x10)
        options = bool(b1 & 0x20)
        l3 = bool(b1 & 0x40)
        r3 = bool(b1 & 0x80)

        ps = bool(b2 & 0x01)
        tpad = bool(b2 & 0x02)

        with self.lock:
            s = self.state
            s.connected = True
            s.lx, s.ly, s.rx, s.ry = lx, ly, rx, ry
            s.l2, s.r2 = l2, r2
            s.dpad = dpad
            s.square, s.cross, s.circle, s.triangle = square, cross, circle, triangle
            s.l1, s.r1, s.l2_btn, s.r2_btn = l1, r1, l2_btn, r2_btn
            s.share, s.options, s.l3, s.r3 = share, options, l3, r3
            s.ps, s.tpad = ps, tpad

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

    def fileno(self) -> Optional[int]:
        return self.fd

# -----------------------------
# Mapping DS4 -> Switch Pro Controller
# -----------------------------

def ds4_dpad_to_hat(dpad: int) -> int:
    # DS4: 0=N,1=NE,2=E,3=SE,4=S,5=SW,6=W,7=NW,8=neutral
    mapping = {
        0: 0x00, 1: 0x01, 2: 0x02, 3: 0x03,
        4: 0x04, 5: 0x05, 6: 0x06, 7: 0x07,
        8: 0x08,
    }
    return mapping.get(dpad, 0x08)


def apply_mapping(ds4: DS4State, sw: ControllerState) -> None:
    # Default 1:1 mapping
    # DS4 Cross -> Switch B (bottom), Circle -> A (right), Square -> Y (left), Triangle -> X (top)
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
    # R2 as digital ZR (and also analog exists on DS4; Switch Pro is digital)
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

    # Dpad as hat/buttons. Switch expects hat for dpad in 0x30 report; we also set bits for safety.
    hat = ds4_dpad_to_hat(ds4.dpad)
    sw.hat = hat
    if hat in (0x07, 0x00, 0x01):  # up
        sw.buttons_l |= SW_UP
    if hat in (0x01, 0x02, 0x03):  # right
        sw.buttons_l |= SW_RIGHT
    if hat in (0x03, 0x04, 0x05):  # down
        sw.buttons_l |= SW_DOWN
    if hat in (0x05, 0x06, 0x07):  # left
        sw.buttons_l |= SW_LEFT

    if ds4.l1:
        sw.buttons_l |= SW_L
    if ds4.l2_btn or ds4.l2 > 200:
        sw.buttons_l |= SW_ZL

    # Sticks: DS4 0..255 center ~128, Switch 0..4095 center 0x800
    sw.lx = axis_ds_to_sw(ds4.lx)
    sw.ly = axis_ds_to_sw_inv(ds4.ly)  # invert Y
    sw.rx = axis_ds_to_sw(ds4.rx)
    sw.ry = axis_ds_to_sw_inv(ds4.ry)


# -----------------------------
# Main loop
# -----------------------------

class Bridge:
    def __init__(self, ds4_path: Optional[str] = None):
        self.ds4 = DS4Reader(ds4_path)
        self.emu: Optional[SwitchProEmulator] = None
        self.adapter_mac = get_adapter_mac()
        self.ctrl_server: Optional[socket.socket] = None
        self.it_server: Optional[socket.socket] = None
        self.running = True
        self._orig_adapter = {}

    def stop(self, *_):
        self.running = False

    def setup(self) -> None:
        if os.geteuid() != 0:
            die("This prototype needs root to bind Bluetooth L2CAP PSMs. Run with: sudo python3 src/ds4_to_switch.py")

        self._orig_adapter = setup_adapter(self.adapter_mac)
        self.adapter_mac = get_adapter_mac()
        init_spi_rom(self.adapter_mac)
        register_sdp_record()

        # Bind L2CAP servers
        log("Opening L2CAP HID servers (PSM 17 control, PSM 19 interrupt)...")
        self.ctrl_server = make_l2cap_listen(self.adapter_mac, PSM_HID_CONTROL)
        self.it_server = make_l2cap_listen(self.adapter_mac, PSM_HID_INTERRUPT)
        log("L2CAP servers listening.")
        log("")
        log("=== READY ===")
        log("On your Nintendo Switch 1: go to 'Controllers' -> 'Change Grip/Order'.")
        log("The Switch should discover this machine as 'Pro Controller'.")
        log("Connect a DualShock 4 over USB. Press Ctrl+C to quit.")
        log("")

    def cleanup(self) -> None:
        log("Cleaning up...")
        try:
            if self.ctrl_server:
                self.ctrl_server.close()
        except Exception:
            pass
        try:
            if self.it_server:
                self.it_server.close()
        except Exception:
            pass
        if self.emu:
            self.emu.close_connections()
        self.ds4.close()
        restore_adapter(self._orig_adapter)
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
                log(f"Switch connected HID Control (PSM 17) from {addr}")
        if self.it_server and self.emu.it is None:
            res = accept_l2cap(self.it_server)
            if res:
                conn, addr = res
                self.emu.it = conn
                self.emu.it_addr = addr
                log(f"Switch connected HID Interrupt (PSM 19) from {addr}")
                log("Switch link established (both channels). Sending input reports...")

    def ensure_ds4(self) -> None:
        if self.ds4.fd is None:
            if self.ds4.open():
                pass

    def loop(self) -> None:
        self.emu = SwitchProEmulator(self.adapter_mac)
        last_ds4_try = 0.0
        last_status = 0.0

        while self.running:
            now = time.time()

            # Accept BT connections
            self.accept_connections()

            # Reconnect DS4 periodically
            if self.ds4.fd is None and (now - last_ds4_try) > 2.0:
                last_ds4_try = now
                self.ensure_ds4()

            # Read DS4 input (drain all pending reports)
            if self.ds4.fd is not None:
                # read a few times to drain
                for _ in range(4):
                    if not self.ds4.read_once():
                        break

            # Map DS4 -> Switch state
            with self.ds4.lock:
                ds4s = DS4State(**self.ds4.state.__dict__)
            with self.emu.state_lock:
                apply_mapping(ds4s, self.emu.state)

            # Process incoming HID control/interrupt messages
            if self.emu.ctrl:
                self.emu.process_ctrl()
            if self.emu.it:
                self.emu.process_it()

            # Send report at ~60Hz
            self.emu.tick()

            # Status line occasionally
            if now - last_status > 5.0:
                last_status = now
                swc = "yes" if self.emu.connected() else "no"
                ds4c = "yes" if (self.ds4.fd is not None) else "no"
                log(f"status: switch_connected={swc} ds4_connected={ds4c} packets={self.emu.packet_count}")

            # 60Hz tick
            time.sleep(1.0 / 120.0)  # 120Hz loop, but reports sent each tick; cheap

    def run(self) -> None:
        self.setup()
        try:
            self.loop()
        except KeyboardInterrupt:
            log("Interrupted.")
        finally:
            self.cleanup()


def main() -> None:
    parser = argparse.ArgumentParser(description="DS4 -> Switch Pro Controller (Linux terminal prototype)")
    parser.add_argument('--ds4', help='Path to DS4 hidraw device (auto-detect if omitted)', default=None)
    args = parser.parse_args()

    bridge = Bridge(ds4_path=args.ds4)
    signal.signal(signal.SIGINT, bridge.stop)
    signal.signal(signal.SIGTERM, bridge.stop)
    bridge.run()


if __name__ == '__main__':
    main()
