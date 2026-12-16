# DualSwitch (prototype)

Linux terminal prototypes for using a **DualShock 4 (PS4) controller** on other consoles.

## Versions

| Version | Script | Target |
|---|---|---|
| DS4 -> Switch Pro (Bluetooth) | `src/ds4_to_switch.py` | Nintendo Switch 1 (OG) |
| DS4 -> DualSense / PS5 (Bluetooth) | `src/ds4_to_ps5.py` | PlayStation 5 / PC |
| DS4 -> Xbox 360 (virtual controller, PC) | `src/ds4_to_xbox.py` | Linux PC via `uinput` |
| DS4 -> DualSense (USB gadget, legacy) | `src/ds4_to_ps5_usb_gadget.py` | OTG/UDC hardware only |

> Status: early terminal prototypes. No GUI, no remapping yet. Default mapping only.

---

## Bluetooth safety / repair

The two Bluetooth bridges temporarily take over the system Bluetooth adapter. They save its alias/name/class and power/pairable settings before changing them, and restore them on normal exit, `Ctrl+C`/`SIGTERM`, and Python `atexit` cleanup (including most uncaught exceptions). They also unmask/start `bluetooth.service` and kill any leftover isolated `bluetoothd` from an interrupted run.

After a hard kill (for example `SIGKILL` or a terminal being closed), clean up manually:

```bash
sudo python3 src/ds4_to_switch.py --restore
sudo python3 src/ds4_to_ps5.py --restore
```

`--restore` only repairs Bluetooth state and exits; it does not start a bridge. Verify with:

```bash
systemctl is-active bluetooth
bluetoothctl show
```

---

## DS4 -> Switch Pro Controller (Bluetooth)

Bridges a **DualShock 4 (USB)** to a **Nintendo Switch Pro Controller (Bluetooth)** so it can be used on a **Nintendo Switch 1 (OG)**.

## What it does

- Reads DualShock 4 input over USB (`hidraw`).
- Emulates a Nintendo Switch Pro Controller over Bluetooth Classic (BlueZ L2CAP HID PSM 17/19).
- Sends Switch Pro Controller input reports at ~60Hz.

## Requirements

- Linux with BlueZ running (`bluetoothd`)
- A Bluetooth adapter that supports **BR/EDR (Bluetooth Classic)** (not BLE-only)
- Python 3 (uses system `dbus`/`gi` available on most distros; the script itself only needs stdlib)
- Root (for binding L2CAP PSM 17/19)
- A DualShock 4 connected via USB
- A Nintendo Switch 1

## Run

```bash
sudo python3 src/ds4_to_switch.py
```

Then on the Switch 1:

1. Open **Controllers** -> **Change Grip/Order**.
2. Wait for the device to appear as a Pro Controller and connect.
3. Once connected, the DS4 inputs are forwarded (default mapping).

Press `Ctrl+C` to quit (the script restores adapter settings).

### Options

```bash
sudo python3 src/ds4_to_switch.py --ds4 /dev/hidrawX
sudo python3 src/ds4_to_switch.py --restore   # repair Bluetooth state and exit
```

## Default mapping (DS4 -> Switch)

- Cross -> B, Circle -> A, Square -> Y, Triangle -> X
- L1/R1 -> L/R, L2/R2 -> ZL/ZR
- Share -> Minus, Options -> Plus
- L3/R3 -> L Stick / R Stick
- PS -> Home, Touchpad button -> Capture
- D-pad / sticks -> D-pad / sticks (Y axis inverted to match Switch convention)

## Notes / troubleshooting

- This is a **prototype**. Pairing/handshake behavior can vary by Bluetooth adapter and BlueZ version.
- If pairing fails, try removing old pairings on both sides, restart Bluetooth (`sudo systemctl restart bluetooth`), and run again.
- If the Switch won't discover it: make sure no other device is monopolizing the adapter and that the adapter supports Bluetooth Classic.
- `sdptool` is used to register the HID SDP record. On some distros sdptool is deprecated; if fresh pairing fails, enable BlueZ SDP compat or test with a previously paired Switch.
- The script configures the adapter name/class to look like a Pro Controller while running and restores them on exit.

## Next steps

- Confirm stable handshake/pairing on real hardware (Stage 1 gate)
- Rumble + IMU support
- Remapping / GUI (Tauri + SVG) per project plan

---

## DS4 -> DualSense / PS5 (Bluetooth, laptop)

Bridges a **DualShock 4 (USB, plugged into your Linux laptop)** to a **DualSense (PS5) controller over Bluetooth**. The laptop advertises itself as a Sony "Wireless Controller" (DualSense), the PS5 pairs to it like a normal controller, then DS4 inputs are forwarded.

### Requirements

- Linux laptop with BlueZ (`bluetoothd`) and a Bluetooth adapter that supports **BR/EDR (Bluetooth Classic)**
- Python 3 (stdlib only; uses system BlueZ/D-Bus)
- Root (for L2CAP PSM 17/19)
- A DualShock 4 connected via USB to the laptop
- **For PS5 game compatibility:** an auth-capable DualSense connected via USB as an auth donor. It is **auto-detected**; `--donor` only pins a specific hidraw path. PS5 requires a proprietary auth handshake (feature reports 0xF1/0xF2/0xF3); the script proxies these to the donor DualSense.

### Run

```bash
sudo python3 src/ds4_to_ps5.py
```

The DualSense donor is auto-detected, and the PS5 MAC is remembered after the first pairing.

Options:

```bash
sudo python3 src/ds4_to_ps5.py --ds4 /dev/hidraw2
sudo python3 src/ds4_to_ps5.py --donor /dev/hidraw3                 # pin a specific donor
sudo python3 src/ds4_to_ps5.py --reconnect-mac AA:BB:CC:DD:EE:FF   # override the saved PS5/host
sudo python3 src/ds4_to_ps5.py --restore                           # repair Bluetooth state and exit
```

### How to use

1. Plug an **auth-capable DualSense** into the laptop via USB. It is auto-detected as the donor and may also be plugged in after the script is running.
2. Plug the **DualShock 4** into the laptop via USB.
3. Run the script (see above).
4. **First time only:** on PS5, go to **Settings -> Accessories -> General -> Bluetooth Accessories** and select **"Wireless Controller"**.
5. Later runs reconnect automatically to the saved PS5 MAC.
6. Play — DS4 buttons/sticks/triggers are forwarded as DualSense. The donor only answers auth reports, so its stick drift does not affect gameplay.

### Default mapping (DS4 -> DualSense)

- Sticks / triggers -> same sticks / triggers (1:1)
- Cross / Circle / Square / Triangle -> Cross / Circle / Square / Triangle
- L1/R1/L2/R2/L3/R3 -> L1/R1/L2/R2/L3/R3
- Share -> Create, Options -> Options
- PS -> PS, Touchpad button -> Touchpad button
- D-pad -> D-pad

### Notes / limitations

- **PS5 auth is proprietary.** Without an auth-capable donor, the PS5 will likely pair but refuse full game input. With a donor, the script proxies auth/feature reports through it. Input always comes from the DS4, not the donor.
- The bridge does **not** reuse the DualSense’s existing Bluetooth bond; the laptop pairs/reconnects as its own DualSense profile. The saved PS5 MAC only makes later reconnects automatic.
- **Rumble:** best-effort forwarding from PS5 output reports to DS4 rumble motors (pragmatic; may vary by game/report mode). Adaptive triggers/IMU/touch passthrough are not implemented.
- **Bluetooth Classic required.** BLE-only adapters won't work.
- This is a prototype. If pairing is flaky, remove old pairings, restart bluetooth, and retry.
- The old USB-gadget experiment is kept as `src/ds4_to_ps5_usb_gadget.py` (only for OTG/UDC hardware).

---

## DS4 -> Xbox 360 controller (Linux PC)

Creates a virtual **Microsoft X-Box 360 pad** on the PC with Linux `uinput`. No Bluetooth is involved.

### Requirements

- Linux PC with `/dev/uinput` access (run with `sudo` if unsure)
- `python3-evdev` (`evdev.UInput`)
- A DualShock 4 connected via USB

### Run

```bash
sudo python3 src/ds4_to_xbox.py
sudo python3 src/ds4_to_xbox.py --ds4 /dev/hidrawX
```

Press `Ctrl+C` to quit; the script closes the virtual device and the DS4 hidraw file.

### Default mapping (DS4 -> Xbox 360)

- Cross / Circle / Square / Triangle -> A / B / X / Y (`BTN_SOUTH` / `BTN_EAST` / `BTN_WEST` / `BTN_NORTH`)
- L1/R1 -> shoulders, L2/R2 -> analog triggers, L3/R3 -> stick buttons
- Share / Options / PS -> Back / Start / Guide
- Sticks, triggers, and D-pad -> matching Xbox axes/hat

### Notes

- The device is presented via `evdev`/`uinput` as `Microsoft X-Box 360 pad`; games and Steam that accept evdev gamepads should pick it up.
- Rumble is not forwarded in this variant.
