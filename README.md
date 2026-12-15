# DualSwitch (prototype)

Linux terminal prototype that bridges a **DualShock 4 (USB)** to a **Nintendo Switch Pro Controller (Bluetooth)** so it can be used on a **Nintendo Switch 1 (OG)**.

> Status: early terminal prototype (Stage 1/2). No GUI, no remapping yet. Default mapping only.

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
