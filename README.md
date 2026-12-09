# NanosicKeyboard

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

Nanosic WN8030 POGO magnetic keyboard, precision touchpad, and backlight KMDF/HID driver (`NanosicKeyboard.inf`, v2.5.3.0) for Windows 11 ARM64 on Xiaomi Pad 6S Pro (`sheng`).

## Contents

- **WN8030 HID & Touchpad Driver** (`src/NanosicKeyboard.c`, `src/Wn8030.c`, `src/GeniI2c.c`, `src/QcomRpmh.c`, `src/TouchBoard.h`):
  - GENI I2C transport, RPMh rail control, keyboard/touchpad/backlight HID collections
  - GSIV 240 ISR stray-IRQ defense and wedged `1/1/0` GIC-600 self-heal on `DISP_OFF` (25 ms confirm window)
- **Qualcomm TEE Device Authentication** (`src/QcomDevAuth.c`, `src/QcomTeeWire.h`):
  - Automatic POGO keyboard authentication with stale-session retry
- **Companion Tablet Mode Switcher & Icon Bug Fixer** (`tools/tablet-switch/`):
  - Standalone ARM64 Win32 tray/shortcut utility (`ShengTabletSwitch.exe`) to freely toggle Desktop/Tablet/Auto posture via `PNP0C60` and auto-fix Windows 11's stretched desktop icon spacing bug (`-1800` → `-1128`)
  - `Install-TabletSwitch.ps1` places the one-click shortcut directly on the user's Desktop (or Public Desktop with `-AllUsers`) with zero-UAC logon autostart

Part of [`SharkyWoA/SharkyWoA-sheng`](https://github.com/SharkyWoA/SharkyWoA-sheng).

## License

This project is free software: you can redistribute it and/or modify it under the terms of the **GNU Affero General Public License** as published by the Free Software Foundation, either **version 3** of the License, or (at your option) any later version (`AGPL-3.0-or-later`).

This program is distributed in the hope that it will be useful, but **WITHOUT ANY WARRANTY**; without even the implied warranty of **MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE**. See the [LICENSE](LICENSE) file for the full GNU Affero General Public License v3.0 text.
