# ShengTabletSwitch

Standalone native Windows 11 ARM64 companion tool for `NanosicKeyboard` (`v2.6.4.0+`) on Xiaomi Pad 6S Pro (`sheng`).

## Features

1. **Free Tablet Mode ↔ Desktop Mode Toggle (Zero Driver Changes)**:
   - Drives Microsoft's official `PNP0C60` (`GUID_GPIOBUTTONS_LAPTOPSLATE_INTERFACE`) exposed by `NanosicKeyboard` (`NANO8030\SLATE\0`) and `msgpiowin32.sys`.
   - Supports three posture policies:
     - **Auto (Follow Hardware)**: follows POGO magnetic keyboard attach/fold state.
     - **Lock Desktop Mode**: enforces `ConvertibleSlateMode = 1` across wake/plug events.
     - **Lock Tablet Mode**: enforces `ConvertibleSlateMode = 0`.
2. **Fixes Windows 11 Stretched Desktop Icon Spacing Bug (`-1800` → `-1128`)**:
   - Windows 11 Tablet/Slate posture can stretch `HKCU\Control Panel\Desktop\WindowMetrics\IconSpacing` & `IconVerticalSpacing` from `-1128` (`75 px` @ 96 DPI / `150 px` @ 200% DPI) to `-1800` (`240 px` @ 200% DPI) and fail to restore them when returning to Desktop mode.
   - Purely event-driven (`WM_SETTINGCHANGE` / `WM_DISPLAYCHANGE` / `WM_DPICHANGED` / `WM_POWERBROADCAST`, 0% idle CPU): automatically restores `-1128` and refreshes the live desktop `SysListView32` via `SPI_SETICONMETRICS` + `LVM_SETICONSPACING` without restarting `explorer.exe`.
3. **One-Click Desktop Shortcut & Tray UI (Zero UAC Prompts)**:
   - `Install-TabletSwitch.ps1` registers a highest-privilege `AtLogOn` Scheduled Task (`AllowStartIfOnBatteries`) and places a **Desktop shortcut** (`平板模式切换.lnk`) directly on the user's Desktop (or Public Desktop with `-AllUsers` for unattended OS installs).
   - Non-elevated shortcut clicks (`--toggle`) forward via `ChangeWindowMessageFilterEx` to the elevated tray instance with zero UAC prompt.
   - Left-click tray icon toggles Desktop ↔ Tablet; right-click opens the full Chinese menu (mode lock, instant icon fix, auto-fix toggle, tablet taskbar sync, autostart toggle).

## Building (macOS / Linux with llvm-mingw)

```bash
bash tools/tablet-switch/build.sh
```

## Installing on Windows 11 ARM64

```powershell
# Current user Desktop shortcut + zero-UAC autostart
powershell -ExecutionPolicy Bypass -File .\Install-TabletSwitch.ps1

# All users (Public Desktop shortcut, ideal for unattended WinSheng images)
powershell -ExecutionPolicy Bypass -File .\Install-TabletSwitch.ps1 -AllUsers
```

## CLI Flags

- `--toggle` — Toggle Desktop ↔ Tablet mode
- `--desktop` — Lock Desktop mode (`ConvertibleSlateMode = 1`)
- `--tablet` — Lock Tablet mode (`ConvertibleSlateMode = 0`)
- `--auto` — Return to hardware-driven Auto mode
- `--fix-icons` — Immediately repair desktop icon spacing to `-1128`
- `--silent` — Suppress startup balloon notification (used by `AtLogOn` task)
