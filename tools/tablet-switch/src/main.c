/*
 * ShengTabletSwitch - Standalone Windows 11 ARM64 Tablet Mode Switcher &
 * Desktop Icon Spacing Bug Fixer for Xiaomi Pad 6S Pro (SM8550 sheng).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#define WIN32_LEAN_AND_MEAN
#define _WIN32_WINNT 0x0A00

#include <windows.h>
#include <shellapi.h>
#include <shlobj.h>
#include <setupapi.h>
#include <cfgmgr32.h>
#include <commctrl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <wchar.h>

#include "tablet_switch_logic.h"

#ifndef SM_CONVERTIBLESLATEMODE
#define SM_CONVERTIBLESLATEMODE 0x2003
#endif
#ifndef MSGFLT_ALLOW
#define MSGFLT_ALLOW 1
#endif
#ifndef DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2
#define DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2 ((DPI_AWARENESS_CONTEXT)-4)
#endif

static const GUID kGuidLaptopSlateInterface = {
    0x317fc439, 0x3f77, 0x41c8,
    { 0xb0, 0x9e, 0x08, 0xad, 0x63, 0x27, 0x2a, 0xa3 }
};

#define APP_CLASS_NAME        L"ShengTabletSwitchWindowClass"
#define APP_MUTEX_NAME        L"Local\\ShengTabletSwitch_SingleInstance_v1"
#define APP_REG_KEY           L"Software\\ShengTabletSwitch"
#define APP_TASK_NAME         L"ShengTabletSwitch"

#define WM_TRAYICON           (WM_APP + 1)
#define WM_APP_REMOTE_CMD     (WM_APP + 2)

#define CMD_TOGGLE            1
#define CMD_SET_AUTO          2
#define CMD_SET_DESKTOP       3
#define CMD_SET_TABLET        4
#define CMD_FIX_ICONS         5
#define CMD_EXIT              6

#define IDM_STATUS            1000
#define IDM_MODE_AUTO         1001
#define IDM_MODE_DESKTOP      1002
#define IDM_MODE_TABLET       1003
#define IDM_FIX_ICONS         1004
#define IDM_AUTO_FIX_ICONS    1005
#define IDM_TABLET_TASKBAR    1006
#define IDM_AUTOSTART         1007
#define IDM_RESTART_EXPLORER  1008
#define IDM_EXIT              1009

#define TIMER_POSTURE_CHECK   1
#define TIMER_ICON_FIX        2
#define TIMER_ICON_FOLLOWUP   3

static HWND               g_hwnd = NULL;
static HICON              g_trayIcon = NULL;
static UINT               g_wmTaskbarCreated = 0;
static TS_POSTURE_POLICY  g_policy = TS_POLICY_AUTO;
static BOOL               g_autoFixIcons = TRUE;
static BOOL               g_tabletTaskbar = FALSE;
static TS_TOGGLE_GUARD    g_guard = { -1, 0ULL };
static ULONGLONG          g_lastIconFixTick = 0ULL;

static int ReadConvertibleSlateMode(void)
{
    HKEY hKey = NULL;
    DWORD val = 0, sz = sizeof(val), type = 0;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE,
                      L"SYSTEM\\CurrentControlSet\\Control\\PriorityControl",
                      0, KEY_READ, &hKey) == ERROR_SUCCESS) {
        LONG rc = RegQueryValueExW(hKey, L"ConvertibleSlateMode", NULL, &type, (LPBYTE)&val, &sz);
        RegCloseKey(hKey);
        if (rc == ERROR_SUCCESS && type == REG_DWORD && (val == 0 || val == 1)) {
            return (int)val;
        }
    }
    return GetSystemMetrics(SM_CONVERTIBLESLATEMODE) ? 1 : 0;
}

static void EnsureConvertibilityEnabled(void)
{
    HKEY hKey = NULL;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE,
                      L"SYSTEM\\CurrentControlSet\\Control\\PriorityControl",
                      0, KEY_READ | KEY_WRITE, &hKey) == ERROR_SUCCESS) {
        DWORD val = 0, sz = sizeof(val), type = 0;
        if (RegQueryValueExW(hKey, L"ConvertibilityEnabled", NULL, &type, (LPBYTE)&val, &sz) != ERROR_SUCCESS ||
            val != 1) {
            DWORD one = 1;
            RegSetValueExW(hKey, L"ConvertibilityEnabled", 0, REG_DWORD, (const BYTE *)&one, sizeof(one));
        }
        RegCloseKey(hKey);
    }
}

static BOOL IsMagneticKeyboardAttached(void)
{
    DEVINST devInst = 0;
    CONFIGRET cr = CM_Locate_DevNodeW(&devInst, (DEVINSTID_W)L"NANO8030\\HIDKBD\\0", CM_LOCATE_DEVNODE_NORMAL);
    if (cr != CR_SUCCESS) {
        return FALSE;
    }
    ULONG status = 0, problem = 0;
    if (CM_Get_DevNode_Status(&status, &problem, devInst, 0) != CR_SUCCESS) {
        return FALSE;
    }
    return ((status & DN_STARTED) != 0 && problem == 0) ? TRUE : FALSE;
}

static BOOL SendPnp0c60Toggle(void)
{
    GUID guid = kGuidLaptopSlateInterface;
    HDEVINFO hSet = SetupDiGetClassDevsW(&guid, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (hSet == INVALID_HANDLE_VALUE) {
        return FALSE;
    }

    BOOL ok = FALSE;
    SP_DEVICE_INTERFACE_DATA did;
    ZeroMemory(&did, sizeof(did));
    did.cbSize = sizeof(did);

    if (SetupDiEnumDeviceInterfaces(hSet, NULL, &guid, 0, &did)) {
        DWORD req = 0;
        SetupDiGetDeviceInterfaceDetailW(hSet, &did, NULL, 0, &req, NULL);
        if (req > 0) {
            PSP_DEVICE_INTERFACE_DETAIL_DATA_W detail =
                (PSP_DEVICE_INTERFACE_DETAIL_DATA_W)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req);
            if (detail) {
                detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
                if (SetupDiGetDeviceInterfaceDetailW(hSet, &did, detail, req, &req, NULL)) {
                    HANDLE h = CreateFileW(detail->DevicePath, GENERIC_WRITE,
                                           FILE_SHARE_READ | FILE_SHARE_WRITE,
                                           NULL, OPEN_EXISTING, 0, NULL);
                    if (h != INVALID_HANDLE_VALUE) {
                        uint8_t b = 0;
                        DWORD written = 0;
                        if (WriteFile(h, &b, sizeof(b), &written, NULL) && written == sizeof(b)) {
                            ok = TRUE;
                        }
                        CloseHandle(h);
                    }
                }
                HeapFree(GetProcessHeap(), 0, detail);
            }
        }
    }

    SetupDiDestroyDeviceInfoList(hSet);
    return ok;
}

static BOOL SetSystemSlateMode(int desiredSlate, BOOL forceNow)
{
    if (desiredSlate != 0 && desiredSlate != 1) {
        return FALSE;
    }
    EnsureConvertibilityEnabled();

    uint64_t now = (uint64_t)GetTickCount64();
    int cur = ReadConvertibleSlateMode();
    if (!ts_should_send_toggle(&g_guard, cur, desiredSlate, forceNow ? 1 : 0, now)) {
        return TRUE;
    }
    if (!SendPnp0c60Toggle()) {
        return FALSE;
    }
    ts_guard_on_toggle_sent(&g_guard, desiredSlate, now);
    if (g_hwnd) {
        SetTimer(g_hwnd, TIMER_POSTURE_CHECK, 350, NULL);
    }
    return TRUE;
}

static BOOL ReadTabletTaskbarSetting(void)
{
    HKEY hKey = NULL;
    DWORD val = 0, sz = sizeof(val), type = 0;
    if (RegOpenKeyExW(HKEY_CURRENT_USER,
                      L"Software\\Microsoft\\Windows\\CurrentVersion\\Explorer\\Advanced",
                      0, KEY_READ, &hKey) == ERROR_SUCCESS) {
        RegQueryValueExW(hKey, L"TaskbarAutoHideInTabletMode", NULL, &type, (LPBYTE)&val, &sz);
        RegCloseKey(hKey);
    }
    return val != 0;
}

static void WriteTabletTaskbarSetting(BOOL enable)
{
    HKEY hKey = NULL;
    if (RegCreateKeyExW(HKEY_CURRENT_USER,
                        L"Software\\Microsoft\\Windows\\CurrentVersion\\Explorer\\Advanced",
                        0, NULL, 0, KEY_WRITE, NULL, &hKey, NULL) == ERROR_SUCCESS) {
        DWORD val = enable ? 1 : 0;
        RegSetValueExW(hKey, L"TaskbarAutoHideInTabletMode", 0, REG_DWORD, (const BYTE *)&val, sizeof(val));
        RegCloseKey(hKey);
        SendMessageTimeoutW(HWND_BROADCAST, WM_SETTINGCHANGE, 0, (LPARAM)L"TraySettings",
                            SMTO_ABORTIFHUNG, 500, NULL);
    }
    g_tabletTaskbar = enable;
}

static void LoadConfig(void)
{
    HKEY hKey = NULL;
    g_policy = TS_POLICY_AUTO;
    g_autoFixIcons = TRUE;
    if (RegOpenKeyExW(HKEY_CURRENT_USER, APP_REG_KEY, 0, KEY_READ, &hKey) == ERROR_SUCCESS) {
        DWORD val = 0, sz = sizeof(val), type = 0;
        if (RegQueryValueExW(hKey, L"Policy", NULL, &type, (LPBYTE)&val, &sz) == ERROR_SUCCESS &&
            type == REG_DWORD && val <= TS_POLICY_TABLET) {
            g_policy = (TS_POSTURE_POLICY)val;
        }
        sz = sizeof(val);
        if (RegQueryValueExW(hKey, L"AutoFixIcons", NULL, &type, (LPBYTE)&val, &sz) == ERROR_SUCCESS &&
            type == REG_DWORD) {
            g_autoFixIcons = (val != 0);
        }
        RegCloseKey(hKey);
    }
    g_tabletTaskbar = ReadTabletTaskbarSetting();
}

static void SyncDriverSlatePolicy(TS_POSTURE_POLICY policy)
{
    HKEY hKey = NULL;
    if (RegCreateKeyExW(HKEY_LOCAL_MACHINE,
                        L"SYSTEM\\CurrentControlSet\\Services\\NanosicKeyboard\\Parameters",
                        0, NULL, 0, KEY_WRITE, NULL, &hKey, NULL) == ERROR_SUCCESS) {
        DWORD p = (DWORD)policy;
        RegSetValueExW(hKey, L"SlatePolicy", 0, REG_DWORD, (const BYTE *)&p, sizeof(p));
        RegCloseKey(hKey);
    }
}

static void SaveConfig(void)
{
    HKEY hKey = NULL;
    if (RegCreateKeyExW(HKEY_CURRENT_USER, APP_REG_KEY, 0, NULL, 0, KEY_WRITE, NULL, &hKey, NULL) == ERROR_SUCCESS) {
        DWORD p = (DWORD)g_policy;
        DWORD f = g_autoFixIcons ? 1 : 0;
        RegSetValueExW(hKey, L"Policy", 0, REG_DWORD, (const BYTE *)&p, sizeof(p));
        RegSetValueExW(hKey, L"AutoFixIcons", 0, REG_DWORD, (const BYTE *)&f, sizeof(f));
        RegCloseKey(hKey);
    }
    SyncDriverSlatePolicy(g_policy);
}

static UINT GetSystemDpiCompat(void)
{
    typedef UINT (WINAPI *GetDpiForSystemFn)(void);
    HMODULE hUser32 = GetModuleHandleW(L"user32.dll");
    if (hUser32) {
        GetDpiForSystemFn fn = (GetDpiForSystemFn)(void *)GetProcAddress(hUser32, "GetDpiForSystem");
        if (fn) {
            UINT d = fn();
            if (d >= 96 && d <= 480) return d;
        }
    }
    HDC hdc = GetDC(NULL);
    UINT dpi = hdc ? (UINT)GetDeviceCaps(hdc, LOGPIXELSX) : 96;
    if (hdc) ReleaseDC(NULL, hdc);
    return (dpi >= 96) ? dpi : 96;
}

static BOOL ReadWindowMetricsIconSpacing(int *outHorzTwips, int *outVertTwips)
{
    HKEY hKey = NULL;
    if (RegOpenKeyExW(HKEY_CURRENT_USER, L"Control Panel\\Desktop\\WindowMetrics", 0, KEY_READ, &hKey) != ERROR_SUCCESS) {
        return FALSE;
    }
    WCHAR buf[64];
    DWORD sz = sizeof(buf), type = 0;
    BOOL okH = FALSE, okV = FALSE;
    if (RegQueryValueExW(hKey, L"IconSpacing", NULL, &type, (LPBYTE)buf, &sz) == ERROR_SUCCESS && type == REG_SZ) {
        *outHorzTwips = _wtoi(buf);
        okH = TRUE;
    }
    sz = sizeof(buf);
    if (RegQueryValueExW(hKey, L"IconVerticalSpacing", NULL, &type, (LPBYTE)buf, &sz) == ERROR_SUCCESS && type == REG_SZ) {
        *outVertTwips = _wtoi(buf);
        okV = TRUE;
    }
    RegCloseKey(hKey);
    return okH && okV;
}

static HWND FindDesktopDefView(void)
{
    HWND progman = FindWindowW(L"Progman", NULL);
    if (progman) {
        HWND def = FindWindowExW(progman, NULL, L"SHELLDLL_DefView", NULL);
        if (def) return def;
    }
    HWND worker = NULL;
    while ((worker = FindWindowExW(NULL, worker, L"WorkerW", NULL)) != NULL) {
        HWND def = FindWindowExW(worker, NULL, L"SHELLDLL_DefView", NULL);
        if (def) return def;
    }
    return NULL;
}

static void RefreshDesktopListView(int targetPx)
{
    HWND defView = FindDesktopDefView();
    if (defView) {
        HWND lv = FindWindowExW(defView, NULL, L"SysListView32", NULL);
        if (lv) {
            SendMessageTimeoutW(lv, LVM_SETICONSPACING, 0, MAKELPARAM(targetPx, targetPx),
                                SMTO_ABORTIFHUNG, 500, NULL);
            InvalidateRect(lv, NULL, TRUE);
        }
        SendMessageTimeoutW(defView, WM_COMMAND, 0x7103, 0, SMTO_ABORTIFHUNG, 500, NULL);
    }
    SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, NULL, NULL);
}

static BOOL IsDesktopIconSpacingPolluted(int *outRegH, int *outRegV, int *outTargetPx)
{
    UINT dpi = GetSystemDpiCompat();
    int targetPx = ts_target_icon_px(dpi);
    int regH = TS_DEFAULT_ICON_TWIPS, regV = TS_DEFAULT_ICON_TWIPS;
    BOOL hasReg = ReadWindowMetricsIconSpacing(&regH, &regV);

    ICONMETRICSW im;
    ZeroMemory(&im, sizeof(im));
    im.cbSize = sizeof(im);
    BOOL hasLive = SystemParametersInfoW(SPI_GETICONMETRICS, sizeof(im), &im, 0);

    if (outRegH) *outRegH = regH;
    if (outRegV) *outRegV = regV;
    if (outTargetPx) *outTargetPx = targetPx;

    return ts_is_icon_spacing_polluted(
        hasReg ? 1 : 0, regH, regV,
        hasLive ? 1 : 0, im.iHorzSpacing, im.iVertSpacing,
        dpi) != 0;
}

static BOOL FixDesktopIconSpacing(BOOL force)
{
    int regH = 0, regV = 0, targetPx = 75;
    BOOL polluted = IsDesktopIconSpacingPolluted(&regH, &regV, &targetPx);
    if (!force && !polluted) {
        return FALSE;
    }

    ICONMETRICSW im;
    ZeroMemory(&im, sizeof(im));
    im.cbSize = sizeof(im);
    if (SystemParametersInfoW(SPI_GETICONMETRICS, sizeof(im), &im, 0)) {
        im.iHorzSpacing = targetPx;
        im.iVertSpacing = targetPx;
        SystemParametersInfoW(SPI_SETICONMETRICS, sizeof(im), &im, SPIF_UPDATEINIFILE | SPIF_SENDCHANGE);
    }

    HKEY hKey = NULL;
    if (RegOpenKeyExW(HKEY_CURRENT_USER, L"Control Panel\\Desktop\\WindowMetrics", 0, KEY_WRITE, &hKey) == ERROR_SUCCESS) {
        const WCHAR *defVal = L"-1128";
        DWORD bytes = (DWORD)((wcslen(defVal) + 1) * sizeof(WCHAR));
        RegSetValueExW(hKey, L"IconSpacing", 0, REG_SZ, (const BYTE *)defVal, bytes);
        RegSetValueExW(hKey, L"IconVerticalSpacing", 0, REG_SZ, (const BYTE *)defVal, bytes);
        RegCloseKey(hKey);
    }

    SendMessageTimeoutW(HWND_BROADCAST, WM_SETTINGCHANGE, SPI_SETICONMETRICS,
                        (LPARAM)L"WindowMetrics", SMTO_ABORTIFHUNG, 1000, NULL);
    RefreshDesktopListView(targetPx);
    g_lastIconFixTick = GetTickCount64();
    return TRUE;
}

static void RestartExplorerCleanly(void)
{
    HWND tray = FindWindowW(L"Shell_TrayWnd", NULL);
    DWORD pid = 0;
    if (tray) {
        GetWindowThreadProcessId(tray, &pid);
        PostMessageW(tray, 0x05B4, 0, 0);
    }
    if (pid) {
        HANDLE h = OpenProcess(SYNCHRONIZE | PROCESS_TERMINATE, FALSE, pid);
        if (h) {
            if (WaitForSingleObject(h, 2000) == WAIT_TIMEOUT) {
                TerminateProcess(h, 0);
                WaitForSingleObject(h, 1500);
            }
            CloseHandle(h);
        }
    }
    ShellExecuteW(NULL, L"open", L"explorer.exe", NULL, NULL, SW_SHOWNORMAL);
}

static BOOL RunHiddenCommand(const WCHAR *cmdLine, DWORD *outExitCode)
{
    WCHAR mutableCmd[1024];
    wcsncpy(mutableCmd, cmdLine, 1023);
    mutableCmd[1023] = 0;

    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    ZeroMemory(&si, sizeof(si));
    ZeroMemory(&pi, sizeof(pi));
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = SW_HIDE;

    if (!CreateProcessW(NULL, mutableCmd, NULL, NULL, FALSE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi)) {
        return FALSE;
    }
    WaitForSingleObject(pi.hProcess, 8000);
    DWORD code = 1;
    GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    if (outExitCode) *outExitCode = code;
    return TRUE;
}

static BOOL IsAutostartEnabled(void)
{
    DWORD code = 1;
    if (!RunHiddenCommand(L"schtasks.exe /Query /TN \"" APP_TASK_NAME L"\"", &code)) {
        return FALSE;
    }
    return code == 0;
}

static BOOL SetAutostartEnabled(BOOL enable)
{
    DWORD code = 1;
    if (!enable) {
        RunHiddenCommand(L"schtasks.exe /Delete /TN \"" APP_TASK_NAME L"\" /F", &code);
        return code == 0;
    }

    WCHAR exePath[MAX_PATH];
    if (GetModuleFileNameW(NULL, exePath, MAX_PATH) == 0) {
        return FALSE;
    }

    WCHAR psCmd[1024];
    _snwprintf(psCmd, 1023,
        L"powershell.exe -NoProfile -WindowStyle Hidden -Command \""
        L"$a=New-ScheduledTaskAction -Execute '%ls' -Argument '--silent';"
        L"$t=New-ScheduledTaskTrigger -AtLogOn -User $env:USERNAME;"
        L"$s=New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -ExecutionTimeLimit (New-TimeSpan -Seconds 0);"
        L"$p=New-ScheduledTaskPrincipal -UserId $env:USERNAME -LogonType Interactive -RunLevel Highest;"
        L"Register-ScheduledTask -TaskName '%ls' -Action $a -Trigger $t -Settings $s -Principal $p -Force | Out-Null\"",
        exePath, APP_TASK_NAME);
    psCmd[1023] = 0;

    return RunHiddenCommand(psCmd, &code) && code == 0;
}

static float SdRoundRect(float px, float py, float x0, float y0, float x1, float y1, float r)
{
    float mx = (x0 + x1) * 0.5f;
    float my = (y0 + y1) * 0.5f;
    float hx = (x1 - x0) * 0.5f - r;
    float hy = (y1 - y0) * 0.5f - r;
    float dx = fabsf(px - mx) - hx;
    float dy = fabsf(py - my) - hy;
    float ox = dx > 0.0f ? dx : 0.0f;
    float oy = dy > 0.0f ? dy : 0.0f;
    float in = (dx > dy ? dx : dy);
    if (in > 0.0f) in = 0.0f;
    return sqrtf(ox * ox + oy * oy) + in - r;
}

static void BlendPx(uint8_t *px, uint8_t r, uint8_t g, uint8_t b, float a)
{
    if (a <= 0.0f) return;
    if (a > 1.0f) a = 1.0f;
    float oa = px[3] / 255.0f;
    float outA = a + oa * (1.0f - a);
    if (outA > 0.0001f) {
        px[0] = (uint8_t)((b * a + px[0] * oa * (1.0f - a)) / outA);
        px[1] = (uint8_t)((g * a + px[1] * oa * (1.0f - a)) / outA);
        px[2] = (uint8_t)((r * a + px[2] * oa * (1.0f - a)) / outA);
        px[3] = (uint8_t)(outA * 255.0f);
    }
}

static HICON CreateDynamicTrayIcon(BOOL isTablet, BOOL isLocked)
{
    int sz = GetSystemMetrics(SM_CXSMICON);
    if (sz < 16) sz = 16;
    if (sz > 64) sz = 64;

    BITMAPV5HEADER bi;
    ZeroMemory(&bi, sizeof(bi));
    bi.bV5Size        = sizeof(bi);
    bi.bV5Width       = sz;
    bi.bV5Height      = -sz;
    bi.bV5Planes      = 1;
    bi.bV5BitCount    = 32;
    bi.bV5Compression = BI_BITFIELDS;
    bi.bV5RedMask     = 0x00FF0000;
    bi.bV5GreenMask   = 0x0000FF00;
    bi.bV5BlueMask    = 0x000000FF;
    bi.bV5AlphaMask   = 0xFF000000;

    void *bits = NULL;
    HDC hdc = GetDC(NULL);
    HBITMAP hColor = CreateDIBSection(hdc, (BITMAPINFO *)&bi, DIB_RGB_COLORS, &bits, NULL, 0);
    HBITMAP hMask  = CreateBitmap(sz, sz, 1, 1, NULL);
    ReleaseDC(NULL, hdc);

    if (!hColor || !bits || !hMask) {
        if (hColor) DeleteObject(hColor);
        if (hMask) DeleteObject(hMask);
        return LoadIconW(GetModuleHandleW(NULL), MAKEINTRESOURCEW(101));
    }

    uint8_t *p = (uint8_t *)bits;
    ZeroMemory(p, (size_t)sz * (size_t)sz * 4);

    float fs = (float)sz;
    float pad = fs * 0.05f;
    float cr  = fs * 0.22f;

    for (int y = 0; y < sz; y++) {
        for (int x = 0; x < sz; x++) {
            uint8_t *px = p + ((size_t)y * (size_t)sz + (size_t)x) * 4;
            float fx = (float)x + 0.5f;
            float fy = (float)y + 0.5f;

            float dBg = SdRoundRect(fx, fy, pad, pad, fs - pad, fs - pad, cr);
            if (dBg < 1.0f) {
                float cov = 0.5f - dBg;
                if (cov > 1.0f) cov = 1.0f;
                if (cov > 0.0f) {
                    if (isTablet) {
                        BlendPx(px, 230, 108, 12, cov);
                    } else {
                        BlendPx(px, 0, 120, 212, cov);
                    }
                }
            }

            if (isTablet) {
                float dOut = SdRoundRect(fx, fy, fs * 0.17f, fs * 0.22f, fs * 0.83f, fs * 0.78f, fs * 0.07f);
                float dIn  = SdRoundRect(fx, fy, fs * 0.25f, fs * 0.30f, fs * 0.75f, fs * 0.67f, fs * 0.03f);
                if (dOut < 1.0f && dIn > -1.0f) {
                    float c1 = 0.5f - dOut; if (c1 > 1.0f) c1 = 1.0f; if (c1 < 0.0f) c1 = 0.0f;
                    float c2 = 0.5f + dIn;  if (c2 > 1.0f) c2 = 1.0f; if (c2 < 0.0f) c2 = 0.0f;
                    BlendPx(px, 255, 255, 255, c1 * c2 * 0.96f);
                }
                float dPill = SdRoundRect(fx, fy, fs * 0.40f, fs * 0.71f, fs * 0.60f, fs * 0.75f, fs * 0.02f);
                if (dPill < 1.0f) {
                    float cov = 0.5f - dPill; if (cov > 1.0f) cov = 1.0f;
                    BlendPx(px, 255, 255, 255, cov * 0.95f);
                }
            } else {
                float dOut = SdRoundRect(fx, fy, fs * 0.20f, fs * 0.21f, fs * 0.80f, fs * 0.64f, fs * 0.06f);
                float dIn  = SdRoundRect(fx, fy, fs * 0.28f, fs * 0.29f, fs * 0.72f, fs * 0.56f, fs * 0.03f);
                if (dOut < 1.0f && dIn > -1.0f) {
                    float c1 = 0.5f - dOut; if (c1 > 1.0f) c1 = 1.0f; if (c1 < 0.0f) c1 = 0.0f;
                    float c2 = 0.5f + dIn;  if (c2 > 1.0f) c2 = 1.0f; if (c2 < 0.0f) c2 = 0.0f;
                    BlendPx(px, 255, 255, 255, c1 * c2 * 0.96f);
                }
                float dBase = SdRoundRect(fx, fy, fs * 0.12f, fs * 0.71f, fs * 0.88f, fs * 0.80f, fs * 0.04f);
                if (dBase < 1.0f) {
                    float cov = 0.5f - dBase; if (cov > 1.0f) cov = 1.0f;
                    BlendPx(px, 255, 255, 255, cov * 0.96f);
                }
            }

            if (isLocked) {
                float cx = fs * 0.82f, cy = fs * 0.18f, rr = fs * 0.13f;
                float dist = sqrtf((fx - cx) * (fx - cx) + (fy - cy) * (fy - cy)) - rr;
                if (dist < 1.0f) {
                    float cov = 0.5f - dist; if (cov > 1.0f) cov = 1.0f;
                    BlendPx(px, 255, 240, 120, cov);
                }
            }
        }
    }

    ICONINFO ii;
    ZeroMemory(&ii, sizeof(ii));
    ii.fIcon = TRUE;
    ii.hbmColor = hColor;
    ii.hbmMask  = hMask;
    HICON hIcon = CreateIconIndirect(&ii);
    DeleteObject(hColor);
    DeleteObject(hMask);
    return hIcon;
}

static void UpdateTrayIcon(BOOL add, const WCHAR *balloonTitle, const WCHAR *balloonText)
{
    int slate = ReadConvertibleSlateMode();
    BOOL isTablet = (slate == 0);
    BOOL isLocked = (g_policy != TS_POLICY_AUTO);

    HICON newIcon = CreateDynamicTrayIcon(isTablet, isLocked);
    if (g_trayIcon) {
        DestroyIcon(g_trayIcon);
    }
    g_trayIcon = newIcon;

    NOTIFYICONDATAW nid;
    ZeroMemory(&nid, sizeof(nid));
    nid.cbSize = sizeof(nid);
    nid.hWnd   = g_hwnd;
    nid.uID    = 1;
    nid.uFlags = NIF_ICON | NIF_MESSAGE | NIF_TIP;
    nid.uCallbackMessage = WM_TRAYICON;
    nid.hIcon  = g_trayIcon;

    const WCHAR *modeStr = isTablet ? L"平板模式" : L"桌面模式";
    const WCHAR *polStr  = (g_policy == TS_POLICY_AUTO)    ? L"自动"
                         : (g_policy == TS_POLICY_DESKTOP) ? L"锁定桌面" : L"锁定平板";
    _snwprintf(nid.szTip, 127, L"平板模式切换 - 当前:%ls(%ls) | 左键一键切换", modeStr, polStr);
    nid.szTip[127] = 0;

    if (balloonTitle && balloonText) {
        nid.uFlags |= NIF_INFO;
        nid.dwInfoFlags = NIIF_INFO | NIIF_NOSOUND;
        wcsncpy(nid.szInfoTitle, balloonTitle, 63);
        nid.szInfoTitle[63] = 0;
        wcsncpy(nid.szInfo, balloonText, 255);
        nid.szInfo[255] = 0;
    }

    Shell_NotifyIconW(add ? NIM_ADD : NIM_MODIFY, &nid);
}

static void ApplyCurrentPolicy(BOOL userInitiated, BOOL showBalloon)
{
    int target = ts_desired_slate_for_policy(g_policy, userInitiated ? 1 : 0,
                                             IsMagneticKeyboardAttached() ? 1 : 0);
    BOOL ok = TRUE;
    if (target >= 0) {
        ok = SetSystemSlateMode(target, userInitiated);
    }

    if (g_autoFixIcons) {
        SetTimer(g_hwnd, TIMER_ICON_FIX, 350, NULL);
        SetTimer(g_hwnd, TIMER_ICON_FOLLOWUP, 1600, NULL);
    }

    if (showBalloon) {
        const WCHAR *title = L"平板模式切换";
        if (!ok) {
            UpdateTrayIcon(FALSE, title, L"切换失败：请以管理员权限运行或检查 PNP0C60 驱动状态。");
        } else if (g_policy == TS_POLICY_DESKTOP) {
            UpdateTrayIcon(FALSE, title, L"已切换到【桌面模式（锁定）】，并守护桌面图标正常间距。");
        } else if (g_policy == TS_POLICY_TABLET) {
            UpdateTrayIcon(FALSE, title, L"已切换到【平板模式（锁定）】，再次点击图标可切回桌面模式。");
        } else {
            UpdateTrayIcon(FALSE, title,
                target == 1 ? L"已恢复【跟随硬件自动切换】（当前：桌面模式）。"
                            : L"已恢复【跟随硬件自动切换】（当前：平板模式）。");
        }
    } else {
        UpdateTrayIcon(FALSE, NULL, NULL);
    }
}

static void HandleToggleAction(BOOL showBalloon)
{
    int cur = ReadConvertibleSlateMode();
    g_policy = (cur == 0) ? TS_POLICY_DESKTOP : TS_POLICY_TABLET;
    SaveConfig();
    ApplyCurrentPolicy(TRUE, showBalloon);
}

static void ShowTrayMenu(void)
{
    HMENU hMenu = CreatePopupMenu();
    if (!hMenu) return;

    int slate = ReadConvertibleSlateMode();
    int regH = TS_DEFAULT_ICON_TWIPS, regV = TS_DEFAULT_ICON_TWIPS, targetPx = 75;
    BOOL polluted = IsDesktopIconSpacingPolluted(&regH, &regV, &targetPx);

    WCHAR statusLine[128];
    _snwprintf(statusLine, 127, L"当前：%ls | 图标间距：%d (%ls)",
               slate == 0 ? L"平板模式" : L"桌面模式",
               regH,
               polluted ? L"已拉长，需修复" : L"正常");
    statusLine[127] = 0;

    AppendMenuW(hMenu, MF_STRING | MF_DISABLED | MF_GRAYED, IDM_STATUS, statusLine);
    AppendMenuW(hMenu, MF_SEPARATOR, 0, NULL);

    AppendMenuW(hMenu, MF_STRING | (g_policy == TS_POLICY_AUTO ? MF_CHECKED : 0),
                IDM_MODE_AUTO, L"跟随磁吸键盘自动切换");
    AppendMenuW(hMenu, MF_STRING | (g_policy == TS_POLICY_DESKTOP ? MF_CHECKED : 0),
                IDM_MODE_DESKTOP, L"锁定 桌面模式（非平板）");
    AppendMenuW(hMenu, MF_STRING | (g_policy == TS_POLICY_TABLET ? MF_CHECKED : 0),
                IDM_MODE_TABLET, L"锁定 平板模式");

    AppendMenuW(hMenu, MF_SEPARATOR, 0, NULL);
    AppendMenuW(hMenu, MF_STRING, IDM_FIX_ICONS, L"立即修复桌面图标间距 (-1128)");
    AppendMenuW(hMenu, MF_STRING | (g_autoFixIcons ? MF_CHECKED : 0),
                IDM_AUTO_FIX_ICONS, L"自动修复 Win11 图标拉长 Bug");
    AppendMenuW(hMenu, MF_STRING | (g_tabletTaskbar ? MF_CHECKED : 0),
                IDM_TABLET_TASKBAR, L"平板模式时启用触控优化任务栏");
    AppendMenuW(hMenu, MF_STRING, IDM_RESTART_EXPLORER, L"重启桌面外壳 (彻底刷新图标)");

    AppendMenuW(hMenu, MF_SEPARATOR, 0, NULL);
    AppendMenuW(hMenu, MF_STRING | (IsAutostartEnabled() ? MF_CHECKED : 0),
                IDM_AUTOSTART, L"开机静默自启（免弹窗）");
    AppendMenuW(hMenu, MF_STRING, IDM_EXIT, L"退出");

    POINT pt;
    GetCursorPos(&pt);
    SetForegroundWindow(g_hwnd);
    UINT cmd = (UINT)TrackPopupMenuEx(hMenu, TPM_RIGHTALIGN | TPM_BOTTOMALIGN | TPM_RETURNCMD | TPM_LEFTBUTTON,
                                      pt.x, pt.y, g_hwnd, NULL);
    PostMessageW(g_hwnd, WM_NULL, 0, 0);
    DestroyMenu(hMenu);

    switch (cmd) {
    case IDM_MODE_AUTO:
        g_policy = TS_POLICY_AUTO;
        SaveConfig();
        ApplyCurrentPolicy(TRUE, TRUE);
        break;
    case IDM_MODE_DESKTOP:
        g_policy = TS_POLICY_DESKTOP;
        SaveConfig();
        ApplyCurrentPolicy(TRUE, TRUE);
        break;
    case IDM_MODE_TABLET:
        g_policy = TS_POLICY_TABLET;
        SaveConfig();
        ApplyCurrentPolicy(TRUE, TRUE);
        break;
    case IDM_FIX_ICONS:
        FixDesktopIconSpacing(TRUE);
        UpdateTrayIcon(FALSE, L"桌面图标修复完成", L"已将桌面图标网格恢复为标准间距 (-1128) 并刷新桌面。");
        break;
    case IDM_AUTO_FIX_ICONS:
        g_autoFixIcons = !g_autoFixIcons;
        SaveConfig();
        if (g_autoFixIcons) {
            FixDesktopIconSpacing(FALSE);
        }
        break;
    case IDM_TABLET_TASKBAR:
        WriteTabletTaskbarSetting(!g_tabletTaskbar);
        break;
    case IDM_RESTART_EXPLORER:
        FixDesktopIconSpacing(TRUE);
        RestartExplorerCleanly();
        break;
    case IDM_AUTOSTART:
        SetAutostartEnabled(!IsAutostartEnabled());
        break;
    case IDM_EXIT:
        DestroyWindow(g_hwnd);
        break;
    default:
        break;
    }
}

static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    if (msg == g_wmTaskbarCreated && g_wmTaskbarCreated != 0) {
        UpdateTrayIcon(TRUE, NULL, NULL);
        if (g_autoFixIcons) {
            SetTimer(hwnd, TIMER_ICON_FIX, 500, NULL);
        }
        return 0;
    }

    switch (msg) {
    case WM_TRAYICON:
        if (lParam == WM_LBUTTONUP) {
            HandleToggleAction(TRUE);
        } else if (lParam == WM_RBUTTONUP || lParam == WM_CONTEXTMENU) {
            ShowTrayMenu();
        }
        return 0;

    case WM_APP_REMOTE_CMD:
        switch (wParam) {
        case CMD_TOGGLE:
            HandleToggleAction(TRUE);
            break;
        case CMD_SET_AUTO:
            g_policy = TS_POLICY_AUTO;
            SaveConfig();
            ApplyCurrentPolicy(TRUE, TRUE);
            break;
        case CMD_SET_DESKTOP:
            g_policy = TS_POLICY_DESKTOP;
            SaveConfig();
            ApplyCurrentPolicy(TRUE, TRUE);
            break;
        case CMD_SET_TABLET:
            g_policy = TS_POLICY_TABLET;
            SaveConfig();
            ApplyCurrentPolicy(TRUE, TRUE);
            break;
        case CMD_FIX_ICONS:
            FixDesktopIconSpacing(TRUE);
            UpdateTrayIcon(FALSE, L"桌面图标修复完成", L"已将桌面图标网格恢复为标准间距 (-1128)。");
            break;
        case CMD_EXIT:
            DestroyWindow(hwnd);
            break;
        default:
            break;
        }
        return 0;

    case WM_SETTINGCHANGE: {
        const WCHAR *area = (const WCHAR *)lParam;
        BOOL isSlate = (area && _wcsicmp(area, L"ConvertibleSlateMode") == 0);
        BOOL isMetrics = (wParam == SPI_SETICONMETRICS) ||
                         (area && _wcsicmp(area, L"WindowMetrics") == 0);
        if (isSlate) {
            int cur = ReadConvertibleSlateMode();
            if (g_guard.pending_target >= 0 && cur == g_guard.pending_target) {
                g_guard.pending_target = -1;
            }
            UpdateTrayIcon(FALSE, NULL, NULL);
            if (g_policy != TS_POLICY_AUTO) {
                int want = (g_policy == TS_POLICY_DESKTOP) ? 1 : 0;
                if (cur != want) {
                    SetTimer(hwnd, TIMER_POSTURE_CHECK, 400, NULL);
                }
            }
            if (g_autoFixIcons) {
                SetTimer(hwnd, TIMER_ICON_FIX, 350, NULL);
                SetTimer(hwnd, TIMER_ICON_FOLLOWUP, 1600, NULL);
            }
        } else if (isMetrics && g_autoFixIcons) {
            if ((GetTickCount64() - g_lastIconFixTick) > 1200ULL) {
                SetTimer(hwnd, TIMER_ICON_FIX, 300, NULL);
            }
        }
        return 0;
    }

    case WM_DISPLAYCHANGE:
    case WM_DPICHANGED:
        UpdateTrayIcon(FALSE, NULL, NULL);
        if (g_autoFixIcons) {
            SetTimer(hwnd, TIMER_ICON_FIX, 500, NULL);
        }
        return 0;

    case WM_POWERBROADCAST:
        if (wParam == PBT_APMRESUMEAUTOMATIC || wParam == PBT_APMRESUMESUSPEND) {
            if (g_policy != TS_POLICY_AUTO) {
                SetTimer(hwnd, TIMER_POSTURE_CHECK, 1200, NULL);
            }
            if (g_autoFixIcons) {
                SetTimer(hwnd, TIMER_ICON_FIX, 1500, NULL);
            }
        }
        return TRUE;

    case WM_TIMER:
        if (wParam == TIMER_POSTURE_CHECK) {
            KillTimer(hwnd, TIMER_POSTURE_CHECK);
            int cur = ReadConvertibleSlateMode();
            if (g_guard.pending_target >= 0 && cur == g_guard.pending_target) {
                g_guard.pending_target = -1;
            }
            if (g_policy == TS_POLICY_DESKTOP && cur != 1) {
                SetSystemSlateMode(1, FALSE);
            } else if (g_policy == TS_POLICY_TABLET && cur != 0) {
                SetSystemSlateMode(0, FALSE);
            }
            UpdateTrayIcon(FALSE, NULL, NULL);
        } else if (wParam == TIMER_ICON_FIX || wParam == TIMER_ICON_FOLLOWUP) {
            KillTimer(hwnd, wParam);
            if (g_autoFixIcons) {
                FixDesktopIconSpacing(FALSE);
            }
        }
        return 0;

    case WM_DESTROY: {
        NOTIFYICONDATAW nid;
        ZeroMemory(&nid, sizeof(nid));
        nid.cbSize = sizeof(nid);
        nid.hWnd   = hwnd;
        nid.uID    = 1;
        Shell_NotifyIconW(NIM_DELETE, &nid);
        if (g_trayIcon) {
            DestroyIcon(g_trayIcon);
            g_trayIcon = NULL;
        }
        PostQuitMessage(0);
        return 0;
    }

    default:
        return DefWindowProcW(hwnd, msg, wParam, lParam);
    }
}

static int ParseCliCommand(const WCHAR *cmdLine, BOOL *outSilent, BOOL *outInstallAuto, BOOL *outNoTray)
{
    *outSilent = FALSE;
    *outInstallAuto = FALSE;
    *outNoTray = FALSE;
    if (!cmdLine) return 0;
    if (wcsstr(cmdLine, L"--silent"))            *outSilent = TRUE;
    if (wcsstr(cmdLine, L"--install-autostart")) *outInstallAuto = TRUE;
    if (wcsstr(cmdLine, L"--no-tray"))           *outNoTray = TRUE;
    if (wcsstr(cmdLine, L"--toggle"))            return CMD_TOGGLE;
    if (wcsstr(cmdLine, L"--desktop"))           return CMD_SET_DESKTOP;
    if (wcsstr(cmdLine, L"--tablet"))            return CMD_SET_TABLET;
    if (wcsstr(cmdLine, L"--auto"))              return CMD_SET_AUTO;
    if (wcsstr(cmdLine, L"--fix-icons"))         return CMD_FIX_ICONS;
    if (wcsstr(cmdLine, L"--exit"))              return CMD_EXIT;
    return 0;
}

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE hPrev, PWSTR lpCmdLine, int nShowCmd)
{
    (void)hPrev;
    (void)nShowCmd;

    typedef BOOL (WINAPI *SetDpiCtxFn)(DPI_AWARENESS_CONTEXT);
    HMODULE hUser32 = GetModuleHandleW(L"user32.dll");
    SetDpiCtxFn setDpiCtx = hUser32 ? (SetDpiCtxFn)(void *)GetProcAddress(hUser32, "SetProcessDpiAwarenessContext") : NULL;
    if (!setDpiCtx || !setDpiCtx(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2)) {
        SetProcessDPIAware();
    }

    BOOL silent = FALSE, installAuto = FALSE, noTray = FALSE;
    int cliCmd = ParseCliCommand(lpCmdLine, &silent, &installAuto, &noTray);

    HWND existing = FindWindowW(APP_CLASS_NAME, NULL);
    if (existing) {
        if (cliCmd != 0) {
            PostMessageW(existing, WM_APP_REMOTE_CMD, (WPARAM)cliCmd, 0);
        } else if (!silent) {
            PostMessageW(existing, WM_APP_REMOTE_CMD, (WPARAM)CMD_TOGGLE, 0);
        }
        return 0;
    }

    if (cliCmd == CMD_FIX_ICONS) {
        FixDesktopIconSpacing(TRUE);
        return 0;
    }

    if (!IsUserAnAdmin()) {
        if (noTray && cliCmd == CMD_TOGGLE) {
            /* Try zero-UAC scheduled task first if registered */
            STARTUPINFOW si;
            PROCESS_INFORMATION pi;
            ZeroMemory(&si, sizeof(si));
            ZeroMemory(&pi, sizeof(pi));
            si.cb = sizeof(si);
            si.dwFlags = STARTF_USESHOWWINDOW;
            si.wShowWindow = SW_HIDE;
            WCHAR cmd[] = L"schtasks.exe /run /tn ShengTabletToggle";
            if (CreateProcessW(NULL, cmd, NULL, NULL, FALSE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi)) {
                WaitForSingleObject(pi.hProcess, 3000);
                DWORD ec = 1;
                GetExitCodeProcess(pi.hProcess, &ec);
                CloseHandle(pi.hThread);
                CloseHandle(pi.hProcess);
                if (ec == 0) return 0;
            }
        }
        WCHAR exePath[MAX_PATH];
        if (GetModuleFileNameW(NULL, exePath, MAX_PATH) > 0) {
            ShellExecuteW(NULL, L"runas", exePath, lpCmdLine ? lpCmdLine : L"", NULL, SW_SHOWNORMAL);
        }
        return 0;
    }

    if (noTray && cliCmd != 0) {
        ts_guard_init(&g_guard);
        LoadConfig();
        if (cliCmd == CMD_TOGGLE) {
            int cur = ReadConvertibleSlateMode();
            g_policy = (cur == 1) ? TS_POLICY_TABLET : TS_POLICY_DESKTOP;
            SaveConfig();
            SetSystemSlateMode(cur == 1 ? 0 : 1, TRUE);
        } else if (cliCmd == CMD_SET_DESKTOP) {
            g_policy = TS_POLICY_DESKTOP;
            SaveConfig();
            SetSystemSlateMode(1, TRUE);
        } else if (cliCmd == CMD_SET_TABLET) {
            g_policy = TS_POLICY_TABLET;
            SaveConfig();
            SetSystemSlateMode(0, TRUE);
        } else if (cliCmd == CMD_SET_AUTO) {
            g_policy = TS_POLICY_AUTO;
            SaveConfig();
        }
        Sleep(250);
        if (g_autoFixIcons && ReadConvertibleSlateMode() == 1) {
            FixDesktopIconSpacing(FALSE);
        }
        return 0;
    }

    HANDLE hMutex = CreateMutexW(NULL, TRUE, APP_MUTEX_NAME);
    if (!hMutex || GetLastError() == ERROR_ALREADY_EXISTS) {
        if (hMutex) CloseHandle(hMutex);
        return 0;
    }

    if (installAuto) {
        SetAutostartEnabled(TRUE);
    }

    ts_guard_init(&g_guard);
    LoadConfig();
    SyncDriverSlatePolicy(g_policy);

    WNDCLASSEXW wc;
    ZeroMemory(&wc, sizeof(wc));
    wc.cbSize        = sizeof(wc);
    wc.lpfnWndProc   = WndProc;
    wc.hInstance     = hInst;
    wc.lpszClassName = APP_CLASS_NAME;
    if (!RegisterClassExW(&wc)) {
        CloseHandle(hMutex);
        return 1;
    }

    g_wmTaskbarCreated = RegisterWindowMessageW(L"TaskbarCreated");
    g_hwnd = CreateWindowExW(0, APP_CLASS_NAME, L"ShengTabletSwitch",
                             0, 0, 0, 0, 0, NULL, NULL, hInst, NULL);
    if (!g_hwnd) {
        CloseHandle(hMutex);
        return 1;
    }

    ChangeWindowMessageFilterEx(g_hwnd, WM_APP_REMOTE_CMD, MSGFLT_ALLOW, NULL);
    ChangeWindowMessageFilterEx(g_hwnd, g_wmTaskbarCreated, MSGFLT_ALLOW, NULL);

    BOOL fixedOnBoot = FALSE;
    if (g_autoFixIcons) {
        fixedOnBoot = FixDesktopIconSpacing(FALSE);
    }

    UpdateTrayIcon(TRUE,
        (!silent && fixedOnBoot) ? L"已修复桌面图标拉长 Bug" : NULL,
        (!silent && fixedOnBoot) ? L"已恢复标准桌面图标间距 (-1128)。左键点击托盘图标可自由切换平板/桌面模式。" : NULL);

    if (cliCmd == CMD_TOGGLE) {
        HandleToggleAction(!silent);
    } else if (cliCmd == CMD_SET_DESKTOP) {
        g_policy = TS_POLICY_DESKTOP;
        SaveConfig();
        ApplyCurrentPolicy(TRUE, !silent);
    } else if (cliCmd == CMD_SET_TABLET) {
        g_policy = TS_POLICY_TABLET;
        SaveConfig();
        ApplyCurrentPolicy(TRUE, !silent);
    } else if (cliCmd == CMD_SET_AUTO) {
        g_policy = TS_POLICY_AUTO;
        SaveConfig();
        ApplyCurrentPolicy(TRUE, !silent);
    } else if (g_policy != TS_POLICY_AUTO) {
        ApplyCurrentPolicy(FALSE, FALSE);
    }

    MSG msg;
    while (GetMessageW(&msg, NULL, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }

    CloseHandle(hMutex);
    return 0;
}
