/*
 * tablet_switch_logic.h - Pure portable C logic for ShengTabletSwitch:
 *   1. Windows 11 stretched desktop icon spacing bug detection (-1800 -> -1128)
 *   2. Deterministic 3-state posture policy (Auto / Locked Desktop / Locked Tablet)
 *      with bounded toggle-pending readback guard matching PNP0C60 semantics.
 *
 * Shared between tools/tablet-switch/src/main.c (ARM64 Win32) and
 * tests/test_tablet_switch_host.c (ASan+UBSan host tests).
 */
#ifndef SHENG_TABLET_SWITCH_LOGIC_H
#define SHENG_TABLET_SWITCH_LOGIC_H

#include <stdint.h>

#define TS_DEFAULT_ICON_TWIPS        (-1128)
#define TS_ICON_TWIPS_MIN_VALID      (-1250)
#define TS_ICON_TWIPS_MAX_VALID      (-900)
#define TS_DEFAULT_ICON_PX_96DPI     75
#define TS_PENDING_TIMEOUT_MS        1500ULL

typedef enum _TS_POSTURE_POLICY {
    TS_POLICY_AUTO    = 0,
    TS_POLICY_DESKTOP = 1,
    TS_POLICY_TABLET  = 2
} TS_POSTURE_POLICY;

typedef struct _TS_TOGGLE_GUARD {
    int      pending_target;   /* -1 idle, 0=tablet, 1=desktop */
    uint64_t last_toggle_ms;
} TS_TOGGLE_GUARD;

static inline void ts_guard_init(TS_TOGGLE_GUARD *g) {
    if (!g) return;
    g->pending_target = -1;
    g->last_toggle_ms = 0ULL;
}

static inline int ts_target_icon_px(uint32_t dpi) {
    if (dpi < 96u) dpi = 96u;
    if (dpi > 480u) dpi = 480u;
    return (int)(((uint64_t)TS_DEFAULT_ICON_PX_96DPI * (uint64_t)dpi + 48ULL) / 96ULL);
}

/*
 * Returns 1 if Windows 11 Tablet/Slate posture polluted desktop icon spacing
 * (e.g. -1800 twips / 240 px at 200% DPI instead of standard -1128 / 150 px).
 */
static inline int ts_is_icon_spacing_polluted(
    int has_reg, int reg_horz_twips, int reg_vert_twips,
    int has_live, int live_horz_px, int live_vert_px,
    uint32_t dpi
) {
    int target_px = ts_target_icon_px(dpi);
    if (has_reg) {
        if (reg_horz_twips < TS_ICON_TWIPS_MIN_VALID || reg_vert_twips < TS_ICON_TWIPS_MIN_VALID ||
            reg_horz_twips > TS_ICON_TWIPS_MAX_VALID || reg_vert_twips > TS_ICON_TWIPS_MAX_VALID) {
            return 1;
        }
    }
    if (has_live) {
        if (live_horz_px > target_px + 8 || live_vert_px > target_px + 8 ||
            live_horz_px < target_px - 16 || live_vert_px < target_px - 16) {
            return 1;
        }
    }
    return 0;
}

/*
 * Resolve target ConvertibleSlateMode (0=Tablet, 1=Desktop, -1=leave unchanged).
 */
static inline int ts_desired_slate_for_policy(
    TS_POSTURE_POLICY policy,
    int user_initiated,
    int kbd_attached
) {
    if (policy == TS_POLICY_DESKTOP) return 1;
    if (policy == TS_POLICY_TABLET)  return 0;
    if (user_initiated) {
        return kbd_attached ? 1 : 0;
    }
    return -1;
}

/*
 * Determine whether a single 1-byte PNP0C60 toggle write should be issued now.
 * Returns 1 to send toggle, 0 to skip (already matching or awaiting readback).
 */
static inline int ts_should_send_toggle(
    TS_TOGGLE_GUARD *g,
    int cur_slate,
    int desired_slate,
    int force_now,
    uint64_t now_ms
) {
    if (!g || (desired_slate != 0 && desired_slate != 1)) {
        return 0;
    }
    if (g->pending_target >= 0) {
        if (cur_slate == g->pending_target) {
            g->pending_target = -1;
        } else if (!force_now && now_ms >= g->last_toggle_ms &&
                   (now_ms - g->last_toggle_ms) < TS_PENDING_TIMEOUT_MS) {
            return 0;
        } else {
            g->pending_target = -1;
        }
    }
    if (cur_slate == desired_slate) {
        return 0;
    }
    return 1;
}

static inline void ts_guard_on_toggle_sent(TS_TOGGLE_GUARD *g, int desired_slate, uint64_t now_ms) {
    if (!g) return;
    g->pending_target = desired_slate;
    g->last_toggle_ms = now_ms;
}

#endif /* SHENG_TABLET_SWITCH_LOGIC_H */
