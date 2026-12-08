/*
 * NanosicSlatePosture.h - Deterministic PNP0C60 Laptop/Slate posture reconciler
 *
 * Microsoft's inbox msgpiowin32.sys (PNP0C60 / GUID_GPIOBUTTONS_LAPTOPSLATE_INTERFACE)
 * initializes in Slate mode (0) and TOGGLES state on every 1-byte write rather than
 * setting an absolute level. This pure state machine reconciles Windows's reported
 * ConvertibleSlateMode against the physical keyboard+Hall posture with:
 *   - Zero spurious toggle when Windows already matches desired posture
 *   - Pending-readback guard preventing double-toggles while registry lags
 *   - Bounded QPC timeout (1500 ms) so missed/external changes can never deadlock
 */
#ifndef NANOSIC_SLATE_POSTURE_H
#define NANOSIC_SLATE_POSTURE_H

#include <stdint.h>

#define NANOSIC_SLATE_PENDING_TIMEOUT_MS 1500LL
#define NANOSIC_SLATE_BOOT_GRACE_MS      1000LL

#define NANOSIC_SLATE_ACT_NONE   0
#define NANOSIC_SLATE_ACT_TOGGLE 1

typedef struct _NANOSIC_SLATE_STATE {
    int8_t  desired;          /* -1 unset, 0=Slate/Tablet, 1=Laptop/Keyboard open */
    int8_t  synced;           /* -1 unknown, 0/1 last confirmed Windows mode */
    int8_t  pending;          /* -1 idle, 0/1 awaiting readback after a toggle */
    int8_t  _pad;
    int64_t pending_deadline; /* QPC tick deadline for pending readback (0 = none) */
} NANOSIC_SLATE_STATE;

static inline void nanosic_slate_init(NANOSIC_SLATE_STATE *st) {
    st->desired = -1;
    st->synced = -1;
    st->pending = -1;
    st->_pad = 0;
    st->pending_deadline = 0;
}

static inline void nanosic_slate_reset_for_resume(NANOSIC_SLATE_STATE *st) {
    st->synced = -1;
    st->pending = -1;
    st->pending_deadline = 0;
}

static inline int nanosic_slate_needs_sync(const NANOSIC_SLATE_STATE *st) {
    if (!st || st->desired < 0)
        return 0;
    return (st->pending >= 0 || st->synced != st->desired) ? 1 : 0;
}

static inline int nanosic_slate_decide(
    NANOSIC_SLATE_STATE *st,
    int8_t reported,
    int64_t now,
    int64_t qpc_freq
) {
    if (!st || st->desired < 0 || reported < 0 || reported > 1)
        return NANOSIC_SLATE_ACT_NONE;

    if (st->pending >= 0) {
        if (reported == st->pending) {
            st->pending = -1;
            st->pending_deadline = 0;
        } else if (st->pending_deadline > 0 && qpc_freq > 0 && now >= st->pending_deadline) {
            /* Bounded readback timeout prevents permanent deadlock on lost/overwritten events */
            st->pending = -1;
            st->pending_deadline = 0;
        } else {
            return NANOSIC_SLATE_ACT_NONE;
        }
    }

    st->synced = reported;
    if (reported == st->desired)
        return NANOSIC_SLATE_ACT_NONE;

    return NANOSIC_SLATE_ACT_TOGGLE;
}

static inline void nanosic_slate_on_toggle_sent(
    NANOSIC_SLATE_STATE *st,
    int64_t now,
    int64_t qpc_freq
) {
    if (!st)
        return;
    st->pending = st->desired;
    st->synced = -1;
    if (qpc_freq > 0) {
        int64_t dl = now + (qpc_freq * NANOSIC_SLATE_PENDING_TIMEOUT_MS) / 1000LL;
        if (dl <= 0) dl = 1;
        st->pending_deadline = dl;
    } else {
        st->pending_deadline = 0;
    }
}

#endif /* NANOSIC_SLATE_POSTURE_H */
