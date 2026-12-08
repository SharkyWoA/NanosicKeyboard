/*
 * test_slate_posture_host.c - ASan+UBSan host regression suite for NanosicSlatePosture.h
 *
 * Verifies every cold-boot, attach/detach, fold-back, delayed-readback, rapid-flip
 * timeout recovery, invalid-readback, and sleep/hibernate resume transition against
 * a simulated Windows msgpiowin32.sys (PNP0C60) toggle indicator + registry lag model.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "../src/NanosicSlatePosture.h"

#define FREQ 10000000LL /* 10 MHz QPC */

typedef struct {
    int8_t  hw_state;         /* Real msgpiowin32 internal state: 0=Slate, 1=Laptop */
    int8_t  reg_state;        /* Registry ConvertibleSlateMode value (can lag hw_state) */
    int     toggle_count;
} MockMsgpio;

static void mock_step(NANOSIC_SLATE_STATE *st, MockMsgpio *os, int64_t now, int immediate_reg) {
    if (!nanosic_slate_needs_sync(st))
        return;
    int act = nanosic_slate_decide(st, os->reg_state, now, FREQ);
    if (act == NANOSIC_SLATE_ACT_TOGGLE) {
        os->hw_state = (int8_t)(os->hw_state ^ 1);
        os->toggle_count++;
        if (immediate_reg)
            os->reg_state = os->hw_state;
        nanosic_slate_on_toggle_sent(st, now, FREQ);
    }
}

static void test_cold_boot_detached_or_folded(void) {
    /* msgpiowin32 loads in Slate (0); cold boot without keyboard or folded behind MUST NOT toggle! */
    NANOSIC_SLATE_STATE st;
    nanosic_slate_init(&st);
    MockMsgpio os = { .hw_state = 0, .reg_state = 0, .toggle_count = 0 };

    st.desired = 0;
    mock_step(&st, &os, 1 * FREQ, 1);
    assert(os.hw_state == 0);
    assert(os.toggle_count == 0);
    assert(st.synced == 0 && st.pending == -1);
    assert(!nanosic_slate_needs_sync(&st));

    /* Now attach/unfold keyboard -> exactly 1 toggle to Laptop (1) */
    st.desired = 1;
    mock_step(&st, &os, 2 * FREQ, 1);
    assert(os.hw_state == 1);
    assert(os.toggle_count == 1);
    assert(st.pending == 1);
    /* Watchdog readback confirms Laptop (1) without extra toggle */
    mock_step(&st, &os, 4 * FREQ, 1);
    assert(os.hw_state == 1);
    assert(os.toggle_count == 1);
    assert(st.synced == 1 && st.pending == -1);
    assert(!nanosic_slate_needs_sync(&st));

    /* Fold behind / detach -> exactly 1 toggle back to Slate (0) */
    st.desired = 0;
    mock_step(&st, &os, 5 * FREQ, 1);
    assert(os.hw_state == 0);
    assert(os.toggle_count == 2);
    mock_step(&st, &os, 7 * FREQ, 1);
    assert(os.hw_state == 0);
    assert(os.toggle_count == 2);
    assert(st.synced == 0 && st.pending == -1);

    printf("[PASS] test_cold_boot_detached_or_folded\n");
}

static void test_cold_boot_attached_unfolded(void) {
    /* msgpiowin32 loads in Slate (0), keyboard already attached & unfolded -> 1 toggle to Laptop (1) */
    NANOSIC_SLATE_STATE st;
    nanosic_slate_init(&st);
    MockMsgpio os = { .hw_state = 0, .reg_state = 0, .toggle_count = 0 };

    st.desired = 1;
    mock_step(&st, &os, 1 * FREQ, 0); /* registry lags behind toggle! */
    assert(os.hw_state == 1);
    assert(os.reg_state == 0);
    assert(os.toggle_count == 1);

    /* Multiple calls during 500 ms lag MUST NOT double-toggle */
    mock_step(&st, &os, 1 * FREQ + (200 * FREQ) / 1000, 0);
    mock_step(&st, &os, 1 * FREQ + (500 * FREQ) / 1000, 0);
    assert(os.hw_state == 1);
    assert(os.toggle_count == 1);

    /* Windows updates registry at +600 ms -> readback settles cleanly */
    os.reg_state = 1;
    mock_step(&st, &os, 1 * FREQ + (600 * FREQ) / 1000, 0);
    assert(os.hw_state == 1);
    assert(os.toggle_count == 1);
    assert(st.synced == 1 && st.pending == -1);
    assert(!nanosic_slate_needs_sync(&st));

    printf("[PASS] test_cold_boot_attached_unfolded (delayed readback)\n");
}

static void test_rapid_flip_and_missed_readback_timeout(void) {
    /* User unfolds (0->1), toggle sent, registry lags; user quickly folds back (1->0)
     * and registry NEVER reflects 1 (e.g. dropped/external event). Timeout MUST recover! */
    NANOSIC_SLATE_STATE st;
    nanosic_slate_init(&st);
    MockMsgpio os = { .hw_state = 0, .reg_state = 0, .toggle_count = 0 };

    st.desired = 1;
    mock_step(&st, &os, 10 * FREQ, 0); /* hw=1, reg still 0, pending=1, deadline=11.5s */
    assert(os.toggle_count == 1 && st.pending == 1);

    /* At 10.4s user folds back -> desired=0, but still inside pending window */
    st.desired = 0;
    mock_step(&st, &os, 10 * FREQ + (400 * FREQ) / 1000, 0);
    assert(os.toggle_count == 1); /* held off during lag window */

    /* Suppose registry finally catches up to 1 at 10.8s -> immediately sees mismatch (1 != 0) and toggles back! */
    os.reg_state = 1;
    mock_step(&st, &os, 10 * FREQ + (800 * FREQ) / 1000, 1);
    assert(os.hw_state == 0);
    assert(os.toggle_count == 2);
    mock_step(&st, &os, 12 * FREQ, 1);
    assert(st.synced == 0 && st.pending == -1);

    /* Now test genuine missed readback (registry stuck at 0 after toggle) -> 1500 ms timeout clears deadlock */
    st.desired = 1;
    mock_step(&st, &os, 20 * FREQ, 0); /* toggle #3, pending=1, deadline=21.5s, reg stuck at 0 */
    assert(os.toggle_count == 3 && st.pending == 1);
    mock_step(&st, &os, 21 * FREQ, 0); /* 1.0s < 1.5s: still waiting */
    assert(os.toggle_count == 3 && st.pending == 1);
    /* At 21.6s (> 1.5s deadline), pending expires and reconciles against reg_state (0 != 1) */
    mock_step(&st, &os, 21 * FREQ + (600 * FREQ) / 1000, 1);
    assert(os.toggle_count == 4);
    assert(st.pending == 1);

    printf("[PASS] test_rapid_flip_and_missed_readback_timeout\n");
}

static void test_resume_reconciliation_and_invalid_readback(void) {
    /* Tablet went to sleep in Laptop (1); user folded keyboard behind while asleep ->
     * on resume, Hall GPIO reads folded (desired=0), reset_for_resume forces fresh readback and 1 toggle! */
    NANOSIC_SLATE_STATE st;
    nanosic_slate_init(&st);
    MockMsgpio os = { .hw_state = 1, .reg_state = 1, .toggle_count = 0 };
    st.desired = 1;
    st.synced = 1;

    /* Invalid readback (-1 or 2) must never toggle */
    st.desired = 0;
    assert(nanosic_slate_decide(&st, -1, 1 * FREQ, FREQ) == NANOSIC_SLATE_ACT_NONE);
    assert(nanosic_slate_decide(&st,  2, 1 * FREQ, FREQ) == NANOSIC_SLATE_ACT_NONE);

    /* Resume: reset state, Hall GPIO refreshed -> desired=0, reg=1 -> toggles once to Slate (0) */
    nanosic_slate_reset_for_resume(&st);
    st.desired = 0;
    mock_step(&st, &os, 30 * FREQ, 1);
    assert(os.hw_state == 0);
    assert(os.toggle_count == 1);
    mock_step(&st, &os, 32 * FREQ, 1);
    assert(st.synced == 0 && st.pending == -1);

    /* Resume with OS already matching desired (e.g. cold boot was already Laptop, or OS preserved Slate) -> 0 toggles */
    nanosic_slate_reset_for_resume(&st);
    st.desired = 0;
    mock_step(&st, &os, 40 * FREQ, 1);
    assert(os.hw_state == 0);
    assert(os.toggle_count == 1);
    assert(st.synced == 0 && st.pending == -1);

    printf("[PASS] test_resume_reconciliation_and_invalid_readback\n");
}

static void test_steady_state_drift_and_stale_reg_self_heal(void) {
    /* Case A: Early boot read stale reg=1 -> synced=1, then win32k/msgpiowin32 resets reg=0!
     * Watchdog calls nanosic_slate_decide unconditionally -> detects drift and self-heals in 1 toggle! */
    NANOSIC_SLATE_STATE st;
    nanosic_slate_init(&st);
    MockMsgpio os = { .hw_state = 0, .reg_state = 1, .toggle_count = 0 };
    st.desired = 1;
    int act = nanosic_slate_decide(&st, os.reg_state, 1 * FREQ, FREQ);
    assert(act == NANOSIC_SLATE_ACT_NONE && st.synced == 1);

    /* win32k finishes initializing PNP0C60 to Slate (0) -> reg drops to 0 */
    os.reg_state = 0;
    act = nanosic_slate_decide(&st, os.reg_state, 3 * FREQ, FREQ);
    assert(act == NANOSIC_SLATE_ACT_TOGGLE);
    os.hw_state ^= 1;
    os.reg_state = os.hw_state;
    os.toggle_count++;
    nanosic_slate_on_toggle_sent(&st, 3 * FREQ, FREQ);
    assert(os.hw_state == 1 && os.reg_state == 1 && os.toggle_count == 1);
    act = nanosic_slate_decide(&st, os.reg_state, 5 * FREQ, FREQ);
    assert(act == NANOSIC_SLATE_ACT_NONE && st.synced == 1 && st.pending == -1);

    /* Case B: Detached cold boot where persisted SYSTEM hive has stale reg=1 while msgpiowin32 hw=0.
     * Toggle #1 flips hw 0->1 (reg stays 1); after 1500ms timeout, Toggle #2 flips hw 1->0 (converges!). */
    nanosic_slate_init(&st);
    os = (MockMsgpio){ .hw_state = 0, .reg_state = 1, .toggle_count = 0 };
    st.desired = 0;
    act = nanosic_slate_decide(&st, os.reg_state, 10 * FREQ, FREQ);
    assert(act == NANOSIC_SLATE_ACT_TOGGLE);
    os.hw_state ^= 1; /* 0 -> 1 */
    os.reg_state = os.hw_state; /* still 1 */
    os.toggle_count++;
    nanosic_slate_on_toggle_sent(&st, 10 * FREQ, FREQ);
    /* During 1500ms window, held off */
    assert(nanosic_slate_decide(&st, os.reg_state, 11 * FREQ, FREQ) == NANOSIC_SLATE_ACT_NONE);
    /* At +2.0s watchdog tick (> 1.5s deadline), pending expires and toggle #2 converges hw=0, reg=0! */
    act = nanosic_slate_decide(&st, os.reg_state, 12 * FREQ, FREQ);
    assert(act == NANOSIC_SLATE_ACT_TOGGLE);
    os.hw_state ^= 1; /* 1 -> 0 */
    os.reg_state = os.hw_state; /* 0 */
    os.toggle_count++;
    nanosic_slate_on_toggle_sent(&st, 12 * FREQ, FREQ);
    assert(os.hw_state == 0 && os.reg_state == 0 && os.toggle_count == 2);
    assert(nanosic_slate_decide(&st, os.reg_state, 14 * FREQ, FREQ) == NANOSIC_SLATE_ACT_NONE);
    assert(st.synced == 0 && st.pending == -1);

    printf("[PASS] test_steady_state_drift_and_stale_reg_self_heal\n");
}

int main(void) {
    test_cold_boot_detached_or_folded();
    test_cold_boot_attached_unfolded();
    test_rapid_flip_and_missed_readback_timeout();
    test_resume_reconciliation_and_invalid_readback();
    test_steady_state_drift_and_stale_reg_self_heal();
    printf("ALL 5 NanosicSlatePosture HOST SUITES PASSED!\n");
    return 0;
}
