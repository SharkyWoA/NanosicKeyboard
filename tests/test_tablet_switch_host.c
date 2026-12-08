/*
 * test_tablet_switch_host.c - Host ASan+UBSan regression suite for
 * tools/tablet-switch/src/tablet_switch_logic.h.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "../tools/tablet-switch/src/tablet_switch_logic.h"

static void test_target_icon_px_scaling(void) {
    assert(ts_target_icon_px(96u)  == 75);
    assert(ts_target_icon_px(144u) == 113);
    assert(ts_target_icon_px(192u) == 150);
    assert(ts_target_icon_px(240u) == 188);
    /* Clamping out-of-range DPI inputs */
    assert(ts_target_icon_px(0u)   == 75);
    assert(ts_target_icon_px(960u) == 375);
    printf("[PASS] test_target_icon_px_scaling\n");
}

static void test_icon_spacing_pollution_detection(void) {
    /* Standard Windows 11 desktop spacing at 200% DPI (192): clean */
    assert(ts_is_icon_spacing_polluted(1, -1128, -1128, 1, 150, 150, 192u) == 0);
    assert(ts_is_icon_spacing_polluted(1, -1125, -1125, 1, 150, 150, 192u) == 0);

    /* Stretched Tablet-mode pollution (-1800 / 240px @ 192 DPI): polluted */
    assert(ts_is_icon_spacing_polluted(1, -1800, -1800, 1, 240, 240, 192u) == 1);
    /* Registry polluted even if live metrics not yet updated */
    assert(ts_is_icon_spacing_polluted(1, -1800, -1128, 1, 150, 150, 192u) == 1);
    /* Live metrics polluted even if registry missing */
    assert(ts_is_icon_spacing_polluted(0, 0, 0, 1, 240, 240, 192u) == 1);
    /* Abnormally crushed spacing (-480): polluted */
    assert(ts_is_icon_spacing_polluted(1, -480, -480, 1, 64, 64, 192u) == 1);

    printf("[PASS] test_icon_spacing_pollution_detection\n");
}

static void test_posture_policy_and_toggle_guard(void) {
    /* Policy mapping */
    assert(ts_desired_slate_for_policy(TS_POLICY_DESKTOP, 0, 0) == 1);
    assert(ts_desired_slate_for_policy(TS_POLICY_TABLET,  0, 1) == 0);
    assert(ts_desired_slate_for_policy(TS_POLICY_AUTO,    0, 1) == -1);
    assert(ts_desired_slate_for_policy(TS_POLICY_AUTO,    1, 1) == 1);
    assert(ts_desired_slate_for_policy(TS_POLICY_AUTO,    1, 0) == 0);

    /* Toggle guard prevents double-toggle during Windows registry readback lag */
    TS_TOGGLE_GUARD g;
    ts_guard_init(&g);

    /* Already matching -> no toggle */
    assert(ts_should_send_toggle(&g, 1, 1, 0, 1000ULL) == 0);

    /* Mismatch -> send 1 toggle */
    assert(ts_should_send_toggle(&g, 1, 0, 0, 1000ULL) == 1);
    ts_guard_on_toggle_sent(&g, 0, 1000ULL);

    /* Registry lags at 1 during 1500 ms window -> MUST NOT double-toggle */
    assert(ts_should_send_toggle(&g, 1, 0, 0, 1400ULL) == 0);
    assert(ts_should_send_toggle(&g, 1, 0, 0, 2400ULL) == 0);

    /* Registry catches up -> guard clears and skips redundant toggle */
    assert(ts_should_send_toggle(&g, 0, 0, 0, 2450ULL) == 0);
    assert(g.pending_target == -1);

    /* Timeout (>1500 ms) clears stuck pending guard so retries succeed */
    assert(ts_should_send_toggle(&g, 0, 1, 0, 5000ULL) == 1);
    ts_guard_on_toggle_sent(&g, 1, 5000ULL);
    assert(ts_should_send_toggle(&g, 0, 1, 0, 6600ULL) == 1);

    /* Explicit user force overrides pending window */
    ts_guard_on_toggle_sent(&g, 1, 7000ULL);
    assert(ts_should_send_toggle(&g, 0, 1, 1, 7100ULL) == 1);

    printf("[PASS] test_posture_policy_and_toggle_guard\n");
}

int main(void) {
    test_target_icon_px_scaling();
    test_icon_spacing_pollution_detection();
    test_posture_policy_and_toggle_guard();
    printf("ALL 3 tablet_switch HOST SUITES PASSED!\n");
    return 0;
}
