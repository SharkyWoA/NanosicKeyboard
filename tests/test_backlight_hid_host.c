/*
 * test_backlight_hid_host.c - Host ASan+UBSan regression suite for
 * NanosicKeyboard v2 bridge ABI & WN8030 keyboard backlight HID feature 0x1F.
 */
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Minimal Windows/WDM stubs so NanosicBridge.h can be compiled standalone on host. */
#define NANOSIC_BRIDGE_HOST_TEST 1
#define DLLIMPORT
#define NTAPI
typedef uint32_t ULONG;
typedef uint16_t USHORT;
typedef uint8_t  UCHAR;
typedef uint8_t  BOOLEAN;
typedef int32_t  NTSTATUS;
typedef intptr_t LONG_PTR;
typedef void     VOID;
typedef void    *PVOID;
typedef void    *PDEVICE_OBJECT;
typedef void    *PIRP;
typedef void    *PKEVENT;
typedef void    *PIO_STATUS_BLOCK;
typedef int64_t *PLARGE_INTEGER;
typedef uint16_t *PWCHAR;
typedef struct _HID_READ_SLOT { int dummy; } HID_READ_SLOT;

#include "../src/NanosicBridge.h"

/* Mirror of HID Feature 0x1F validation/clamp contract in NanosicKeyboardHid.c / NanosicKeyboard.c */
#define STATUS_SUCCESS_HOST           ((NTSTATUS)0x00000000L)
#define STATUS_INVALID_PARAMETER_HOST ((NTSTATUS)0xC000000DL)
#define STATUS_BUFFER_TOO_SMALL_HOST  ((NTSTATUS)0xC0000023L)
#define STATUS_DEVICE_NOT_READY_HOST  ((NTSTATUS)0xC00000A3L)

typedef struct {
    uint8_t  backlight_level;
    uint32_t hw_writes;
    uint8_t  last_hw_level;
} MOCK_PARENT;

static NTSTATUS mock_set_backlight(PVOID ctx, uint8_t level) {
    MOCK_PARENT *p = (MOCK_PARENT *)ctx;
    if (!p) return STATUS_INVALID_PARAMETER_HOST;
    if (level > 100U) level = 100U;
    p->backlight_level = level;
    p->hw_writes++;
    p->last_hw_level = level;
    return STATUS_SUCCESS_HOST;
}

static NTSTATUS mock_get_backlight(PVOID ctx, uint8_t *level) {
    MOCK_PARENT *p = (MOCK_PARENT *)ctx;
    if (!p || !level) return STATUS_INVALID_PARAMETER_HOST;
    *level = p->backlight_level;
    return STATUS_SUCCESS_HOST;
}

static NTSTATUS sim_hid_set_feature_backlight(
    const NANOSIC_HID_BRIDGE *bridge,
    const uint8_t *buf,
    size_t len)
{
    if (!buf || len < 2U) return STATUS_BUFFER_TOO_SMALL_HOST;
    if (buf[0] != REPORT_ID_BACKLIGHT) return STATUS_INVALID_PARAMETER_HOST;
    if (buf[1] > 100U) return STATUS_INVALID_PARAMETER_HOST;
    if (!bridge || !bridge->set_backlight) return STATUS_DEVICE_NOT_READY_HOST;
    return bridge->set_backlight(bridge->parent_ctx, buf[1]);
}

static NTSTATUS sim_hid_get_feature_backlight(
    const NANOSIC_HID_BRIDGE *bridge,
    uint8_t *buf,
    size_t len)
{
    if (!buf || len < 2U) return STATUS_BUFFER_TOO_SMALL_HOST;
    if (buf[0] != REPORT_ID_BACKLIGHT) return STATUS_INVALID_PARAMETER_HOST;
    if (!bridge || !bridge->get_backlight) return STATUS_DEVICE_NOT_READY_HOST;
    uint8_t level = 0U;
    NTSTATUS st = bridge->get_backlight(bridge->parent_ctx, &level);
    if (st == STATUS_SUCCESS_HOST) {
        buf[1] = (level > 100U) ? 100U : level;
    }
    return st;
}

static void test_bridge_v1_v2_abi(void) {
    assert(NANOSIC_BRIDGE_VERSION_V1 == 1U);
    assert(NANOSIC_BRIDGE_VERSION == 2U);
    assert(NANOSIC_VENDOR_ID == 0x15D9U);
    assert(NANOSIC_PRODUCT_ID == 0x00A3U);
    assert(REPORT_ID_BACKLIGHT == 0x1FU);
    assert(NANOSIC_BRIDGE_V1_SIZE > 0U);
    assert(NANOSIC_BRIDGE_V1_SIZE < sizeof(NANOSIC_HID_BRIDGE));
    assert(sizeof(NANOSIC_HID_BRIDGE) - NANOSIC_BRIDGE_V1_SIZE == sizeof(void *));

    /* Simulated v1 parent response (only copies NANOSIC_BRIDGE_V1_SIZE bytes) */
    NANOSIC_HID_BRIDGE child_buf;
    memset(&child_buf, 0xA5, sizeof(child_buf));
    NANOSIC_HID_BRIDGE v1_parent;
    memset(&v1_parent, 0, sizeof(v1_parent));
    v1_parent.magic = NANOSIC_BRIDGE_MAGIC;
    v1_parent.version = NANOSIC_BRIDGE_VERSION_V1;
    v1_parent.set_backlight = mock_set_backlight;

    /* Child clears struct before v1 copy so get_backlight stays NULL */
    memset(&child_buf, 0, sizeof(child_buf));
    memcpy(&child_buf, &v1_parent, NANOSIC_BRIDGE_V1_SIZE);
    assert(child_buf.version == NANOSIC_BRIDGE_VERSION_V1);
    assert(child_buf.set_backlight == mock_set_backlight);
    assert(child_buf.get_backlight == NULL);

    uint8_t pkt[2] = { REPORT_ID_BACKLIGHT, 0U };
    assert(sim_hid_get_feature_backlight(&child_buf, pkt, sizeof(pkt)) == STATUS_DEVICE_NOT_READY_HOST);
    printf("[PASS] test_bridge_v1_v2_abi\n");
}

static void test_backlight_feature_roundtrip_and_bounds(void) {
    MOCK_PARENT parent = { .backlight_level = 40U, .hw_writes = 0U, .last_hw_level = 40U };
    NANOSIC_HID_BRIDGE bridge;
    memset(&bridge, 0, sizeof(bridge));
    bridge.magic = NANOSIC_BRIDGE_MAGIC;
    bridge.version = NANOSIC_BRIDGE_VERSION;
    bridge.parent_ctx = &parent;
    bridge.set_backlight = mock_set_backlight;
    bridge.get_backlight = mock_get_backlight;

    /* Initial readback matches driver cold-boot default (40%) */
    uint8_t pkt[2] = { REPORT_ID_BACKLIGHT, 0U };
    assert(sim_hid_get_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_SUCCESS_HOST);
    assert(pkt[1] == 40U);

    /* Valid levels: 0, 20, 70, 100 */
    const uint8_t levels[] = { 0U, 20U, 70U, 100U, 40U };
    for (size_t i = 0; i < sizeof(levels); i++) {
        pkt[0] = REPORT_ID_BACKLIGHT;
        pkt[1] = levels[i];
        assert(sim_hid_set_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_SUCCESS_HOST);
        pkt[1] = 0xFFU;
        assert(sim_hid_get_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_SUCCESS_HOST);
        assert(pkt[1] == levels[i]);
        assert(parent.last_hw_level == levels[i]);
    }
    assert(parent.hw_writes == 5U);

    /* Out-of-range (>100) MUST be rejected without mutating hardware state */
    pkt[0] = REPORT_ID_BACKLIGHT;
    pkt[1] = 101U;
    assert(sim_hid_set_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_INVALID_PARAMETER_HOST);
    pkt[1] = 255U;
    assert(sim_hid_set_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_INVALID_PARAMETER_HOST);
    assert(parent.hw_writes == 5U);
    assert(parent.backlight_level == 40U);

    /* Truncated buffer (<2 bytes) MUST be rejected */
    assert(sim_hid_set_feature_backlight(&bridge, pkt, 1U) == STATUS_BUFFER_TOO_SMALL_HOST);
    assert(sim_hid_get_feature_backlight(&bridge, pkt, 1U) == STATUS_BUFFER_TOO_SMALL_HOST);

    /* Direct parent set_backlight still clamps >100 defensively */
    assert(mock_set_backlight(&parent, 200U) == STATUS_SUCCESS_HOST);
    assert(parent.backlight_level == 100U);
    printf("[PASS] test_backlight_feature_roundtrip_and_bounds\n");
}

int main(void) {
    test_bridge_v1_v2_abi();
    test_backlight_feature_roundtrip_and_bounds();
    printf("ALL 2 backlight_hid HOST SUITES PASSED!\n");
    return 0;
}
