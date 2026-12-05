/*
 * WinNanosicKeyboard.c - Mainline-grade Interrupt-Driven Nanosic WN8030
 * Magnetic POGO Keyboard, Consumer Keys, Precision Touchpad & Backlight
 * HIDClass Minidriver for Xiaomi Pad 6S Pro (sheng, Windows 11 ARM64).
 *
 * Protocol verified directly against ianchb/sm8550-mainline (sheng-7.3.6)
 * drivers/hid/hid-nanosic-wn8030.c:
 *   - I2C9 @ 0x4C, 68-byte bulk read at reg 0x4C, 66-byte bulk write at reg 0x5C
 *   - Packet header: buf[0] == 0x57, buf[2] != 0x00, Report ID = buf[3]
 *     - 0x05: Keyboard (9 bytes) + Caps Lock LED output report
 *     - 0x06: Consumer Control (3 bytes)
 *     - 0x19: Precision Touchpad (21 bytes, 3 simultaneous contacts, 3047x2031)
 *     - 0x22/Vendor: Keyboard attach/detach (0x38 0x80 0xA2), hinge accel
 *   - ZERO POLLING: driven strictly by IoConnectInterruptEx (GPIO 62 IRQ).
 */
#include <string.h>
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_qup_clocks.h"
#include "win_file_log.h"
#include "GeniI2c.h"
#include "QcomRpmh.h"
#include "TouchBoard.h"
#include "Wn8030.h"
#include "QcomDevAuth.h"

#define NANOSIC_CMD_DB_BASE     0x81C60000ULL
#define NANOSIC_CMD_DB_SIZE     0x20000U
#define NANOSIC_RSC_SIZE        0x10000U
#define NANOSIC_TCS_BASE        0xD00U
#define NANOSIC_TCS_INDEX       2U
#define NANOSIC_QUP2_SE1_RCG    0x1E148U
#define NANOSIC_FIRMWARE_TAG    0x464B4E57U
#define NANOSIC_EVENT_INPUT     0x01U
#define NANOSIC_EVENT_LED       0x02U
#define NANOSIC_EVENT_BACKLIGHT 0x04U
#define NANOSIC_EVENT_HALL      0x08U
#define NANOSIC_EVENT_KEEPALIVE 0x10U
#define NANOSIC_EVENT_RESUME    0x20U
#define NANOSIC_EVENT_SYNC      0x40U
#define NANOSIC_EVENT_WATCHDOG  0x80U
#define NANOSIC_EVENT_AUTH_TOKEN 0x100U

/* GUID_LOW_POWER_EPOCH = {81cd32e0-7833-44f3-8737-7081f38d1f70} */
static const uint8_t kGuidLowPowerEpoch[16] = {
    0xE0, 0x32, 0xCD, 0x81, 0x33, 0x78, 0xF3, 0x44,
    0x87, 0x37, 0x70, 0x81, 0xF3, 0x8D, 0x1F, 0x70
};

#define NANOSIC_VENDOR_ID       0x15D9U
#define NANOSIC_PRODUCT_ID      0x00A3U

#define REPORT_ID_KEYBOARD      0x05U
#define REPORT_ID_CONSUMER      0x06U
#define REPORT_ID_TOUCHPAD      0x19U
#define REPORT_ID_MOUSE         0x1AU
#define REPORT_ID_PTP_CAPS      0x1BU
#define REPORT_ID_PTP_SELECTIVE 0x1CU
#define REPORT_ID_PTP_THQA      0x1DU
#define REPORT_ID_PTP_MODE      0x1EU
#define REPORT_ID_VENDOR_PKT    0x22U

#define PTP_INPUT_MODE_MOUSE    0x00U
#define PTP_INPUT_MODE_PTP      0x03U

#pragma pack(push, 1)
typedef struct _NANOSIC_PTP_FINGER {
    uint8_t  flags;         /* bit 0 = confidence, bit 1 = tip switch */
    uint8_t  contact_id;
    uint16_t x;             /* 0 .. 3047 */
    uint16_t y;             /* 0 .. 2031 (top-left origin) */
} NANOSIC_PTP_FINGER;

typedef struct _NANOSIC_PTP_REPORT {
    uint8_t            report_id;     /* 0x19 */
    NANOSIC_PTP_FINGER fingers[WN8030_TOUCHPAD_FINGERS];
    uint16_t           scan_time;     /* 100 us units */
    uint8_t            contact_count; /* 0 .. 3 */
    uint8_t            buttons;       /* bit 0 = clickpad button 1 */
} NANOSIC_PTP_REPORT;
#pragma pack(pop)

_Static_assert(sizeof(NANOSIC_PTP_REPORT) == 23U, "NANOSIC_PTP_REPORT size mismatch");

static const uint8_t g_PtpThqaBlob[256] = {
    0xFC, 0x28, 0xFE, 0x84, 0x40, 0xCB, 0x9A, 0x87, 0x0D, 0xBE, 0x57, 0x3C, 0xB6, 0x70, 0x09, 0x88,
    0x07, 0x97, 0x2D, 0x2B, 0xE3, 0x38, 0x34, 0xB6, 0x6C, 0xED, 0xB0, 0xF7, 0xE5, 0x9C, 0xF6, 0xC2,
    0x2E, 0x84, 0x1B, 0xE8, 0xB4, 0x51, 0x78, 0x43, 0x1F, 0x28, 0x4B, 0x7C, 0x2D, 0x53, 0xAF, 0xFC,
    0x47, 0x70, 0x1B, 0x59, 0x6F, 0x74, 0x43, 0xC4, 0xF3, 0x47, 0x18, 0x53, 0x1A, 0xA2, 0xA1, 0x71,
    0xC7, 0x95, 0x0E, 0x31, 0x55, 0x21, 0xD3, 0xB5, 0x1E, 0xE9, 0x0C, 0xBA, 0xEC, 0xB8, 0x89, 0x19,
    0x3E, 0xB3, 0xAF, 0x75, 0x81, 0x9D, 0x53, 0xB9, 0x41, 0x57, 0xF4, 0x6D, 0x39, 0x25, 0x29, 0x7C,
    0x87, 0xD9, 0xB4, 0x98, 0x45, 0x7D, 0xA7, 0x26, 0x9C, 0x65, 0x3B, 0x85, 0x68, 0x89, 0xD7, 0x3B,
    0xBD, 0xFF, 0x14, 0x67, 0xF2, 0x2B, 0xF0, 0x2A, 0x41, 0x54, 0xF0, 0xFD, 0x2C, 0x66, 0x7C, 0xF8,
    0xC0, 0x8F, 0x33, 0x13, 0x03, 0xF1, 0xD3, 0xC1, 0x0B, 0x89, 0xD9, 0x1B, 0x62, 0xCD, 0x51, 0xB7,
    0x80, 0xB8, 0xAF, 0x3A, 0x10, 0xC1, 0x8A, 0x5B, 0xE8, 0x8A, 0x56, 0xF0, 0x8C, 0xAA, 0xFA, 0x35,
    0xE9, 0x42, 0xC4, 0xD8, 0x55, 0xC3, 0x38, 0xCC, 0x2B, 0x53, 0x5C, 0x69, 0x52, 0xD5, 0xC8, 0x73,
    0x02, 0x38, 0x7C, 0x73, 0xB6, 0x41, 0xE7, 0xFF, 0x05, 0xD8, 0x2B, 0x79, 0x9A, 0xE2, 0x34, 0x60,
    0x8F, 0xA3, 0x32, 0x1F, 0x09, 0x78, 0x62, 0xBC, 0x80, 0xE3, 0x0F, 0xBD, 0x65, 0x20, 0x08, 0x13,
    0xC1, 0xE2, 0xEE, 0x53, 0x2D, 0x86, 0x7E, 0xA7, 0x5A, 0xC5, 0xD3, 0x7D, 0x98, 0xBE, 0x31, 0x48,
    0x1F, 0xFB, 0xDA, 0xAF, 0xA2, 0xA8, 0x6A, 0x89, 0xD6, 0xBF, 0xF2, 0xD3, 0x32, 0x2A, 0x9A, 0xE4,
    0xCF, 0x17, 0xB7, 0xB8, 0xF4, 0xE1, 0x33, 0x08, 0x24, 0x8B, 0xC4, 0x43, 0xA5, 0xE5, 0x24, 0xC2
};

#define PTP_FINGER_ITEM \
    0x05, 0x0D, 0x09, 0x22, 0xA1, 0x02, /* Usage Page (Digitizer), Usage (Finger), Collection (Logical) */ \
    0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45, 0x01, 0x55, 0x00, 0x65, 0x00, \
    0x75, 0x01, 0x95, 0x01, \
    0x09, 0x47, 0x81, 0x02,             /*   Confidence (1 bit) */ \
    0x09, 0x42, 0x81, 0x02,             /*   Tip Switch (1 bit) */ \
    0x75, 0x06, 0x95, 0x01, 0x81, 0x03, /*   Padding (6 bits) */ \
    0x09, 0x51, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x35, 0x00, 0x46, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, /* Contact ID */ \
    0x05, 0x01, 0x55, 0x0D, 0x65, 0x13, /*   Generic Desktop, UnitExp -3, English Linear (0.001 in) */ \
    0x09, 0x30, 0x15, 0x00, 0x26, 0xE7, 0x0B, 0x35, 0x00, 0x46, 0x61, 0x0E, 0x75, 0x10, 0x95, 0x01, 0x81, 0x02, /* X: 0..3047, 3.681 in */ \
    0x09, 0x31, 0x15, 0x00, 0x26, 0xEF, 0x07, 0x35, 0x00, 0x46, 0x89, 0x08, 0x75, 0x10, 0x95, 0x01, 0x81, 0x02, /* Y: 0..2031, 2.185 in */ \
    0x55, 0x00, 0x65, 0x00, \
    0xC0

/* Combined HID Report Descriptor:
 *   1. Keyboard (0x05)
 *   2. Consumer Control (0x06)
 *   3. Windows 11 WHLK Precision Touchpad (0x19 input + 0x1B/0x1C/0x1D features)
 *   4. Precision Touchpad Configuration TLC (0x1E Input Mode feature)
 *   5. Standard Relative HID Mouse Fallback (0x1A input, 2-finger scroll + click)
 */
static const uint8_t g_NanosicReportDesc[] = {
    /* ---- Collection 1: Keyboard (Report ID 0x05) ---- */
    0x05, 0x01,        /* Usage Page (Generic Desktop Ctrls) */
    0x09, 0x06,        /* Usage (Keyboard) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, REPORT_ID_KEYBOARD,
    0x05, 0x07,        /*   Usage Page (Kbrd/Keypad) */
    0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08,
    0x81, 0x02,        /*   Input (Modifiers) */
    0x81, 0x03,        /*   Input (Reserved) */
    0x95, 0x05, 0x05, 0x08,
    0x19, 0x01, 0x29, 0x05,
    0x91, 0x02,        /*   Output (LEDs: Num/Caps/Scroll/Compose/Kana) */
    0x95, 0x01, 0x75, 0x03,
    0x91, 0x01,        /*   Output (Padding) */
    0x95, 0x06, 0x75, 0x08,
    0x15, 0x00, 0x26, 0xA4, 0x00,
    0x05, 0x07, 0x19, 0x00, 0x2A, 0xA4, 0x00,
    0x81, 0x00,        /*   Input (6-key array) */
    0xC0,

    /* ---- Collection 2: Consumer Control (Report ID 0x06) ---- */
    0x05, 0x0C,        /* Usage Page (Consumer) */
    0x09, 0x01,        /* Usage (Consumer Control) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, REPORT_ID_CONSUMER,
    0x19, 0x00, 0x2A, 0xFF, 0x02,
    0x15, 0x00, 0x26, 0xFF, 0x02,
    0x75, 0x10, 0x95, 0x01,
    0x81, 0x00,        /*   Input (16-bit Consumer usage) */
    0xC0,

    /* ---- Collection 3: Windows Precision Touchpad (Report ID 0x19) ---- */
    0x05, 0x0D,        /* Usage Page (Digitizer) */
    0x09, 0x05,        /* Usage (Touch Pad) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, REPORT_ID_TOUCHPAD,
    PTP_FINGER_ITEM,
    PTP_FINGER_ITEM,
    PTP_FINGER_ITEM,
    /* Scan Time (16-bit, 100 us units) */
    0x05, 0x0D,
    0x55, 0x0C,        /*   Unit Exponent (-4) */
    0x66, 0x01, 0x10,  /*   Unit (Seconds) */
    0x15, 0x00, 0x27, 0xFF, 0xFF, 0x00, 0x00,
    0x35, 0x00, 0x47, 0xFF, 0xFF, 0x00, 0x00,
    0x75, 0x10, 0x95, 0x01,
    0x09, 0x56,        /*   Usage (Scan Time) */
    0x81, 0x02,
    0x55, 0x00, 0x65, 0x00,
    /* Contact Count (8-bit) */
    0x09, 0x54,
    0x15, 0x00, 0x25, 0x03, 0x35, 0x00, 0x45, 0x03,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x02,
    /* Clickpad Button 1 (1 bit) + 7-bit pad */
    0x05, 0x09, 0x09, 0x01,
    0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45, 0x01,
    0x75, 0x01, 0x95, 0x01,
    0x81, 0x02,
    0x75, 0x07, 0x95, 0x01,
    0x81, 0x03,
    /* Feature Report 0x1B: Contact Count Maximum (4 bits) + Button Type (1 bit) + 3-bit pad */
    0x85, REPORT_ID_PTP_CAPS,
    0x05, 0x0D,
    0x09, 0x55,        /*   Contact Count Maximum */
    0x15, 0x00, 0x25, 0x0F, 0x35, 0x00, 0x45, 0x0F,
    0x75, 0x04, 0x95, 0x01,
    0xB1, 0x02,
    0x09, 0x59,        /*   Pad Type / Button Type (0 = ClickPad) */
    0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45, 0x01,
    0x75, 0x01, 0x95, 0x01,
    0xB1, 0x02,
    0x75, 0x03, 0x95, 0x01,
    0xB1, 0x03,
    /* Feature Report 0x1C: Selective Reporting (Surface Switch + Button Switch) */
    0x85, REPORT_ID_PTP_SELECTIVE,
    0x09, 0x57,        /*   Surface Switch */
    0x09, 0x58,        /*   Button Switch */
    0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x02,
    0xB1, 0x02,
    0x75, 0x06, 0x95, 0x01,
    0xB1, 0x03,
    /* Feature Report 0x1D: Windows PTP THQA Certification Blob (256 bytes) */
    0x85, REPORT_ID_PTP_THQA,
    0x06, 0x00, 0xFF,  /*   Usage Page (Vendor Defined 0xFF00) */
    0x09, 0xC5,        /*   Usage (0xC5) */
    0x15, 0x00, 0x26, 0xFF, 0x00,
    0x75, 0x08, 0x96, 0x00, 0x01, /* Report Count (256) */
    0xB1, 0x02,
    0xC0,

    /* ---- Collection 4: Precision Touchpad Configuration (Report ID 0x1E) ---- */
    0x05, 0x0D,        /* Usage Page (Digitizer) */
    0x09, 0x0E,        /* Usage (Configuration) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, REPORT_ID_PTP_MODE,
    0x09, 0x23,        /*   Usage (Device Settings) */
    0xA1, 0x02,        /*   Collection (Logical) */
    0x09, 0x52,        /*     Usage (Input Mode) */
    0x15, 0x00, 0x25, 0x0A,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,        /*     Feature (Data,Var,Abs) */
    0xC0,
    0xC0,

    /* ---- Collection 5: Standard Relative Mouse Fallback (Report ID 0x1A) ---- */
    0x05, 0x01,        /* Usage Page (Generic Desktop) */
    0x09, 0x02,        /* Usage (Mouse) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, REPORT_ID_MOUSE,
    0x09, 0x01,        /*   Usage (Pointer) */
    0xA1, 0x00,        /*   Collection (Physical) */
    0x05, 0x09, 0x19, 0x01, 0x29, 0x02,
    0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x02,
    0x81, 0x02,        /*     Buttons 1..2 */
    0x75, 0x06, 0x95, 0x01,
    0x81, 0x03,        /*     Padding (6 bits) */
    0x05, 0x01,
    0x09, 0x30, 0x09, 0x31, /* X, Y */
    0x16, 0x01, 0x80,  /*     Logical Min (-32767) */
    0x26, 0xFF, 0x7F,  /*     Logical Max (32767) */
    0x75, 0x10, 0x95, 0x02,
    0x81, 0x06,        /*     Input (Data,Var,Rel) */
    0x09, 0x38,        /*     Wheel */
    0x15, 0x81, 0x25, 0x7F, /* Logical Min (-127), Max (127) */
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x06,        /*     Input (Data,Var,Rel) */
    0x05, 0x0C, 0x0A, 0x38, 0x02, /* AC Pan (Horizontal Wheel) */
    0x81, 0x06,        /*     Input (Data,Var,Rel) */
    0xC0,
    0xC0
};

static const HID_DESCRIPTOR g_NanosicHidDesc = {
    sizeof(HID_DESCRIPTOR), 0x21, 0x0100, 0x00, 0x01,
    { { 0x22, (USHORT)sizeof(g_NanosicReportDesc) } }
};

typedef struct _NANOSIC_EXT {
    volatile void *gcc_va;
    volatile void *tlmm_va;
    volatile void *gicd_va;
    volatile void *i2c_va;
    GeniI2c        bus;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    PIO_WORKITEM   work_item;
    HID_READ_SLOT  read;
    EX_RUNDOWN_REF work_rundown;
    volatile ULONG work_events;
    volatile ULONG pending_irqs;
    volatile LONG  started;
    volatile LONG  work_queued;
    volatile LONG  in_d3;
    volatile LONG  in_s0ix;
    volatile LONG  stopping;
    KEVENT         stop_ev;
    PVOID          keepalive_thread;
    PVOID          lpe_reg;
    volatile ULONG irq_count;
    volatile ULONG kbd_frames;
    volatile ULONG tp_frames;
    volatile ULONG dropped_no_irp;
    volatile ULONG keepalive_count;
    volatile ULONG unstuck_count;
    volatile ULONG recover_count;
    volatile ULONG stray_isr_count;
    volatile ULONG gic_heal_count;
    volatile uint32_t last_stray_pin;
    uint32_t       saved_gic_prio;
    ULONG          last_ka_irq_count;
    ULONG          ka_log_count;
    ULONG          unstuck_log_count;
    ULONG          consec_i2c_err;
    ULONG          i2c_err_logs;
    BOOLEAN        keyboard_attached;
    uint8_t        backlight_level;
    BOOLEAN        capslock_on;
    volatile LONG  lid_closed;
    volatile LONG  tablet_mode;
    volatile LONG  input_enabled;         /* Linux hid-nanosic-wn8030: !lid_closed && !tablet_mode */
    PCALLBACK_OBJECT hall_cb_obj;
    PVOID          hall_cb_reg;
    PCALLBACK_OBJECT kbd_pub_cb;          /* \\Callback\\WinShengKbdPlugin -> QcomAudio XM_BATT_KEYBOARD_PLUGIN */
    PCALLBACK_OBJECT kbd_req_cb;          /* \\Callback\\WinShengKbdReq resync query from QcomAudio */
    PVOID          kbd_req_reg;
    volatile uint8_t input_mode;          /* 0 = Mouse (0x1A), 3 = Windows PTP (0x19) */
    volatile uint8_t selective_reporting; /* bit 0 = surface, bit 1 = button */
    struct wn8030_pointer pointer;
    NANOSIC_PTP_FINGER prev_ptp[WN8030_TOUCHPAD_FINGERS];
    uint8_t        prev_ptp_count;
    uint8_t        prev_ptp_buttons;
    /* Xiaomi MiAuth offline authentication (WN8012 <-> QTEE devauth.mbn + UFS RPMB) */
    KEVENT         auth_wake_ev;
    PVOID          auth_thread;
    uint8_t        auth_uid[WN8030_AUTH_UID_BYTES];
    BOOLEAN        auth_uid_valid;
    uint8_t        auth_req_uid[WN8030_AUTH_UID_BYTES];
    uint8_t        auth_req_challenge[WN8030_AUTH_CHALLENGE_BYTES];
    uint8_t        auth_token[WN8030_AUTH_TOKEN_BYTES];
    volatile ULONG auth_req_gen;
    volatile LONG  auth_busy;
    volatile ULONG auth_token_ready;
    ULONG          auth_req_epoch;
    ULONG          auth_epoch;
    volatile ULONG auth_req_count;
    volatile ULONG auth_ok_count;
    volatile ULONG auth_err_count;
    ULONG          auth_log_count;
} NANOSIC_EXT;

static NANOSIC_EXT *get_ext(PDEVICE_OBJECT Dev) {
    return (NANOSIC_EXT *)((HID_DEVICE_EXTENSION *)Dev->DeviceExtension)->MiniDeviceExtension;
}

static volatile void *nanosic_map(uint64_t address, size_t size) {
    PHYSICAL_ADDRESS physical = { .QuadPart = (LONGLONG)address };
    return MmMapIoSpace(physical, size, MmNonCached);
}

static uint32_t nanosic_reg_read(void *ctx, uint32_t offset) {
    return mmio_read32(ctx, offset);
}

static void nanosic_reg_write(void *ctx, uint32_t offset, uint32_t value) {
    mmio_write32(ctx, offset, value);
}

static void nanosic_delay_us(unsigned us) {
    KeStallExecutionProcessor(us);
}

static void nanosic_ensure_bus_idle(NANOSIC_EXT *ext) {
    if (!ext || !ext->i2c_va) return;
    if (ext->bus.phase != GeniIdle || (mmio_read32(ext->i2c_va, GENI_STATUS) & GENI_M_CMD_ACTIVE)) {
        geni_i2c_recover(&ext->bus, nanosic_delay_us);
    }
}

static BOOLEAN nanosic_wait_transfer(GeniI2c *bus) {
    for (unsigned phase = 0; phase < 3; ++phase) {
        for (unsigned i = 0; i < (phase == 0 ? 10000U : 100U); ++i) {
            int result = geni_i2c_poll(bus);
            if (result != GeniPending) {
                if (result == GeniDone)
                    return TRUE;
                geni_i2c_recover(bus, nanosic_delay_us);
                return FALSE;
            }
            KeStallExecutionProcessor(5);
        }
        if (geni_i2c_timeout(bus) != GeniPending)
            break;
    }
    geni_i2c_recover(bus, nanosic_delay_us);
    return FALSE;
}

static BOOLEAN nanosic_write_buffer(NANOSIC_EXT *ext, const uint8_t *data, uint32_t length) {
    nanosic_ensure_bus_idle(ext);
    return geni_i2c_start_write_buffer(&ext->bus, data, length) == 0 && nanosic_wait_transfer(&ext->bus);
}

static BOOLEAN nanosic_rom_write(NANOSIC_EXT *ext, uint8_t value) {
    nanosic_ensure_bus_idle(ext);
    return geni_i2c_start_write(&ext->bus, WN8030_REG_WRITE, value) == 0 && nanosic_wait_transfer(&ext->bus);
}

static int nanosic_rom_query(NANOSIC_EXT *ext, uint8_t command) {
    if (!nanosic_rom_write(ext, command))
        return -1;
    nanosic_ensure_bus_idle(ext);
    if (geni_i2c_start_read(&ext->bus, WN8030_REG_WRITE) || !nanosic_wait_transfer(&ext->bus))
        return -1;
    return ext->bus.data;
}

static BOOLEAN nanosic_write_cmd(NANOSIC_EXT *ext, uint8_t command, uint8_t value) {
    uint8_t frame[1 + WN8030_COMMAND_BYTES];
    uint32_t size = wn8030_control(frame, command, &value, 1);
    return size ? nanosic_write_buffer(ext, frame, size) : FALSE;
}

static void nanosic_set_indicator_led(NANOSIC_EXT *ext, uint8_t state) {
    nanosic_write_cmd(ext, 0x2EU, state);
}

static void nanosic_set_backlight(NANOSIC_EXT *ext, uint8_t brightness) {
    if (brightness > 100U) brightness = 100U;
    nanosic_write_cmd(ext, 0x23U, brightness);
}

static void nanosic_set_touchpad(NANOSIC_EXT *ext, BOOLEAN enable) {
    nanosic_write_cmd(ext, 0x21U, enable ? 1U : 0U);
}

static BOOLEAN nanosic_complete_hid_report(NANOSIC_EXT *ext, const uint8_t *src, size_t len) {
    PIRP irp = hid_take_read(&ext->read, FALSE);
    if (!irp) {
        __atomic_fetch_add(&ext->dropped_no_irp, 1U, __ATOMIC_RELAXED);
        return FALSE;
    }
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(irp);
    ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
    if (irp->UserBuffer && out_len >= len) {
        uint8_t *dst = (uint8_t *)irp->UserBuffer;
        for (size_t i = 0; i < len; i++) dst[i] = src[i];
        irp->IoStatus.Status = STATUS_SUCCESS;
        irp->IoStatus.Information = len;
    } else {
        irp->IoStatus.Status = STATUS_BUFFER_TOO_SMALL;
        irp->IoStatus.Information = 0;
    }
    IoCompleteRequest(irp, IO_NO_INCREMENT);
    return TRUE;
}

static void nanosic_append_str(char *dst, size_t *pos, size_t cap, const char *s) {
    while (*s && *pos + 1 < cap) dst[(*pos)++] = *s++;
}

static void nanosic_emit_touchpad(NANOSIC_EXT *ext, const uint8_t raw[WN8030_TOUCHPAD_REPORT]) {
    uint8_t tp[WN8030_TOUCHPAD_REPORT];
    wn8030_touchpad_report(raw, tp);

    uint8_t mode = __atomic_load_n(&ext->input_mode, __ATOMIC_ACQUIRE);
    __atomic_fetch_add(&ext->tp_frames, 1U, __ATOMIC_RELAXED);

    if (mode == PTP_INPUT_MODE_PTP) {
        uint8_t sel = __atomic_load_n(&ext->selective_reporting, __ATOMIC_ACQUIRE);
        NANOSIC_PTP_REPORT ptp;
        for (size_t i = 0; i < sizeof(ptp); i++) ((uint8_t *)&ptp)[i] = 0;
        ptp.report_id = REPORT_ID_TOUCHPAD;
        ptp.scan_time = hid_scan_time_100us();
        ptp.buttons = (sel & 0x02U) ? ((tp[1] & 0x01U) ? 1U : 0U) : 0U;

        uint8_t active_n = 0;
        uint8_t out_n = 0;
        if (sel & 0x01U) {
            for (uint32_t f = 0; f < WN8030_TOUCHPAD_FINGERS && active_n < WN8030_TOUCHPAD_FINGERS; ++f) {
                const uint8_t *p = tp + 2U + 6U * f;
                if (!(p[0] & 0x01U))
                    continue;
                uint16_t x = (uint16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
                uint16_t y_flip = (uint16_t)((uint16_t)p[4] | ((uint16_t)p[5] << 8));
                if (x > WN8030_TOUCHPAD_X_MAX) x = WN8030_TOUCHPAD_X_MAX;
                /* Restore top-left origin (0 at hinge/top, Y_MAX at user/bottom) for Windows PTP */
                uint16_t y = (y_flip <= WN8030_TOUCHPAD_Y_MAX) ? (uint16_t)(WN8030_TOUCHPAD_Y_MAX - y_flip) : 0U;
                ptp.fingers[out_n].flags = (uint8_t)(((p[0] & 0x04U) ? 0x01U : 0x00U) | 0x02U); /* Conf | Tip */
                ptp.fingers[out_n].contact_id = p[1];
                ptp.fingers[out_n].x = x;
                ptp.fingers[out_n].y = y;
                out_n++;
                active_n++;
            }
        }
        /* Append explicit lift-off (Confidence=1, Tip=0) for any previously active contact now gone */
        for (uint8_t p = 0; p < ext->prev_ptp_count && out_n < WN8030_TOUCHPAD_FINGERS; ++p) {
            uint8_t pid = ext->prev_ptp[p].contact_id;
            BOOLEAN still_down = FALSE;
            for (uint8_t i = 0; i < active_n; ++i) {
                if (ptp.fingers[i].contact_id == pid) { still_down = TRUE; break; }
            }
            if (!still_down) {
                ptp.fingers[out_n] = ext->prev_ptp[p];
                ptp.fingers[out_n].flags = 0x01U; /* Confidence=1, Tip=0 = clean lift */
                out_n++;
            }
        }

        if (out_n == 0 && ptp.buttons == ext->prev_ptp_buttons)
            return;
        ptp.contact_count = out_n;
        if (nanosic_complete_hid_report(ext, (const uint8_t *)&ptp, sizeof(ptp))) {
            ext->prev_ptp_count = active_n;
            for (uint8_t i = 0; i < active_n; ++i)
                ext->prev_ptp[i] = ptp.fingers[i];
            ext->prev_ptp_buttons = ptp.buttons;
        }
    } else {
        uint8_t ptr[WN8030_POINTER_REPORT];
        unsigned ptr_len = wn8030_pointer_report(&ext->pointer, tp, ptr);
        if (ptr_len > 0)
            nanosic_complete_hid_report(ext, ptr, ptr_len);
    }
}

static void nanosic_release_all_inputs(NANOSIC_EXT *ext) {
    uint8_t kbd_rel[WN8030_KEYBOARD_REPORT];
    uint8_t cons_rel[WN8030_CONSUMER_REPORT];
    uint8_t tp_rel[WN8030_TOUCHPAD_REPORT];
    wn8030_release_reports(kbd_rel, cons_rel, tp_rel);
    nanosic_complete_hid_report(ext, kbd_rel, sizeof(kbd_rel));
    nanosic_complete_hid_report(ext, cons_rel, sizeof(cons_rel));

    uint8_t mode = __atomic_load_n(&ext->input_mode, __ATOMIC_ACQUIRE);
    if (mode == PTP_INPUT_MODE_PTP) {
        if (ext->prev_ptp_count > 0 || ext->prev_ptp_buttons != 0) {
            NANOSIC_PTP_REPORT ptp;
            for (size_t i = 0; i < sizeof(ptp); i++) ((uint8_t *)&ptp)[i] = 0;
            ptp.report_id = REPORT_ID_TOUCHPAD;
            ptp.scan_time = hid_scan_time_100us();
            ptp.contact_count = ext->prev_ptp_count;
            for (uint8_t p = 0; p < ext->prev_ptp_count && p < WN8030_TOUCHPAD_FINGERS; ++p) {
                ptp.fingers[p] = ext->prev_ptp[p];
                ptp.fingers[p].flags = 0x01U; /* Conf=1, Tip=0 clean lift */
            }
            ext->prev_ptp_count = 0;
            ext->prev_ptp_buttons = 0;
            nanosic_complete_hid_report(ext, (const uint8_t *)&ptp, sizeof(ptp));
        }
    } else {
        uint8_t ptr[WN8030_POINTER_REPORT];
        unsigned ptr_len = wn8030_pointer_report(&ext->pointer, tp_rel, ptr);
        if (ptr_len > 0)
            nanosic_complete_hid_report(ext, ptr, ptr_len);
    }
}

static void nanosic_apply_input_state(NANOSIC_EXT *ext) {
    BOOLEAN lid = (__atomic_load_n(&ext->lid_closed, __ATOMIC_ACQUIRE) != 0);
    BOOLEAN tab = (__atomic_load_n(&ext->tablet_mode, __ATOMIC_ACQUIRE) != 0);
    BOOLEAN enable = (!lid && !tab);
    BOOLEAN prev = (__atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE) != 0);

    if (enable != prev) {
        __atomic_store_n(&ext->input_enabled, enable ? 1 : 0, __ATOMIC_RELEASE);
        if (!enable)
            nanosic_release_all_inputs(ext);
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log",
                     enable ? "Hall: unfolded/open -> input ENABLED (tp+led+bl ON)\r\n"
                            : "Hall: folded-back/lid-closed -> input SUPPRESSED (tp+led+bl OFF)\r\n");
    }

    nanosic_set_touchpad(ext, enable);
    if (enable) {
        nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED) ? WN8030_LED_CAPS_ON : WN8030_LED_CAPS_OFF);
        nanosic_set_indicator_led(ext, WN8030_LED_MIC_OFF);
        nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));
    } else {
        nanosic_set_indicator_led(ext, WN8030_LED_CAPS_OFF);
        nanosic_set_indicator_led(ext, WN8030_LED_MIC_OFF);
        nanosic_set_backlight(ext, 0U);
    }
}

static VOID NanosicHallCallback(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    (void)Argument2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)CallbackContext;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return;
    ULONG mask = (ULONG)(uintptr_t)Argument1;
    __atomic_store_n(&ext->lid_closed,  (mask & 1U) ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->tablet_mode, (mask & 2U) ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_HALL, __ATOMIC_RELEASE);
    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
}

static VOID nanosic_notify_kbd_plugin(NANOSIC_EXT *ext) {
    if (!ext || !ext->kbd_pub_cb) return;
    BOOLEAN att = ext->keyboard_attached;
    ExNotifyCallback(ext->kbd_pub_cb, (PVOID)(uintptr_t)(att ? 1U : 0U), NULL);
}

static VOID NanosicKbdReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    (void)Argument1;
    (void)Argument2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)CallbackContext;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return;
    nanosic_notify_kbd_plugin(ext);
}

static BOOLEAN nanosic_vote_qup2_clocks(NANOSIC_EXT *ext);
static BOOLEAN nanosic_init_i2c_regs(NANOSIC_EXT *ext);
static BOOLEAN nanosic_setup_rails(void);
static NTSTATUS nanosic_load_firmware(NANOSIC_EXT *ext);

static void nanosic_append_u32(char *dst, size_t *pos, size_t cap, uint32_t v) {
    char tmp[16];
    size_t n = 0;
    if (v == 0U) tmp[n++] = '0';
    else while (v > 0U && n < sizeof(tmp)) { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (n > 0 && *pos + 1 < cap) dst[(*pos)++] = tmp[--n];
}

static void nanosic_append_hex32(char *dst, size_t *pos, size_t cap, uint32_t v) {
    static const char hex[] = "0123456789ABCDEF";
    nanosic_append_str(dst, pos, cap, "0x");
    for (int sh = 28; sh >= 0; sh -= 4) {
        if (*pos + 1 < cap) dst[(*pos)++] = hex[(v >> sh) & 0xFU];
    }
}

static void nanosic_log_state(NANOSIC_EXT *ext, const char *tag) {
    char line[320];
    size_t pos = 0;
    nanosic_append_str(line, &pos, sizeof(line), tag);
    nanosic_append_str(line, &pos, sizeof(line), ": irq=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " kbd=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->kbd_frames, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " tp=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->tp_frames, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " ka=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->keepalive_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " fail=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->bus.failed);
    nanosic_append_str(line, &pos, sizeof(line), " to=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->bus.timeouts);
    nanosic_append_str(line, &pos, sizeof(line), " g62=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->tlmm_va && sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " g56=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->tlmm_va && sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_STATUS) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " att=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->keyboard_attached ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " en=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->input_enabled, __ATOMIC_RELAXED) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " d3=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->in_d3, __ATOMIC_RELAXED) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " rq=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->read.Count);
    nanosic_append_str(line, &pos, sizeof(line), " drop=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->dropped_no_irp, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " unst=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->unstuck_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " rec=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->recover_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " areq=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->auth_req_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " aok=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->auth_ok_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " aerr=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->auth_err_count, __ATOMIC_RELAXED));
    if (ext->tlmm_va) {
        nanosic_append_str(line, &pos, sizeof(line), " icfg=");
        nanosic_append_hex32(line, &pos, sizeof(line), mmio_read32(ext->tlmm_va, TLMM_GPIO_INTR_CFG(SHENG_GPIO_KBD_IRQ)));
        nanosic_append_str(line, &pos, sizeof(line), " istat=");
        nanosic_append_u32(line, &pos, sizeof(line), sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) ? 1U : 0U);
    }
    if (ext->gicd_va) {
        SM8550_GIC_SPI_INFO gi;
        (void)sm8550_gic_spi_info(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, &gi);
        nanosic_append_str(line, &pos, sizeof(line), " gic=");
        nanosic_append_u32(line, &pos, sizeof(line), gi.en);
        nanosic_append_str(line, &pos, sizeof(line), "/");
        nanosic_append_u32(line, &pos, sizeof(line), gi.pend);
        nanosic_append_str(line, &pos, sizeof(line), "/");
        nanosic_append_u32(line, &pos, sizeof(line), gi.act);
        nanosic_append_str(line, &pos, sizeof(line), " pr=");
        nanosic_append_hex32(line, &pos, sizeof(line), gi.prio);
        nanosic_append_str(line, &pos, sizeof(line), " gr=");
        nanosic_append_u32(line, &pos, sizeof(line), gi.grp);
        nanosic_append_str(line, &pos, sizeof(line), " cf=");
        nanosic_append_u32(line, &pos, sizeof(line), gi.cfg);
        nanosic_append_str(line, &pos, sizeof(line), " rt=");
        nanosic_append_hex32(line, &pos, sizeof(line), (uint32_t)(gi.irouter & 0xFFFFFFFFULL));
        nanosic_append_str(line, &pos, sizeof(line), " gh=");
        nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->gic_heal_count, __ATOMIC_RELAXED));
        nanosic_append_str(line, &pos, sizeof(line), " str=");
        nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->stray_isr_count, __ATOMIC_RELAXED));
    }
    nanosic_append_str(line, &pos, sizeof(line), "\r\n");
    line[pos] = 0;
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
}

static BOOLEAN nanosic_recover_mcu(NANOSIC_EXT *ext, const char *reason, BOOLEAN force_fw_reload) {
    nanosic_log_state(ext, reason);
    __atomic_fetch_add(&ext->recover_count, 1U, __ATOMIC_RELAXED);

    /* Step 1: Re-vote QUP2 SE1 GCC clocks, restore I2C pinctrl, abort/reset GENI SE1 */
    (void)nanosic_vote_qup2_clocks(ext);
    if (ext->tlmm_va) {
        sm8550_gpio_cfg(ext->tlmm_va, 60, 1, 0, TLMM_PULL_NONE, FALSE);
        sm8550_gpio_cfg(ext->tlmm_va, 61, 1, 0, TLMM_PULL_NONE, FALSE);
    }
    geni_i2c_recover(&ext->bus, nanosic_delay_us);
    (void)nanosic_init_i2c_regs(ext);

    if (!force_fw_reload && nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U)) {
        ext->consec_i2c_err = 0U;
        if (ext->tlmm_va) {
            (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
            sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        }
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Recover: bus_ok\r\n");
        return TRUE;
    }

    /* Step 2: Mainline hid-nanosic-wn8030.c:1597-1603 full MCU reset + RAM firmware reload */
    ext->auth_uid_valid = FALSE;
    ext->auth_epoch++;
    if (!ext->auth_epoch) ext->auth_epoch = 1U;
    __atomic_store_n(&ext->auth_token_ready, 0U, __ATOMIC_RELEASE);
    if (ext->tlmm_va) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
        sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, FALSE);
        sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, FALSE);
    }
    (void)nanosic_setup_rails();
    NTSTATUS fw_st = nanosic_load_firmware(ext);
    if (NT_SUCCESS(fw_st)) {
        ext->consec_i2c_err = 0U;
        ws_sleep_ms(20);
        (void)nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U);
        ws_sleep_ms(10);
        nanosic_apply_input_state(ext);
        if (ext->tlmm_va) {
            (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
            sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        }
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Recover: fw_reload_ok\r\n");
        return TRUE;
    }

    if (ext->tlmm_va) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
    }
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Recover: FAIL\r\n");
    return FALSE;
}

static BOOLEAN NanosicReadFrame(NANOSIC_EXT *ext) {
    static const uint8_t reg = WN8030_REG_READ;
    uint8_t buf[WN8030_FRAME_BYTES];
    nanosic_ensure_bus_idle(ext);
    if (geni_i2c_start_read_buffer(&ext->bus, &reg, 1, buf, sizeof(buf)) ||
        !nanosic_wait_transfer(&ext->bus)) {
        ext->consec_i2c_err++;
        if (ext->i2c_err_logs < 8U) {
            ext->i2c_err_logs++;
            nanosic_log_state(ext, "ReadI2cErr");
        }
        if (ext->consec_i2c_err >= 3U) {
            (void)nanosic_recover_mcu(ext, "ReadRecover", FALSE);
        }
        return FALSE;
    }
    ext->consec_i2c_err = 0U;
    if (buf[0] != 0x57U || buf[2] == 0)
        return FALSE;

    BOOLEAN enabled = (__atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE) != 0);
    if (ext->tlmm_va) {
        /* Symmetric Hall sync: both suppress on close/fold AND auto-recover on reopen if callback missed */
        BOOLEAN hw_lid = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID);
        BOOLEAN hw_tab = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
        BOOLEAN hw_en = (!hw_lid && !hw_tab);
        if (hw_en != enabled) {
            __atomic_store_n(&ext->lid_closed, hw_lid ? 1 : 0, __ATOMIC_RELEASE);
            __atomic_store_n(&ext->tablet_mode, hw_tab ? 1 : 0, __ATOMIC_RELEASE);
            nanosic_apply_input_state(ext);
            enabled = hw_en;
        }
    }

    Wn8030Frame f;
    int kind = wn8030_parse(buf, &f);
    switch (kind) {
    case Wn8030Keyboard:
        if (!ext->keyboard_attached) {
            ext->keyboard_attached = TRUE;
            nanosic_notify_kbd_plugin(ext);
        }
        __atomic_fetch_add(&ext->kbd_frames, 1U, __ATOMIC_RELAXED);
        if (enabled) (void)nanosic_complete_hid_report(ext, f.report, f.length);
        break;
    case Wn8030Consumer:
        if (!ext->keyboard_attached) {
            ext->keyboard_attached = TRUE;
            nanosic_notify_kbd_plugin(ext);
        }
        __atomic_fetch_add(&ext->kbd_frames, 1U, __ATOMIC_RELAXED);
        if (enabled) (void)nanosic_complete_hid_report(ext, f.report, f.length);
        break;
    case Wn8030Touchpad:
        if (!ext->keyboard_attached) {
            ext->keyboard_attached = TRUE;
            nanosic_notify_kbd_plugin(ext);
        }
        if (enabled) nanosic_emit_touchpad(ext, f.report);
        break;
    case Wn8030Attach:
        /* POGO keyboard attach / detach notification from WN8012 */
        if (f.attached == 1) {
            ext->keyboard_attached = TRUE;
            /* Match mainline hid-nanosic-wn8030.c:693: Caps LED state saved between reconnects by WN8030 */
            __atomic_store_n(&ext->capslock_on, FALSE, __ATOMIC_RELAXED);
            nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U);
            nanosic_apply_input_state(ext);
            nanosic_notify_kbd_plugin(ext);
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Attach: kbd_pwr+sync_hall_state+notify_adsp\r\n");
        } else if (f.attached == 0 && ext->keyboard_attached) {
            ext->keyboard_attached = FALSE;
            ext->auth_uid_valid = FALSE;
            ext->auth_epoch++;
            if (!ext->auth_epoch) ext->auth_epoch = 1U;
            __atomic_store_n(&ext->auth_token_ready, 0U, __ATOMIC_RELEASE);
            nanosic_release_all_inputs(ext);
            nanosic_notify_kbd_plugin(ext);
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Detach: pogo_released+notify_adsp\r\n");
        }
        break;
    case Wn8030AuthRequest:
        __atomic_fetch_add(&ext->auth_req_count, 1U, __ATOMIC_RELAXED);
        if (ext->auth_log_count < 16U) {
            ext->auth_log_count++;
            char line[96];
            size_t pos = 0;
            nanosic_append_str(line, &pos, sizeof(line), "MiAuth: rx 0x24 st=");
            nanosic_append_hex32(line, &pos, sizeof(line), f.auth_state);
            nanosic_append_str(line, &pos, sizeof(line), "\r\n");
            line[pos] = 0;
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
        }
        if ((f.auth_state == 0x00U || f.auth_state == 0x01U || f.auth_state == 0x64U) &&
            !__atomic_load_n(&ext->auth_busy, __ATOMIC_ACQUIRE)) {
            uint8_t out[1 + WN8030_COMMAND_BYTES];
            uint32_t n = wn8030_auth_init(out);
            if (n) (void)nanosic_write_buffer(ext, out, n);
        }
        break;
    case Wn8030AuthInit:
        if (f.auth_uid && !__atomic_load_n(&ext->auth_busy, __ATOMIC_ACQUIRE)) {
            static const uint8_t kKeyMeta[WN8030_AUTH_KEY_META_BYTES] = { 0x00, 0x00, 0x00, 0x02 };
            static const uint8_t kChallenge[WN8030_AUTH_CHALLENGE_BYTES] = {
                0x80, 0x3D, 0x84, 0x36, 0x29, 0x82, 0xDE, 0x6A,
                0x0E, 0x68, 0x1D, 0x3D, 0x6B, 0x32, 0xA5, 0xA6
            };
            memcpy(ext->auth_uid, f.auth_uid, WN8030_AUTH_UID_BYTES);
            ext->auth_uid_valid = TRUE;
            uint8_t out[1 + WN8030_COMMAND_BYTES];
            uint32_t n = wn8030_auth_s3t1(out, kKeyMeta, kChallenge);
            BOOLEAN ok = n && nanosic_write_buffer(ext, out, n);
            if (ext->auth_log_count < 16U) {
                ext->auth_log_count++;
                ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log",
                             ok ? "MiAuth: rx 0x31 UID -> sent s3t1 OK\r\n"
                                : "MiAuth: rx 0x31 UID -> s3t1 I2C FAIL\r\n");
            }
        }
        break;
    case Wn8030AuthChallenge:
        if (ext->auth_uid_valid && f.auth_challenge && ext->auth_thread &&
            __atomic_exchange_n(&ext->auth_busy, 1, __ATOMIC_SEQ_CST) == 0) {
            memcpy(ext->auth_req_uid, ext->auth_uid, WN8030_AUTH_UID_BYTES);
            memcpy(ext->auth_req_challenge, f.auth_challenge, WN8030_AUTH_CHALLENGE_BYTES);
            ext->auth_req_epoch = ext->auth_epoch;
            __atomic_fetch_add(&ext->auth_req_gen, 1U, __ATOMIC_RELEASE);
            KeSetEvent(&ext->auth_wake_ev, IO_NO_INCREMENT, FALSE);
            if (ext->auth_log_count < 16U) {
                ext->auth_log_count++;
                ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "MiAuth: rx 0x32 Challenge -> waking QTEE worker\r\n");
            }
        }
        break;
    default:
        if ((buf[3] == 0x22U || buf[3] == 0x23U || buf[3] == 0x24U) &&
            buf[5] == 0x38U && buf[6] == 0x80U && buf[7] == 0x33U &&
            ext->auth_log_count < 16U) {
            ext->auth_log_count++;
            char line[96];
            size_t pos = 0;
            nanosic_append_str(line, &pos, sizeof(line), "MiAuth: rx 0x33 reply len=");
            nanosic_append_u32(line, &pos, sizeof(line), buf[8]);
            nanosic_append_str(line, &pos, sizeof(line), " b9=");
            nanosic_append_hex32(line, &pos, sizeof(line), buf[9]);
            nanosic_append_str(line, &pos, sizeof(line), "\r\n");
            line[pos] = 0;
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
        }
        break;
    }
    return TRUE;
}

static BOOLEAN nanosic_ensure_irq_armed(NANOSIC_EXT *ext, const char *tag) {
    if (!ext->tlmm_va) return FALSE;
    BOOLEAN changed = FALSE;
    uint32_t icfg = mmio_read32(ext->tlmm_va, TLMM_GPIO_INTR_CFG(SHENG_GPIO_KBD_IRQ));
    if ((icfg & 0xFFU) != 0x77U) {
        (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        changed = TRUE;
    }
    if (ext->gicd_va && ext->irq_obj && !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE)) {
        SM8550_GIC_SPI_INFO gi;
        if (sm8550_gic_spi_info(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, &gi)) {
            if (ext->saved_gic_prio == 0U && gi.en == 1U && gi.prio > 0U && gi.prio < 0xF0U)
                ext->saved_gic_prio = gi.prio;
            BOOLEAN need_heal = (gi.en == 0U);
            if (!need_heal && gi.en == 1U && gi.pend == 1U && gi.act == 0U) {
                ULONG before_irq = __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED);
                ws_sleep_ms(25);
                SM8550_GIC_SPI_INFO gi2;
                if (sm8550_gic_spi_info(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, &gi2) &&
                    gi2.en == 1U && gi2.pend == 1U && gi2.act == 0U &&
                    __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED) == before_irq) {
                    need_heal = TRUE;
                }
            }
            if (need_heal) {
                if (ext->unstuck_log_count < 32U) {
                    ext->unstuck_log_count++;
                    nanosic_log_state(ext, "Gic240PreHeal");
                }
                uint32_t spin = 0xFFFFFFFFU, scfg = 0U;
                uint32_t scnt = sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, &spin, &scfg);
                if (scnt > 0U && spin < 211U)
                    __atomic_store_n(&ext->last_stray_pin, spin, __ATOMIC_RELAXED);
                sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
                sm8550_gic_spi_heal_stuck(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, ext->saved_gic_prio);
                __atomic_fetch_add(&ext->gic_heal_count, 1U, __ATOMIC_RELAXED);
                if (ext->unstuck_log_count < 32U) {
                    ext->unstuck_log_count++;
                    nanosic_log_state(ext, "Gic240Heal");
                }
                return TRUE;
            }
        }
    }
    if (changed && tag && ext->unstuck_log_count < 24U) {
        ext->unstuck_log_count++;
        nanosic_log_state(ext, tag);
    }
    return changed;
}

static VOID NanosicIrqWork(PDEVICE_OBJECT Dev, PVOID Context) {
    (void)Dev;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    ULONG events = __atomic_exchange_n(&ext->work_events, 0U, __ATOMIC_SEQ_CST);
    ULONG pending = __atomic_exchange_n(&ext->pending_irqs, 0U, __ATOMIC_SEQ_CST);

    if (events & NANOSIC_EVENT_RESUME) {
        (void)nanosic_vote_qup2_clocks(ext);
        (void)nanosic_ensure_irq_armed(ext, NULL);
        if (!nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U)) {
            (void)nanosic_recover_mcu(ext, "ResumeRecover", FALSE);
        } else {
            ext->consec_i2c_err = 0U;
            nanosic_apply_input_state(ext);
            /* Drain any pending MCU resume/attach frames so FIFO never stalls after wake */
            for (ULONG d = 0; d < 4U; ++d) {
                if (!NanosicReadFrame(ext)) break;
            }
        }
        nanosic_log_state(ext, "Resume");
    }
    if (events & NANOSIC_EVENT_SYNC) {
        (void)nanosic_vote_qup2_clocks(ext);
        (void)nanosic_ensure_irq_armed(ext, NULL);
        if (ext->consec_i2c_err > 0U || !nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U)) {
            (void)nanosic_recover_mcu(ext, "SyncRecover", FALSE);
        } else {
            ext->consec_i2c_err = 0U;
            /* If GPIO 62 is currently low or stuck latched (verify ISR did not clear it over 2ms),
             * drain pending frames without racing against a live NanosicIsr! */
            if (ext->tlmm_va) {
                BOOLEAN g62_low = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
                BOOLEAN latched = sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
                if (latched) {
                    ULONG before_irq = __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED);
                    ws_sleep_ms(2);
                    latched = sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) &&
                              (__atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED) == before_irq);
                    if (latched) {
                        (void)nanosic_ensure_irq_armed(ext, "SyncGicHeal");
                        sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
                    }
                }
                if (g62_low || latched) {
                    for (ULONG d = 0; d < 4U; ++d) {
                        if (!NanosicReadFrame(ext)) break;
                    }
                }
            }
        }
        nanosic_log_state(ext, "Sync");
    }
    if (events & NANOSIC_EVENT_HALL) {
        nanosic_apply_input_state(ext);
    }
    if ((events & NANOSIC_EVENT_INPUT) || pending > 0U) {
        /* Drain every coalesced rising-edge IRQ (capped at 16/pass; remainder stays queued) */
        ULONG to_read = pending > 0U ? pending : 1U;
        if (to_read > 16U) {
            __atomic_fetch_add(&ext->pending_irqs, to_read - 16U, __ATOMIC_SEQ_CST);
            to_read = 16U;
        }
        for (ULONG i = 0; i < to_read; ++i) {
            if (!NanosicReadFrame(ext))
                break;
        }
        /* If GPIO 62 is still held LOW by WN8030 waiting for host read, drain up to 2 extra frames */
        if (ext->tlmm_va && !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ)) {
            KeStallExecutionProcessor(20);
            for (ULONG e = 0; e < 2U && !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ); ++e) {
                if (!NanosicReadFrame(ext))
                    break;
            }
        }
    }
    if ((events & NANOSIC_EVENT_WATCHDOG) &&
        !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE)) {
        /* 2-second zero-overhead self-heal: guard GIC240, TLMM IRQ config, stuck latched status, and stuck-low g62 */
        (void)nanosic_ensure_irq_armed(ext, "RearmG62");
        if (ext->tlmm_va) {
            BOOLEAN latched = sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
            BOOLEAN g62_low = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
            if (latched) {
                ULONG before_irq = __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED);
                ws_sleep_ms(2);
                latched = sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) &&
                          (__atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED) == before_irq);
            }
            if (latched || g62_low) {
                (void)nanosic_vote_qup2_clocks(ext);
                if (latched) {
                    (void)nanosic_ensure_irq_armed(ext, "WdGicHeal");
                    sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
                }
                ULONG drained = 0U;
                for (ULONG d = 0; d < 4U; ++d) {
                    if (!NanosicReadFrame(ext)) break;
                    drained++;
                }
                __atomic_fetch_add(&ext->unstuck_count, 1U, __ATOMIC_RELAXED);
                if (ext->unstuck_log_count < 24U) {
                    ext->unstuck_log_count++;
                    nanosic_log_state(ext, latched ? "UnstuckLatched" : "UnstuckG62Low");
                }
                (void)drained;
            }
        }
    }
    if ((events & NANOSIC_EVENT_KEEPALIVE) &&
        !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE)) {
        /* Mainline hid-nanosic-wn8030.c wake_worker: send kb_power=1 every 12s while cover is open,
         * re-voting QUP2 clocks and speculatively draining 1 frame if IRQ count was idle for 12s. */
        if (__atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE)) {
            (void)nanosic_vote_qup2_clocks(ext);
            (void)nanosic_ensure_irq_armed(ext, "KaRearmG62");
            if (!nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U)) {
                ext->consec_i2c_err++;
                if (ext->i2c_err_logs < 8U) {
                    ext->i2c_err_logs++;
                    nanosic_log_state(ext, "KaI2cErr");
                }
                if (ext->consec_i2c_err >= 3U) {
                    (void)nanosic_recover_mcu(ext, "KaRecover", FALSE);
                }
            } else {
                ext->consec_i2c_err = 0U;
                ULONG cur_irq = __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED);
                if (cur_irq == ext->last_ka_irq_count) {
                    /* Quiet 12s window: 1 speculative read clears any stalled MCU FIFO frame even if g62==1 */
                    if (NanosicReadFrame(ext)) {
                        for (ULONG d = 0; d < 3U; ++d) {
                            if (!NanosicReadFrame(ext)) break;
                        }
                        __atomic_fetch_add(&ext->unstuck_count, 1U, __ATOMIC_RELAXED);
                        (void)nanosic_ensure_irq_armed(ext, NULL);
                        if (ext->unstuck_log_count < 24U) {
                            ext->unstuck_log_count++;
                            nanosic_log_state(ext, "KaDrained");
                        }
                    }
                }
                ext->last_ka_irq_count = __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED);
            }
            ULONG ka = __atomic_fetch_add(&ext->keepalive_count, 1U, __ATOMIC_RELAXED) + 1U;
            if (ext->ka_log_count < 32U && (ka <= 4U || (ka % 5U) == 0U)) {
                ext->ka_log_count++;
                nanosic_log_state(ext, "Ka");
            }
        }
    }
    if (events & NANOSIC_EVENT_AUTH_TOKEN) {
        ULONG ready_epoch = __atomic_exchange_n(&ext->auth_token_ready, 0U, __ATOMIC_SEQ_CST);
        if (ready_epoch && ready_epoch == ext->auth_epoch) {
            uint8_t out[1 + WN8030_COMMAND_BYTES];
            uint32_t n = wn8030_auth_s5t1(out, ext->auth_token);
            BOOLEAN ok = n && nanosic_write_buffer(ext, out, n);
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log",
                         ok ? "MiAuth: s5t1 token sent OK\r\n"
                            : "MiAuth: s5t1 token I2C FAIL\r\n");
            if (ok) {
                nanosic_apply_input_state(ext);
            }
        }
    }
    if ((events & NANOSIC_EVENT_LED) && __atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE))
        nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED) ? WN8030_LED_CAPS_ON : WN8030_LED_CAPS_OFF);
    if ((events & NANOSIC_EVENT_BACKLIGHT) && __atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE))
        nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));

    __atomic_store_n(&ext->work_queued, 0, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) &&
        (__atomic_load_n(&ext->work_events, __ATOMIC_SEQ_CST) != 0U ||
         __atomic_load_n(&ext->pending_irqs, __ATOMIC_SEQ_CST) != 0U))
        KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    ExReleaseRundownProtection(&ext->work_rundown);
}

static VOID NTAPI NanosicAuthThread(PVOID Context) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    ULONG seen = 0U;
    while (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
        (void)KeWaitForSingleObject(&ext->auth_wake_ev, Executive, KernelMode, FALSE, NULL);
        if (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) != 0)
            break;
        ULONG gen = __atomic_load_n(&ext->auth_req_gen, __ATOMIC_ACQUIRE);
        if (gen == seen)
            continue;
        seen = gen;

        uint8_t uid[WN8030_AUTH_UID_BYTES];
        uint8_t challenge[WN8030_AUTH_CHALLENGE_BYTES];
        uint8_t token[WN8030_AUTH_TOKEN_BYTES];
        memcpy(uid, ext->auth_req_uid, sizeof(uid));
        memcpy(challenge, ext->auth_req_challenge, sizeof(challenge));
        ULONG epoch = ext->auth_req_epoch;

        int rc = qcom_devauth_offline_token(uid, challenge, token);
        if (rc == 0 && __atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
            memcpy(ext->auth_token, token, sizeof(token));
            __atomic_store_n(&ext->auth_token_ready, epoch, __ATOMIC_RELEASE);
            __atomic_fetch_add(&ext->auth_ok_count, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_AUTH_TOKEN, __ATOMIC_SEQ_CST);
            KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
        } else if (rc != 0) {
            __atomic_fetch_add(&ext->auth_err_count, 1U, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&ext->auth_busy, 0, __ATOMIC_RELEASE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID NTAPI NanosicKeepaliveThread(PVOID Context) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    LARGE_INTEGER interval;
    interval.QuadPart = -20000000LL; /* 2,000 ms watchdog tick; 6 ticks = 12,000 ms mainline keepalive */
    ULONG tick = 0U;
    while (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
        NTSTATUS wt = KeWaitForSingleObject(&ext->stop_ev, Executive, KernelMode, FALSE, &interval);
        if (wt == STATUS_SUCCESS || __atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) != 0)
            break;
        /* Only pause during real system S0ix standby — NOT HIDClass idle D3! */
        if (!__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE))
            continue;
        tick++;
        ULONG ev = NANOSIC_EVENT_WATCHDOG;
        if ((tick % 6U) == 0U)
            ev |= NANOSIC_EVENT_KEEPALIVE;
        __atomic_fetch_or(&ext->work_events, ev, __ATOMIC_SEQ_CST);
        KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS NanosicLowPowerEpochCb(const void *SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    (void)SettingGuid;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    if (!ext || !Value || ValueLength < sizeof(ULONG))
        return STATUS_SUCCESS;
    ULONG entering = *(const ULONG *)Value;
    if (entering) {
        __atomic_store_n(&ext->in_s0ix, 1, __ATOMIC_RELEASE);
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "LPE: enter_s0ix\r\n");
    } else {
        __atomic_store_n(&ext->in_s0ix, 0, __ATOMIC_RELEASE);
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "LPE: exit_s0ix\r\n");
        if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) && ext->tlmm_va && ext->irq_obj) {
            (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
            if ((mmio_read32(ext->tlmm_va, TLMM_GPIO_INTR_CFG(SHENG_GPIO_KBD_IRQ)) & 0xFFU) != 0x77U)
                sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
            __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_RESUME, __ATOMIC_SEQ_CST);
            KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
        }
    }
    return STATUS_SUCCESS;
}

static VOID NanosicIrqDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2) {
    (void)Dpc; (void)Arg1; (void)Arg2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)DeferredContext;
    if (!__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
        !ExAcquireRundownProtection(&ext->work_rundown))
        return;
    if (__atomic_exchange_n(&ext->work_queued, 1, __ATOMIC_SEQ_CST) == 0)
        IoQueueWorkItem(ext->work_item, NanosicIrqWork, CriticalWorkQueue, ext);
    else
        ExReleaseRundownProtection(&ext->work_rundown);
}

static BOOLEAN NanosicIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)ServiceContext;
    NANOSIC_EXT *ext = get_ext(dev);
    if (!sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ)) {
        uint32_t pin = 0xFFFFFFFFU, cfg = 0U, cnt = 0U;
        if (sm8550_tlmm_isr_defend_stray(ext->tlmm_va, &pin, &cfg, &cnt)) {
            if (cnt > 0U) {
                __atomic_fetch_add(&ext->stray_isr_count, cnt, __ATOMIC_RELAXED);
                __atomic_store_n(&ext->last_stray_pin, pin, __ATOMIC_RELAXED);
            }
            return TRUE;
        }
        return FALSE;
    }
    sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
    __atomic_fetch_add(&ext->irq_count, 1U, __ATOMIC_RELAXED);
    __atomic_fetch_add(&ext->pending_irqs, 1U, __ATOMIC_SEQ_CST);
    __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_INPUT, __ATOMIC_SEQ_CST);
    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    return TRUE;
}

static NTSTATUS NanosicInternalIoctl(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_EXT *ext = get_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
    ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
    NTSTATUS st = STATUS_NOT_SUPPORTED;
    ULONG_PTR info = 0;

    if (code == IOCTL_HID_GET_DEVICE_DESCRIPTOR && Irp->UserBuffer && out_len >= sizeof(g_NanosicHidDesc)) {
        *(HID_DESCRIPTOR *)Irp->UserBuffer = g_NanosicHidDesc;
        st = STATUS_SUCCESS; info = sizeof(g_NanosicHidDesc);
    } else if (code == IOCTL_HID_GET_REPORT_DESCRIPTOR && Irp->UserBuffer && out_len >= sizeof(g_NanosicReportDesc)) {
        uint8_t *dst = (uint8_t *)Irp->UserBuffer;
        for (size_t i = 0; i < sizeof(g_NanosicReportDesc); i++) dst[i] = g_NanosicReportDesc[i];
        st = STATUS_SUCCESS; info = sizeof(g_NanosicReportDesc);
    } else if (code == IOCTL_HID_GET_DEVICE_ATTRIBUTES && Irp->UserBuffer && out_len >= sizeof(HID_DEVICE_ATTRIBUTES)) {
        HID_DEVICE_ATTRIBUTES *a = (HID_DEVICE_ATTRIBUTES *)Irp->UserBuffer;
        a->Size = sizeof(HID_DEVICE_ATTRIBUTES);
        a->VendorID = NANOSIC_VENDOR_ID; a->ProductID = NANOSIC_PRODUCT_ID; a->VersionNumber = 0x0108;
        st = STATUS_SUCCESS; info = sizeof(HID_DEVICE_ATTRIBUTES);
    } else if (code == IOCTL_HID_WRITE_REPORT && Irp->UserBuffer) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer || packet->reportBufferLen < 2U) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
                   !ExAcquireRundownProtection(&ext->work_rundown)) {
            st = STATUS_DEVICE_NOT_READY;
        } else {
            if (packet->reportId == REPORT_ID_KEYBOARD) {
                __atomic_store_n(&ext->capslock_on, (packet->reportBuffer[1] & 0x02U) != 0, __ATOMIC_RELAXED);
                __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_LED, __ATOMIC_RELEASE);
                st = STATUS_SUCCESS; info = 2;
                if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
                    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
            }
            ExReleaseRundownProtection(&ext->work_rundown);
        }
    } else if (code == IOCTL_HID_SET_FEATURE && Irp->UserBuffer) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer || packet->reportBufferLen < 2U) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (packet->reportId == REPORT_ID_PTP_MODE) {
            uint8_t mode = packet->reportBuffer[1];
            __atomic_store_n(&ext->input_mode, mode, __ATOMIC_RELEASE);
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log",
                         mode == PTP_INPUT_MODE_PTP ? "SET_FEATURE: InputMode=3 (PTP)\r\n"
                                                    : "SET_FEATURE: InputMode=Mouse\r\n");
            if (mode == PTP_INPUT_MODE_PTP &&
                __atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE) &&
                ExAcquireRundownProtection(&ext->work_rundown)) {
                __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_SYNC, __ATOMIC_RELEASE);
                KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
                ExReleaseRundownProtection(&ext->work_rundown);
            }
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_SELECTIVE) {
            __atomic_store_n(&ext->selective_reporting, (uint8_t)(packet->reportBuffer[1] & 0x03U), __ATOMIC_RELEASE);
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_TOUCHPAD) {
            if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) && ExAcquireRundownProtection(&ext->work_rundown)) {
                __atomic_store_n(&ext->backlight_level, packet->reportBuffer[1], __ATOMIC_RELAXED);
                __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_BACKLIGHT, __ATOMIC_RELEASE);
                KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
                ExReleaseRundownProtection(&ext->work_rundown);
                st = STATUS_SUCCESS; info = 2;
            } else {
                st = STATUS_DEVICE_NOT_READY;
            }
        }
    } else if (code == IOCTL_HID_GET_FEATURE && Irp->UserBuffer) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if ((packet->reportId == REPORT_ID_PTP_CAPS || packet->reportId == REPORT_ID_TOUCHPAD) &&
                   packet->reportBufferLen >= 2U) {
            packet->reportBuffer[0] = packet->reportId;
            packet->reportBuffer[1] = (uint8_t)WN8030_TOUCHPAD_FINGERS; /* MaxContacts=3, ButtonType=0 (ClickPad) */
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_SELECTIVE && packet->reportBufferLen >= 2U) {
            packet->reportBuffer[0] = REPORT_ID_PTP_SELECTIVE;
            packet->reportBuffer[1] = __atomic_load_n(&ext->selective_reporting, __ATOMIC_ACQUIRE);
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_MODE && packet->reportBufferLen >= 2U) {
            packet->reportBuffer[0] = REPORT_ID_PTP_MODE;
            packet->reportBuffer[1] = __atomic_load_n(&ext->input_mode, __ATOMIC_ACQUIRE);
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_THQA &&
                   packet->reportBufferLen >= (1U + sizeof(g_PtpThqaBlob))) {
            packet->reportBuffer[0] = REPORT_ID_PTP_THQA;
            for (size_t i = 0; i < sizeof(g_PtpThqaBlob); i++)
                packet->reportBuffer[1U + i] = g_PtpThqaBlob[i];
            st = STATUS_SUCCESS; info = 1U + sizeof(g_PtpThqaBlob);
        }
    } else if (code == IOCTL_HID_READ_REPORT) {
        return hid_queue_read(&ext->read, Irp);
    }

    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static BOOLEAN nanosic_vote_rails(volatile void *rsc, const QcomRpmhResource rails[2]) {
    QcomRscLayout layout = qcom_rsc_layout(mmio_read32(rsc, 0));
    rsc = (volatile uint8_t *)rsc + NANOSIC_TCS_BASE;
    uint32_t base = NANOSIC_TCS_INDEX * layout.tcs_stride;
    uint32_t irq = 1U << NANOSIC_TCS_INDEX;
    const uint32_t voltage[] = { 1800, 3296 };
    for (unsigned rail = 0; rail < 2; ++rail) {
        if (!(mmio_read32(rsc, base + layout.status) & 1U) ||
            mmio_read32(rsc, base + layout.cmd_enable) != 0)
            return FALSE;

        uint32_t address[] = { rails[rail].address + 8U, rails[rail].address, rails[rail].address + 4U };
        uint32_t value[] = { 7, voltage[rail], 1 };
        uint32_t irq_enable = mmio_read32(rsc, 0);
        mmio_write32(rsc, 0, irq_enable | irq);
        QcomRpmhWrite writes[16];
        unsigned count = qcom_rpmh_active_request(&layout, NANOSIC_TCS_INDEX, address, value, 3, writes, 16);
        for (unsigned i = 0; i < count; ++i)
            mmio_write32(rsc, writes[i].offset, writes[i].value);

        BOOLEAN done = FALSE;
        for (unsigned attempt = 0; attempt < 25; ++attempt) {
            if ((mmio_read32(rsc, layout.irq_status) & irq) &&
                (mmio_read32(rsc, base + layout.status) & 1U)) {
                done = TRUE;
                break;
            }
            ws_sleep_ms(1);
        }
        if (!done) {
            mmio_write32(rsc, 0, (mmio_read32(rsc, 0) & ~irq) | (irq_enable & irq));
            return FALSE;
        }
        count = qcom_rpmh_finish(&layout, NANOSIC_TCS_INDEX, writes, 16);
        for (unsigned i = 0; i < count; ++i)
            mmio_write32(rsc, writes[i].offset, writes[i].value);
        mmio_write32(rsc, 0, (mmio_read32(rsc, 0) & ~irq) | (irq_enable & irq));
    }
    return TRUE;
}

static BOOLEAN nanosic_setup_rails(void) {
    volatile void *db = nanosic_map(NANOSIC_CMD_DB_BASE, NANOSIC_CMD_DB_SIZE);
    uint32_t *snapshot = ExAllocatePool2(POOL_FLAG_NON_PAGED, NANOSIC_CMD_DB_SIZE, NANOSIC_FIRMWARE_TAG);
    if (!db || !snapshot) {
        if (db) MmUnmapIoSpace((PVOID)db, NANOSIC_CMD_DB_SIZE);
        if (snapshot) ExFreePoolWithTag(snapshot, NANOSIC_FIRMWARE_TAG);
        return FALSE;
    }

    for (uint32_t i = 0; i < NANOSIC_CMD_DB_SIZE / sizeof(*snapshot); ++i)
        snapshot[i] = mmio_read32(db, i * sizeof(*snapshot));
    MmUnmapIoSpace((PVOID)db, NANOSIC_CMD_DB_SIZE);

    QcomRpmhResource rails[2];
    BOOLEAN found = qcom_cmd_db_find((const uint8_t *)snapshot, NANOSIC_CMD_DB_SIZE, "ldob12", &rails[0]) == 0
                 && qcom_cmd_db_find((const uint8_t *)snapshot, NANOSIC_CMD_DB_SIZE, "ldob13", &rails[1]) == 0;
    ExFreePoolWithTag(snapshot, NANOSIC_FIRMWARE_TAG);
    if (!found)
        return FALSE;

    volatile void *rsc = nanosic_map(SM8550_PA_APPS_RSC, NANOSIC_RSC_SIZE);
    if (!rsc)
        return FALSE;
    BOOLEAN ok = nanosic_vote_rails(rsc, rails);
    MmUnmapIoSpace((PVOID)rsc, NANOSIC_RSC_SIZE);
    return ok;
}

static BOOLEAN nanosic_vote_qup2_clocks(NANOSIC_EXT *ext) {
    static const uint32_t halts[] = {
        SM8550_GCC_QUP2_M_AHB_CBCR, SM8550_GCC_QUP2_S_AHB_CBCR,
        SM8550_GCC_QUP2_CORE_CBCR, SM8550_GCC_QUP2_CORE2X_CBCR, SM8550_GCC_QUP2_S1_CBCR
    };
    const uint32_t vote = SM8550_GCC_QUP2_M_AHB_BIT | SM8550_GCC_QUP2_S_AHB_BIT |
                          SM8550_GCC_QUP2_CORE_BIT | SM8550_GCC_QUP2_CORE_2X_BIT | SM8550_GCC_QUP2_S1_BIT;
    return ext && ext->gcc_va && geni_vote_clocks(ext->gcc_va, SM8550_GCC_VOTE_2, vote, halts, 5);
}

static BOOLEAN nanosic_init_i2c_regs(NANOSIC_EXT *ext) {
    if (!ext->i2c_va || ((mmio_read32(ext->i2c_va, GENI_FW_REVISION) >> 8) & 0xFFU) != GENI_PROTO_I2C)
        return FALSE;

    for (unsigned level = 0; level < TB_DFS_LEVELS; ++level) {
        uint32_t cfg = mmio_read32(ext->gcc_va, NANOSIC_QUP2_SE1_RCG + TB_RCG_PERF_CFG(level));
        uint32_t m = mmio_read32(ext->gcc_va, NANOSIC_QUP2_SE1_RCG + TB_RCG_PERF_M(level));
        uint32_t n = mmio_read32(ext->gcc_va, NANOSIC_QUP2_SE1_RCG + TB_RCG_PERF_N(level));
        if (tb_dfs_level_hz(cfg, m, n) != 19200000ULL)
            continue;
        mmio_write32(ext->i2c_va, 0x28, mmio_read32(ext->i2c_va, 0x28) | 0x7FU);
        mmio_write32(ext->i2c_va, 0xE30, mmio_read32(ext->i2c_va, 0xE30) | 0x0FU);
        mmio_write32(ext->i2c_va, 0x24, 0x7FU);
        mmio_write32(ext->i2c_va, 0x20, 1U);
        mmio_write32(ext->i2c_va, 0xE18, 0);
        mmio_write32(ext->i2c_va, 0x7C, level);
        /* Mainline i2c-qcom-geni.c exact 400.0 kHz Fast-Mode at 19.2 MHz (clk_div=2, t_high=5, t_low=12, t_cycle=24) */
        mmio_write32(ext->i2c_va, GENI_CLK_CFG, (2U << 4) | 1U);
        mmio_write32(ext->i2c_va, GENI_SCL_COUNTERS, (5U << 20) | (12U << 10) | 24U);
        break;
    }

    GeniIo io = { nanosic_reg_read, nanosic_reg_write, (void *)ext->i2c_va };
    uint32_t prev_done = ext->bus.done;
    uint32_t prev_failed = ext->bus.failed;
    uint32_t prev_timeouts = ext->bus.timeouts;
    if (geni_i2c_prepare(&ext->bus, &io, WN8030_ADDRESS, NULL) != 0)
        return FALSE;
    ext->bus.done = prev_done;
    ext->bus.failed = prev_failed;
    ext->bus.timeouts = prev_timeouts;
    return TRUE;
}

static BOOLEAN nanosic_setup_i2c(NANOSIC_EXT *ext) {
    ext->i2c_va = nanosic_map(SM8550_PA_QUP2_SE1_I2C, SM8550_QUP_SE_STRIDE);
    return nanosic_init_i2c_regs(ext);
}

static BOOLEAN nanosic_transfer_firmware(NANOSIC_EXT *ext, const uint8_t *image, uint32_t size) {
    uint32_t code_size;
    if (wn8030_image_check(image, size, &code_size))
        return FALSE;

    ws_sleep_ms(10);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, TRUE);
    ws_sleep_ms(20);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, TRUE);
    ws_sleep_ms(5);
    if (nanosic_rom_query(ext, WN8030_ROM_ID) != WN8030_BOOT_ID ||
        nanosic_rom_query(ext, WN8030_ROM_STATE) != Wn8030RomIdle)
        return FALSE;

    uint8_t command[1 + WN8030_DATA_COMMAND_BYTES];
    uint32_t length = wn8030_header_command(command, image, code_size);
    if (!nanosic_write_buffer(ext, command, length) || nanosic_rom_query(ext, WN8030_ROM_STATE) != Wn8030RomHeader)
        return FALSE;

    uint32_t next;
    for (uint32_t offset = 0; offset < code_size; offset = next) {
        length = wn8030_data_command(command, image, code_size, offset, &next);
        if (!length || !nanosic_write_buffer(ext, command, length))
            return FALSE;
    }
    if (!nanosic_rom_write(ext, WN8030_ROM_VERIFY))
        return FALSE;
    ws_sleep_ms(10);
    if (nanosic_rom_query(ext, WN8030_ROM_STATE) != Wn8030RomVerified || !nanosic_rom_write(ext, WN8030_ROM_BOOT))
        return FALSE;
    ws_sleep_ms(50);
    return TRUE;
}

static NTSTATUS nanosic_load_firmware(NANOSIC_EXT *ext) {
    static const WCHAR path[] = L"\\SystemRoot\\System32\\drivers\\MCU_Upgrade.bin";
    uint8_t *image;
    size_t size;
    NTSTATUS status = ws_read_file_alloc(path, NANOSIC_FIRMWARE_TAG, &image, &size);
    if (!NT_SUCCESS(status))
        return status;
    BOOLEAN ok = nanosic_transfer_firmware(ext, image, (uint32_t)size);
    ExFreePoolWithTag(image, NANOSIC_FIRMWARE_TAG);
    return ok ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
}

static NTSTATUS NanosicStart(PDEVICE_OBJECT Dev, PDEVICE_OBJECT Pdo, NANOSIC_EXT *ext) {
    ext->gcc_va = nanosic_map(SM8550_PA_GCC, 0x60000U);
    ext->tlmm_va = nanosic_map(SM8550_PA_TLMM, SM8550_SZ_TLMM);
    ext->gicd_va = nanosic_map(SM8550_PA_GICD, SM8550_SZ_GICD);
    ext->last_stray_pin = 0xFFFFFFFFU;
    if (!ext->tlmm_va || !nanosic_vote_qup2_clocks(ext))
        return STATUS_DEVICE_NOT_READY;

    sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, FALSE);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, FALSE);
    /* Match mainline sm8550-xiaomi-sheng.dts nanosic_mcu_default pinctrl (GPIO 62 bias-disable) */
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_STATUS, 0, 0, TLMM_PULL_NONE, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_RESET, 0, 0, TLMM_PULL_NONE, TRUE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, 0, 0, TLMM_PULL_DOWN, TRUE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 0, 0, TLMM_PULL_NONE, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, 60, 1, 0, TLMM_PULL_NONE, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, 61, 1, 0, TLMM_PULL_NONE, FALSE);
    if (!nanosic_setup_rails() || !nanosic_setup_i2c(ext)) {
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart: FAIL rails/i2c\r\n");
        return STATUS_DEVICE_NOT_READY;
    }

    NTSTATUS status = nanosic_load_firmware(ext);
    if (!NT_SUCCESS(status)) {
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart: FAIL load_firmware\r\n");
        return status;
    }
    /* Read initial Hall sensors (GPIO 171 lid, GPIO 172 tablet fold-back, active-low) and sync MCU */
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_HALL_LID, 0U, 0U, TLMM_PULL_UP, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_HALL_TABLET, 0U, 0U, TLMM_PULL_UP, FALSE);
    BOOLEAN init_lid = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID);
    BOOLEAN init_tab = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
    __atomic_store_n(&ext->lid_closed, init_lid ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->tablet_mode, init_tab ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->input_enabled, (!init_lid && !init_tab) ? 1 : 0, __ATOMIC_RELEASE);

    ws_sleep_ms(20);
    BOOLEAN pwr_ok = nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U);
    ws_sleep_ms(10);
    nanosic_apply_input_state(ext);
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart v2.5.4.0: OK KbdPluginIPC+MiAuth(QTEE+retry)+isr_stray_defend+gic240_stuck_selfheal+2s_wd\r\n");

    ext->keyboard_attached = pwr_ok;
    ext->auth_epoch = 1U;
    ext->auth_uid_valid = FALSE;
    __atomic_store_n(&ext->auth_req_gen, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->auth_busy, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->auth_token_ready, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->input_mode, PTP_INPUT_MODE_MOUSE, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->selective_reporting, 0x03U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->work_events, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->pending_irqs, 0U, __ATOMIC_RELAXED);
    ExInitializeRundownProtection(&ext->work_rundown);
    KeInitializeDpc(&ext->irq_dpc, NanosicIrqDpc, ext);
    ext->work_item = IoAllocateWorkItem(Dev);
    if (!ext->work_item)
        return STATUS_INSUFFICIENT_RESOURCES;

    /* Subscribe to interrupt-driven Hall state notifications from WinQcomSensors (ZERO polling) */
    {
        static const WCHAR cb_name[] = L"\\Callback\\ShengHallState";
        UNICODE_STRING u;
        OBJECT_ATTRIBUTES oa;
        RtlInitUnicodeString(&u, cb_name);
        InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&ext->hall_cb_obj, &oa, TRUE, TRUE)) && ext->hall_cb_obj) {
            ext->hall_cb_reg = ExRegisterCallback(ext->hall_cb_obj, NanosicHallCallback, ext);
        }
    }

    /* Publish POGO keyboard attach/detach to QcomAudio -> ADSP XM_BATT_KEYBOARD_PLUGIN (0xe4) */
    {
        static const WCHAR pub_name[] = L"\\Callback\\WinShengKbdPlugin";
        static const WCHAR req_name[] = L"\\Callback\\WinShengKbdReq";
        UNICODE_STRING uPub, uReq;
        OBJECT_ATTRIBUTES oaPub, oaReq;
        RtlInitUnicodeString(&uPub, pub_name);
        InitializeObjectAttributes(&oaPub, &uPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&ext->kbd_pub_cb, &oaPub, TRUE, TRUE);

        RtlInitUnicodeString(&uReq, req_name);
        InitializeObjectAttributes(&oaReq, &uReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&ext->kbd_req_cb, &oaReq, TRUE, TRUE)) && ext->kbd_req_cb) {
            ext->kbd_req_reg = ExRegisterCallback(ext->kbd_req_cb, NanosicKbdReqCb, ext);
        }
    }

    IO_CONNECT_INTERRUPT_PARAMETERS connection = {0};
    connection.Version = CONNECT_LINE_BASED;
    connection.LineBased.PhysicalDeviceObject = Pdo;
    connection.LineBased.InterruptObject = &ext->irq_obj;
    connection.LineBased.ServiceRoutine = NanosicIsr;
    connection.LineBased.ServiceContext = Dev;
    status = IoConnectInterruptEx(&connection);
    if (NT_SUCCESS(status)) {
        uint32_t stray_pin = 0xFFFFFFFFU, stray_cfg = 0U;
        uint32_t stray_cnt = sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, &stray_pin, &stray_cfg);
        if (stray_cnt > 0U) {
            char line[96];
            size_t pos = 0;
            nanosic_append_str(line, &pos, sizeof(line), "TLMM: masked stray=");
            nanosic_append_u32(line, &pos, sizeof(line), stray_cnt);
            nanosic_append_str(line, &pos, sizeof(line), " first_pin=");
            nanosic_append_u32(line, &pos, sizeof(line), stray_pin);
            nanosic_append_str(line, &pos, sizeof(line), "\r\n");
            line[pos] = 0;
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
        }
        hid_enable_read(&ext->read);
        __atomic_store_n(&ext->in_d3, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&ext->in_s0ix, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&ext->stopping, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&ext->started, 1, __ATOMIC_RELEASE);
        (void)PoRegisterPowerSettingCallback(Dev, kGuidLowPowerEpoch, NanosicLowPowerEpochCb, ext, &ext->lpe_reg);
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        KeInitializeEvent(&ext->stop_ev, NotificationEvent, FALSE);
        KeInitializeEvent(&ext->auth_wake_ev, SynchronizationEvent, FALSE);
        HANDLE th = NULL;
        if (NT_SUCCESS(PsCreateSystemThread(&th, 0x001FFFFFUL, NULL, NULL, NULL, NanosicKeepaliveThread, ext)) && th) {
            (void)ObReferenceObjectByHandle(th, 0x001FFFFFUL, NULL, KernelMode, &ext->keepalive_thread, NULL);
            ZwClose(th);
        }
        HANDLE ath = NULL;
        if (NT_SUCCESS(PsCreateSystemThread(&ath, 0x001FFFFFUL, NULL, NULL, NULL, NanosicAuthThread, ext)) && ath) {
            (void)ObReferenceObjectByHandle(ath, 0x001FFFFFUL, NULL, KernelMode, &ext->auth_thread, NULL);
            ZwClose(ath);
        }
        /* Immediately publish initial keyboard attach state to QcomAudio */
        nanosic_notify_kbd_plugin(ext);
        /* Immediately drain any attach/auth frame that arrived during the 50 ms MCU boot window */
        __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_SYNC, __ATOMIC_SEQ_CST);
        KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    }
    return status;
}

static VOID NanosicStop(NANOSIC_EXT *ext) {
    __atomic_store_n(&ext->stopping, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->started, 0, __ATOMIC_RELEASE);
    if (ext->kbd_req_reg) {
        ExUnregisterCallback(ext->kbd_req_reg);
        ext->kbd_req_reg = NULL;
    }
    if (ext->kbd_req_cb) {
        ObDereferenceObject(ext->kbd_req_cb);
        ext->kbd_req_cb = NULL;
    }
    if (ext->kbd_pub_cb) {
        ObDereferenceObject(ext->kbd_pub_cb);
        ext->kbd_pub_cb = NULL;
    }
    if (ext->lpe_reg) {
        PoUnregisterPowerSettingCallback(ext->lpe_reg);
        ext->lpe_reg = NULL;
    }
    if (ext->keepalive_thread) {
        KeSetEvent(&ext->stop_ev, 0, FALSE);
        KeWaitForSingleObject(ext->keepalive_thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(ext->keepalive_thread);
        ext->keepalive_thread = NULL;
    }
    if (ext->auth_thread) {
        KeSetEvent(&ext->auth_wake_ev, 0, FALSE);
        KeWaitForSingleObject(ext->auth_thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(ext->auth_thread);
        ext->auth_thread = NULL;
    }
    if (ext->hall_cb_reg) {
        ExUnregisterCallback(ext->hall_cb_reg);
        ext->hall_cb_reg = NULL;
    }
    if (ext->hall_cb_obj) {
        ObDereferenceObject(ext->hall_cb_obj);
        ext->hall_cb_obj = NULL;
    }
    hid_stop_reads(&ext->read, STATUS_DEVICE_NOT_READY);
    if (ext->irq_obj) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
        IO_DISCONNECT_INTERRUPT_PARAMETERS connection = { CONNECT_LINE_BASED, { ext->irq_obj } };
        IoDisconnectInterruptEx(&connection);
        ext->irq_obj = NULL;
    }
    if (ext->work_item) {
        ExWaitForRundownProtectionRelease(&ext->work_rundown);
        KeRemoveQueueDpc(&ext->irq_dpc);
        KeFlushQueuedDpcs();
        IoFreeWorkItem(ext->work_item);
        ext->work_item = NULL;
    }
    if (ext->gicd_va) { MmUnmapIoSpace((PVOID)ext->gicd_va, SM8550_SZ_GICD); ext->gicd_va = NULL; }
    if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
    if (ext->i2c_va)  { MmUnmapIoSpace((PVOID)ext->i2c_va, SM8550_QUP_SE_STRIDE); ext->i2c_va = NULL; }
    if (ext->gcc_va)  { MmUnmapIoSpace((PVOID)ext->gcc_va, 0x60000U); ext->gcc_va = NULL; }
}

static NTSTATUS NanosicPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_EXT *ext = get_ext(Dev);
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    UCHAR minor = IoGetCurrentIrpStackLocation(Irp)->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS status = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(h->NextDeviceObject, Irp)) {
            status = Irp->IoStatus.Status;
            if (NT_SUCCESS(status))
                status = NanosicStart(Dev, h->PhysicalDeviceObject, ext);
        }
        if (!NT_SUCCESS(status))
            NanosicStop(ext);
        hid_complete_irp(Irp, status, 0);
        return status;
    }
    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL || minor == IRP_MN_REMOVE_DEVICE)
        NanosicStop(ext);

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Fdo) {
    (void)DriverObject;
    NANOSIC_EXT *ext = get_ext(Fdo);
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->backlight_level = 40U;
    Fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static NTSTATUS NanosicPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    NANOSIC_EXT *ext = get_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    if (sl->MinorFunction == IRP_MN_SET_POWER && sl->Parameters.Power.Type == DevicePowerState) {
        if (sl->Parameters.Power.State != PowerDeviceD0) {
            __atomic_store_n(&ext->in_d3, 1, __ATOMIC_RELEASE);
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Power: D3 (keepalive preserved)\r\n");
        } else {
            __atomic_store_n(&ext->in_d3, 0, __ATOMIC_RELEASE);
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Power: D0\r\n");
            if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) && ext->tlmm_va && ext->irq_obj) {
                (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
                if ((mmio_read32(ext->tlmm_va, TLMM_GPIO_INTR_CFG(SHENG_GPIO_KBD_IRQ)) & 0xFFU) != 0x77U)
                    sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
                __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_RESUME, __ATOMIC_SEQ_CST);
                KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
            }
        }
    }
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicPassThrough(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static VOID NanosicUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    qcom_devauth_shutdown();
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    DriverObject->DriverUnload = NanosicUnload;
    DriverObject->DriverExtension->AddDevice = NanosicAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = NanosicPassThrough;
    DriverObject->MajorFunction[IRP_MJ_INTERNAL_DEVICE_CONTROL] = NanosicInternalIoctl;
    DriverObject->MajorFunction[IRP_MJ_POWER] = NanosicPower;
    DriverObject->MajorFunction[IRP_MJ_PNP] = NanosicPnp;

    HID_MINIDRIVER_REGISTRATION reg = { 1, DriverObject, RegistryPath, sizeof(NANOSIC_EXT), FALSE, {0} };
    return HidRegisterMinidriver(&reg);
}
