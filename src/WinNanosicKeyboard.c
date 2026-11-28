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
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_qup_clocks.h"
#include "win_file_log.h"
#include "GeniI2c.h"
#include "QcomRpmh.h"
#include "TouchBoard.h"
#include "Wn8030.h"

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

#define NANOSIC_VENDOR_ID       0x15D9U
#define NANOSIC_PRODUCT_ID      0x00A3U

#define REPORT_ID_KEYBOARD      0x05U
#define REPORT_ID_CONSUMER      0x06U
#define REPORT_ID_TOUCHPAD      0x19U
#define REPORT_ID_VENDOR_PKT    0x22U

/* Combined HID Report Descriptor: Keyboard (0x05) + Consumer (0x06) + Precision Touchpad (0x19) */
static const uint8_t g_NanosicReportDesc[] = {
    /* ---- Collection 1: Keyboard (Report ID 0x05) ---- */
    0x05, 0x01,        /* Usage Page (Generic Desktop Ctrls) */
    0x09, 0x06,        /* Usage (Keyboard) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, 0x05,        /*   Report ID (5) */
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
    0x85, 0x06,        /*   Report ID (6) */
    0x19, 0x00, 0x2A, 0xFF, 0x02,
    0x15, 0x00, 0x26, 0xFF, 0x02,
    0x75, 0x10, 0x95, 0x01,
    0x81, 0x00,        /*   Input (16-bit Consumer usage) */
    0xC0,

    /* ---- Collection 3: Windows Precision Touchpad (Report ID 0x19) ---- */
    0x05, 0x0D,        /* Usage Page (Digitizer) */
    0x09, 0x05,        /* Usage (Touch Pad) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, 0x19,        /*   Report ID (25) */
    0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45, 0x01,
    0x75, 0x01, 0x95, 0x02,
    0x05, 0x09, 0x09, 0x01, 0x09, 0x02,
    0x81, 0x02,        /*   Buttons 1..2 */
    0x95, 0x06, 0x81, 0x01,
    /* Finger 1 */
    0x05, 0x0D, 0x09, 0x22, 0xA1, 0x02,
    0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
    0x09, 0x32, 0x81, 0x02, 0x09, 0x47, 0x81, 0x02,
    0x95, 0x05, 0x81, 0x03,
    0x75, 0x08, 0x09, 0x51, 0x95, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x15, 0x00, 0x26, 0xE7, 0x0B, 0x75, 0x10,
    0x55, 0x0D, 0x65, 0x13, 0x09, 0x30, 0x35, 0x00, 0x46, 0x61, 0x0E, 0x81, 0x02,
    0x09, 0x31, 0x26, 0xEF, 0x07, 0x46, 0x89, 0x08, 0x81, 0x02,
    0xC0,
    /* Finger 2 */
    0xA1, 0x02,
    0x05, 0x0D, 0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
    0x09, 0x32, 0x81, 0x02, 0x09, 0x47, 0x81, 0x02,
    0x95, 0x05, 0x81, 0x03,
    0x75, 0x08, 0x09, 0x51, 0x95, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x15, 0x00, 0x26, 0xE7, 0x0B, 0x75, 0x10,
    0x55, 0x0D, 0x65, 0x13, 0x09, 0x30, 0x35, 0x00, 0x46, 0x61, 0x0E, 0x81, 0x02,
    0x09, 0x31, 0x26, 0xEF, 0x07, 0x46, 0x89, 0x08, 0x81, 0x02,
    0xC0,
    /* Finger 3 */
    0xA1, 0x02,
    0x05, 0x0D, 0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
    0x09, 0x32, 0x81, 0x02, 0x09, 0x47, 0x81, 0x02,
    0x95, 0x05, 0x81, 0x03,
    0x75, 0x08, 0x09, 0x51, 0x95, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x15, 0x00, 0x26, 0xE7, 0x0B, 0x75, 0x10,
    0x55, 0x0D, 0x65, 0x13, 0x09, 0x30, 0x35, 0x00, 0x46, 0x61, 0x0E, 0x81, 0x02,
    0x09, 0x31, 0x26, 0xEF, 0x07, 0x46, 0x89, 0x08, 0x81, 0x02,
    0xC0,
    /* Contact Count + Max Contacts Feature (0x55) */
    0x05, 0x0D, 0x09, 0x54, 0x95, 0x01, 0x75, 0x08, 0x15, 0x00, 0x25, 0x08, 0x81, 0x02,
    0x09, 0x55, 0xB1, 0x02,
    0xC0
};

static const HID_DESCRIPTOR g_NanosicHidDesc = {
    sizeof(HID_DESCRIPTOR), 0x21, 0x0100, 0x00, 0x01,
    { { 0x22, (USHORT)sizeof(g_NanosicReportDesc) } }
};

typedef struct _NANOSIC_EXT {
    volatile void *gcc_va;
    volatile void *tlmm_va;
    volatile void *i2c_va;
    GeniI2c        bus;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    PIO_WORKITEM   work_item;
    HID_READ_SLOT  read;
    EX_RUNDOWN_REF work_rundown;
    volatile ULONG work_events;
    volatile LONG  started;
    volatile LONG  work_queued;
    BOOLEAN        keyboard_attached;
    uint8_t        backlight_level;
    BOOLEAN        capslock_on;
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

static BOOLEAN nanosic_wait_transfer(GeniI2c *bus) {
    for (unsigned phase = 0; phase < 3; ++phase) {
        for (unsigned i = 0; i < (phase == 0 ? 10000U : 100U); ++i) {
            int result = geni_i2c_poll(bus);
            if (result != GeniPending)
                return result == GeniDone;
            KeStallExecutionProcessor(5);
        }
        if (geni_i2c_timeout(bus) != GeniPending)
            break;
    }
    return FALSE;
}

static BOOLEAN nanosic_write_buffer(NANOSIC_EXT *ext, const uint8_t *data, uint32_t length) {
    return geni_i2c_start_write_buffer(&ext->bus, data, length) == 0 && nanosic_wait_transfer(&ext->bus);
}

static BOOLEAN nanosic_rom_write(NANOSIC_EXT *ext, uint8_t value) {
    return geni_i2c_start_write(&ext->bus, WN8030_REG_WRITE, value) == 0 && nanosic_wait_transfer(&ext->bus);
}

static int nanosic_rom_query(NANOSIC_EXT *ext, uint8_t command) {
    if (!nanosic_rom_write(ext, command) || geni_i2c_start_read(&ext->bus, WN8030_REG_WRITE) ||
        !nanosic_wait_transfer(&ext->bus))
        return -1;
    return ext->bus.data;
}

static void nanosic_write_cmd(NANOSIC_EXT *ext, uint8_t command, uint8_t value) {
    uint8_t frame[1 + WN8030_COMMAND_BYTES];
    uint32_t size = wn8030_control(frame, command, &value, 1);
    if (size)
        nanosic_write_buffer(ext, frame, size);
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

static void nanosic_complete_hid_report(NANOSIC_EXT *ext, const uint8_t *src, size_t len) {
    PIRP irp = hid_take_read(&ext->read, FALSE);
    if (!irp) return;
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
}

static VOID NanosicReadFrame(NANOSIC_EXT *ext) {
    static const uint8_t reg = WN8030_REG_READ;
    uint8_t buf[WN8030_FRAME_BYTES];
    if (geni_i2c_start_read_buffer(&ext->bus, &reg, 1, buf, sizeof(buf)) ||
        !nanosic_wait_transfer(&ext->bus) || buf[0] != 0x57U || buf[2] == 0)
        return;

    uint8_t report_id = buf[3];
    if (report_id == REPORT_ID_KEYBOARD) {
        nanosic_complete_hid_report(ext, &buf[3], 9);
    } else if (report_id == REPORT_ID_CONSUMER) {
        nanosic_complete_hid_report(ext, &buf[3], 3);
    } else if (report_id == REPORT_ID_TOUCHPAD) {
        uint8_t tp[WN8030_TOUCHPAD_REPORT];
        wn8030_touchpad_report(&buf[3], tp);
        nanosic_complete_hid_report(ext, tp, sizeof(tp));
    } else if (buf[5] == 0x38U && buf[6] == 0x80U && buf[7] == 0xA2U) {
        /* POGO keyboard attach / detach notification from WN8012 */
        if ((buf[12] & 0x03U) == 0x03U && !ext->keyboard_attached) {
            ext->keyboard_attached = TRUE;
            nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED) ? 0xFDU : 0xFCU);
            nanosic_set_touchpad(ext, TRUE);
            nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));
        } else if ((buf[12] & 0x03U) == 0x00U && ext->keyboard_attached) {
            ext->keyboard_attached = FALSE;
        }
    }
}

static VOID NanosicIrqWork(PDEVICE_OBJECT Dev, PVOID Context) {
    (void)Dev;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    ULONG events = __atomic_exchange_n(&ext->work_events, 0, __ATOMIC_ACQ_REL);
    if (events & NANOSIC_EVENT_INPUT)
        NanosicReadFrame(ext);
    if (events & NANOSIC_EVENT_LED)
        nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED) ? 0xFDU : 0xFCU);
    if (events & NANOSIC_EVENT_BACKLIGHT)
        nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));

    __atomic_store_n(&ext->work_queued, 0, __ATOMIC_RELEASE);
    if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&ext->work_events, __ATOMIC_ACQUIRE))
        KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    ExReleaseRundownProtection(&ext->work_rundown);
}

static VOID NanosicIrqDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2) {
    (void)Dpc; (void)Arg1; (void)Arg2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)DeferredContext;
    if (!__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
        !ExAcquireRundownProtection(&ext->work_rundown))
        return;
    if (__atomic_exchange_n(&ext->work_queued, 1, __ATOMIC_ACQ_REL) == 0)
        IoQueueWorkItem(ext->work_item, NanosicIrqWork, CriticalWorkQueue, ext);
    else
        ExReleaseRundownProtection(&ext->work_rundown);
}

static BOOLEAN NanosicIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)ServiceContext;
    NANOSIC_EXT *ext = get_ext(dev);
    if (!sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ))
        return FALSE;
    sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
    __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_INPUT, __ATOMIC_RELEASE);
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
        a->VendorID = NANOSIC_VENDOR_ID; a->ProductID = NANOSIC_PRODUCT_ID; a->VersionNumber = 0x0100;
        st = STATUS_SUCCESS; info = sizeof(HID_DEVICE_ATTRIBUTES);
    } else if ((code == IOCTL_HID_WRITE_REPORT || code == IOCTL_HID_SET_FEATURE) && Irp->UserBuffer &&
               sl->Parameters.DeviceIoControl.InputBufferLength >= sizeof(HID_XFER_PACKET)) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer || packet->reportBufferLen < 2) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
                   !ExAcquireRundownProtection(&ext->work_rundown)) {
            st = STATUS_DEVICE_NOT_READY;
        } else {
            if (code == IOCTL_HID_WRITE_REPORT && packet->reportId == REPORT_ID_KEYBOARD) {
                __atomic_store_n(&ext->capslock_on, (packet->reportBuffer[1] & 0x02U) != 0, __ATOMIC_RELAXED);
                __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_LED, __ATOMIC_RELEASE);
                st = STATUS_SUCCESS; info = 2;
            } else if (code == IOCTL_HID_SET_FEATURE && packet->reportId == REPORT_ID_TOUCHPAD) {
                __atomic_store_n(&ext->backlight_level, packet->reportBuffer[1], __ATOMIC_RELAXED);
                __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_BACKLIGHT, __ATOMIC_RELEASE);
                st = STATUS_SUCCESS; info = 2;
            }
            if (NT_SUCCESS(st) && __atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
                KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
            ExReleaseRundownProtection(&ext->work_rundown);
        }
    } else if (code == IOCTL_HID_GET_FEATURE && Irp->UserBuffer && out_len >= sizeof(HID_XFER_PACKET)) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (packet->reportId == REPORT_ID_TOUCHPAD && packet->reportBuffer && packet->reportBufferLen >= 2) {
            packet->reportBuffer[0] = REPORT_ID_TOUCHPAD;
            packet->reportBuffer[1] = 3;
            st = STATUS_SUCCESS; info = 2;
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

static BOOLEAN nanosic_setup_i2c(NANOSIC_EXT *ext) {
    ext->i2c_va = nanosic_map(SM8550_PA_QUP2_SE1_I2C, SM8550_QUP_SE_STRIDE);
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
        mmio_write32(ext->i2c_va, GENI_CLK_CFG, (2U << 4) | 1U);
        mmio_write32(ext->i2c_va, GENI_SCL_COUNTERS, (5U << 20) | (11U << 10) | 22U);
        break;
    }

    GeniIo io = { nanosic_reg_read, nanosic_reg_write, (void *)ext->i2c_va };
    return geni_i2c_prepare(&ext->bus, &io, WN8030_ADDRESS, NULL) == 0;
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
    static const uint32_t halts[] = {
        SM8550_GCC_QUP2_M_AHB_CBCR, SM8550_GCC_QUP2_S_AHB_CBCR,
        SM8550_GCC_QUP2_CORE_CBCR, SM8550_GCC_QUP2_CORE2X_CBCR, SM8550_GCC_QUP2_S1_CBCR
    };
    const uint32_t vote = SM8550_GCC_QUP2_M_AHB_BIT | SM8550_GCC_QUP2_S_AHB_BIT |
                          SM8550_GCC_QUP2_CORE_BIT | SM8550_GCC_QUP2_CORE_2X_BIT | SM8550_GCC_QUP2_S1_BIT;
    ext->gcc_va = nanosic_map(SM8550_PA_GCC, 0x60000U);
    ext->tlmm_va = nanosic_map(SM8550_PA_TLMM, SM8550_SZ_TLMM);
    if (!ext->tlmm_va || !geni_vote_clocks(ext->gcc_va, SM8550_GCC_VOTE_2, vote, halts, 5))
        return STATUS_DEVICE_NOT_READY;

    sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, FALSE);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_RESET, 0, 0, TLMM_PULL_NONE, TRUE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, 0, 0, TLMM_PULL_DOWN, TRUE);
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
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart: OK fw_loaded+irq_arming\r\n");

    ext->keyboard_attached = FALSE;
    __atomic_store_n(&ext->work_events, 0, __ATOMIC_RELAXED);
    ExInitializeRundownProtection(&ext->work_rundown);
    KeInitializeDpc(&ext->irq_dpc, NanosicIrqDpc, ext);
    ext->work_item = IoAllocateWorkItem(Dev);
    if (!ext->work_item)
        return STATUS_INSUFFICIENT_RESOURCES;

    IO_CONNECT_INTERRUPT_PARAMETERS connection = {0};
    connection.Version = CONNECT_LINE_BASED;
    connection.LineBased.PhysicalDeviceObject = Pdo;
    connection.LineBased.InterruptObject = &ext->irq_obj;
    connection.LineBased.ServiceRoutine = NanosicIsr;
    connection.LineBased.ServiceContext = Dev;
    status = IoConnectInterruptEx(&connection);
    if (NT_SUCCESS(status)) {
        hid_enable_read(&ext->read);
        __atomic_store_n(&ext->started, 1, __ATOMIC_RELEASE);
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
    }
    return status;
}

static VOID NanosicStop(NANOSIC_EXT *ext) {
    __atomic_store_n(&ext->started, 0, __ATOMIC_RELEASE);
    PIRP read = hid_take_read(&ext->read, TRUE);
    if (read)
        hid_complete_irp(read, STATUS_DEVICE_NOT_READY, 0);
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
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicPassThrough(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static VOID NanosicUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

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
