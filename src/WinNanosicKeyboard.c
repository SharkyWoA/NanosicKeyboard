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
#include "sm8550_geni.h"

#define NANOSIC_VENDOR_ID       0x15D9U
#define NANOSIC_PRODUCT_ID      0x00A3U
#define NANOSIC_I2C_READ_REG    0x4CU
#define NANOSIC_I2C_WRITE_REG   0x5CU
#define NANOSIC_I2C_READ_LEN    68U
#define NANOSIC_I2C_WRITE_LEN   66U
#define NANOSIC_MAGIC_0         0x57U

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
    BOOLEAN        clocks_ok;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    PIO_WORKITEM   work_item;
    KSPIN_LOCK     queue_lock;
    PIRP           pending_read_irp;
    volatile LONG  work_queued;
    BOOLEAN        keyboard_attached;
    uint8_t        backlight_level;
    BOOLEAN        capslock_on;
} NANOSIC_EXT;

static NANOSIC_EXT *get_ext(PDEVICE_OBJECT Dev) {
    return (NANOSIC_EXT *)((HID_DEVICE_EXTENSION *)Dev->DeviceExtension)->MiniDeviceExtension;
}

static uint8_t nanosic_checksum8(const uint8_t *data, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) sum = (uint8_t)(sum + data[i]);
    return sum;
}

static void nanosic_write_cmd(NANOSIC_EXT *ext, uint8_t cmd_id, uint8_t value) {
    if (!ext->i2c_va) return;
    uint8_t frame[1 + NANOSIC_I2C_WRITE_LEN];
    for (size_t i = 0; i < sizeof(frame); i++) frame[i] = 0;
    frame[0] = NANOSIC_I2C_WRITE_REG; /* reg 0x5C */
    frame[1] = 0x32;
    frame[2] = 0x00;
    frame[3] = 0x4E;
    frame[4] = 0x31;
    frame[5] = 0x80;
    frame[6] = 0x38;
    frame[7] = cmd_id;
    frame[8] = 0x01;
    frame[9] = value;
    frame[10] = nanosic_checksum8(&frame[3], 7);
    geni_i2c_write(ext->i2c_va, SHENG_I2C_NANOSIC_ADDR, frame, sizeof(frame));
}

static void nanosic_set_indicator_led(NANOSIC_EXT *ext, uint8_t state) {
    nanosic_write_cmd(ext, 0x2EU, state);
}

static void nanosic_set_backlight(NANOSIC_EXT *ext, uint8_t brightness) {
    if (brightness > 100U) brightness = 100U;
    ext->backlight_level = brightness;
    nanosic_write_cmd(ext, 0x23U, brightness);
}

static void nanosic_set_touchpad(NANOSIC_EXT *ext, BOOLEAN enable) {
    nanosic_write_cmd(ext, 0x21U, enable ? 1U : 0U);
}

static void nanosic_complete_hid_report(NANOSIC_EXT *ext, const uint8_t *src, size_t len) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->queue_lock);
    PIRP irp = ext->pending_read_irp;
    ext->pending_read_irp = NULL;
    KeReleaseSpinLock(&ext->queue_lock, irql);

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

static VOID NanosicIrqWork(PDEVICE_OBJECT Dev, PVOID Context) {
    (void)Context;
    NANOSIC_EXT *ext = get_ext(Dev);
    __atomic_store_n(&ext->work_queued, 0, __ATOMIC_RELEASE);
    if (!ext->i2c_va) return;

    uint8_t reg = NANOSIC_I2C_READ_REG;
    if (!NT_SUCCESS(geni_i2c_write(ext->i2c_va, SHENG_I2C_NANOSIC_ADDR, &reg, 1))) return;

    uint8_t buf[NANOSIC_I2C_READ_LEN];
    if (!NT_SUCCESS(geni_i2c_read(ext->i2c_va, SHENG_I2C_NANOSIC_ADDR, buf, sizeof(buf)))) return;
    if (buf[0] != NANOSIC_MAGIC_0 || buf[2] == 0x00U) return;

    uint8_t report_id = buf[3];
    if (report_id == REPORT_ID_KEYBOARD) {
        nanosic_complete_hid_report(ext, &buf[3], 9);
    } else if (report_id == REPORT_ID_CONSUMER) {
        nanosic_complete_hid_report(ext, &buf[3], 3);
    } else if (report_id == REPORT_ID_TOUCHPAD) {
        nanosic_complete_hid_report(ext, &buf[3], 21);
    } else if (buf[5] == 0x38U && buf[6] == 0x80U && buf[7] == 0xA2U) {
        /* POGO keyboard attach / detach notification from WN8012 */
        if ((buf[12] & 0x03U) == 0x03U && !ext->keyboard_attached) {
            ext->keyboard_attached = TRUE;
            nanosic_set_indicator_led(ext, ext->capslock_on ? 0xFDU : 0xFCU);
            nanosic_set_touchpad(ext, TRUE);
            nanosic_set_backlight(ext, ext->backlight_level);
        } else if ((buf[12] & 0x03U) == 0x00U && ext->keyboard_attached) {
            ext->keyboard_attached = FALSE;
        }
    }
}

static VOID NanosicIrqDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2) {
    (void)Dpc; (void)Arg1; (void)Arg2;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)DeferredContext;
    NANOSIC_EXT *ext = get_ext(dev);
    if (ext->work_item && __atomic_exchange_n(&ext->work_queued, 1, __ATOMIC_ACQ_REL) == 0) {
        IoQueueWorkItem(ext->work_item, NanosicIrqWork, CriticalWorkQueue, NULL);
    }
}

static BOOLEAN NanosicIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)ServiceContext;
    NANOSIC_EXT *ext = get_ext(dev);
    if (ext->tlmm_va && sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ)) {
        sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
    }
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
    } else if (code == IOCTL_HID_WRITE_REPORT && Irp->UserBuffer) {
        uint8_t *b = (uint8_t *)Irp->UserBuffer;
        if (b[0] == REPORT_ID_KEYBOARD) {
            ext->capslock_on = (b[1] & 0x02U) ? TRUE : FALSE;
            nanosic_set_indicator_led(ext, ext->capslock_on ? 0xFDU : 0xFCU);
        }
        st = STATUS_SUCCESS; info = 2;
    } else if (code == IOCTL_HID_SET_FEATURE && Irp->UserBuffer) {
        nanosic_set_backlight(ext, *(uint8_t *)Irp->UserBuffer);
        st = STATUS_SUCCESS;
    } else if (code == IOCTL_HID_GET_FEATURE && Irp->UserBuffer && out_len >= 2) {
        uint8_t *b = (uint8_t *)Irp->UserBuffer;
        b[0] = REPORT_ID_TOUCHPAD;
        b[1] = 3; /* 3 simultaneous contacts */
        st = STATUS_SUCCESS; info = 2;
    } else if (code == IOCTL_HID_READ_REPORT) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->queue_lock);
        IoMarkIrpPending(Irp);
        ext->pending_read_irp = Irp;
        KeReleaseSpinLock(&ext->queue_lock, irql);
        return STATUS_PENDING;
    }

    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static NTSTATUS NanosicPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_EXT *ext = get_ext(Dev);
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);

    if (sl->MinorFunction == IRP_MN_START_DEVICE) {
        static const uint32_t kQup2Halts[5] = {
            SM8550_GCC_QUP2_M_AHB_CBCR,  SM8550_GCC_QUP2_S_AHB_CBCR,
            SM8550_GCC_QUP2_CORE_CBCR,   SM8550_GCC_QUP2_CORE2X_CBCR,
            SM8550_GCC_QUP2_S1_CBCR
        };
        const uint32_t kQup2Vote = SM8550_GCC_QUP2_M_AHB_BIT | SM8550_GCC_QUP2_S_AHB_BIT |
                                   SM8550_GCC_QUP2_CORE_BIT | SM8550_GCC_QUP2_CORE_2X_BIT |
                                   SM8550_GCC_QUP2_S1_BIT;
        PHYSICAL_ADDRESS gcc_pa;  gcc_pa.QuadPart  = (LONGLONG)SM8550_PA_GCC;
        PHYSICAL_ADDRESS tlmm_pa; tlmm_pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
        PHYSICAL_ADDRESS i2c_pa;  i2c_pa.QuadPart  = (LONGLONG)SM8550_PA_QUP2_SE1_I2C;
        ext->gcc_va    = MmMapIoSpace(gcc_pa, 0x60000U, MmNonCached);
        ext->tlmm_va   = MmMapIoSpace(tlmm_pa, SM8550_SZ_TLMM, MmNonCached);
        ext->clocks_ok = geni_vote_clocks(ext->gcc_va, SM8550_GCC_VOTE_2, kQup2Vote, kQup2Halts, 5);
        if (ext->clocks_ok) {
            ext->i2c_va = MmMapIoSpace(i2c_pa, SM8550_QUP_SE_STRIDE, MmNonCached);
            if (ext->i2c_va) {
                uint32_t proto = (mmio_read32(ext->i2c_va, GENI_FW_REVISION) >> 8) & 0xFFU;
                if (proto == GENI_PROTO_I2C) {
                    geni_setup_fifo_packing(ext->i2c_va);
                } else {
                    MmUnmapIoSpace((PVOID)ext->i2c_va, SM8550_QUP_SE_STRIDE);
                    ext->i2c_va = NULL;
                }
            }
        }
        if (ext->tlmm_va) {
            sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, TRUE);
            sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, TRUE);
        }
        KeInitializeDpc(&ext->irq_dpc, NanosicIrqDpc, Dev);
        ext->work_item = IoAllocateWorkItem(Dev);

        if (ext->i2c_va) {
            IO_CONNECT_INTERRUPT_PARAMETERS p;
            for (size_t i = 0; i < sizeof(p); i++) ((uint8_t *)&p)[i] = 0;
            p.Version = CONNECT_LINE_BASED;
            p.LineBased.PhysicalDeviceObject = h->PhysicalDeviceObject;
            p.LineBased.InterruptObject = &ext->irq_obj;
            p.LineBased.ServiceRoutine = NanosicIsr;
            p.LineBased.ServiceContext = Dev;
            IoConnectInterruptEx(&p);
        }
    } else if (sl->MinorFunction == IRP_MN_REMOVE_DEVICE) {
        if (ext->irq_obj) {
            IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { ext->irq_obj } };
            IoDisconnectInterruptEx(&d);
            ext->irq_obj = NULL;
        }
        if (ext->work_item) { IoFreeWorkItem(ext->work_item); ext->work_item = NULL; }
        if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
        if (ext->i2c_va)  { MmUnmapIoSpace((PVOID)ext->i2c_va, SM8550_QUP_SE_STRIDE); ext->i2c_va = NULL; }
        if (ext->gcc_va)  { MmUnmapIoSpace((PVOID)ext->gcc_va, 0x60000U); ext->gcc_va = NULL; }
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Fdo) {
    (void)DriverObject;
    NANOSIC_EXT *ext = get_ext(Fdo);
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->backlight_level = 40U;
    KeInitializeSpinLock(&ext->queue_lock);
    Fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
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
    DriverObject->MajorFunction[IRP_MJ_PNP] = NanosicPnp;

    HID_MINIDRIVER_REGISTRATION reg = { 1, DriverObject, RegistryPath, sizeof(NANOSIC_EXT), FALSE, {0} };
    return HidRegisterMinidriver(&reg);
}
