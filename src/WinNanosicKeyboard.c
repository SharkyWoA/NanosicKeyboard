/*
 * WinNanosicKeyboard.c - Interrupt-driven Nanosic WN8030 Magnetic POGO
 * Keyboard, Precision Touchpad & Backlight HIDClass Minidriver for sheng.
 * ZERO POLLING: driven strictly by IoConnectInterruptEx (GPIO 62 / I2C9).
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_geni.h"

#define NANOSIC_VENDOR_ID       0x15D9U
#define NANOSIC_PRODUCT_ID      0x8030U
#define NANOSIC_MAGIC_0         0x57U
#define NANOSIC_TYPE_KEYBOARD   0x05U
#define NANOSIC_TYPE_TOUCHPAD   0x19U
#define REPORT_ID_KEYBOARD      0x01U

static const uint8_t g_NanosicReportDesc[] = {
    0x05, 0x01,             /* Usage Page (Generic Desktop) */
    0x09, 0x06,             /* Usage (Keyboard) */
    0xA1, 0x01,             /* Collection (Application) */
    0x85, REPORT_ID_KEYBOARD,
    0x05, 0x07,             /*   Usage Page (Key Codes) */
    0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08,
    0x81, 0x02,             /*   Modifier byte */
    0x95, 0x01, 0x75, 0x08,
    0x81, 0x01,             /*   Reserved byte */
    0x95, 0x06, 0x75, 0x08,
    0x15, 0x00, 0x25, 0xFF,
    0x05, 0x07, 0x19, 0x00, 0x29, 0xFF,
    0x81, 0x00,             /*   6-key rollover array */
    0xC0
};

static const HID_DESCRIPTOR g_NanosicHidDesc = {
    sizeof(HID_DESCRIPTOR), 0x21, 0x0100, 0x00, 0x01,
    { { 0x22, (USHORT)sizeof(g_NanosicReportDesc) } }
};

typedef struct _NANOSIC_EXT {
    volatile void *tlmm_va;
    volatile void *i2c_va;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    PIO_WORKITEM   work_item;
    KSPIN_LOCK     queue_lock;
    PIRP           pending_read_irp;
    volatile LONG  work_queued;
    uint8_t        backlight_level;
} NANOSIC_EXT;

static NANOSIC_EXT *get_ext(PDEVICE_OBJECT Dev) {
    return (NANOSIC_EXT *)((HID_DEVICE_EXTENSION *)Dev->DeviceExtension)->MiniDeviceExtension;
}

static void nanosic_set_backlight(NANOSIC_EXT *ext, uint8_t level) {
    if (!ext->i2c_va) return;
    uint8_t cmd[16];
    for (int i = 0; i < 16; i++) cmd[i] = 0;
    cmd[0] = 0x32; cmd[2] = 0x4E; cmd[3] = 0x31;
    cmd[4] = 0x80; cmd[5] = 0x38; cmd[6] = 0x23; cmd[7] = 0x01; cmd[8] = level;
    uint8_t sum = 0;
    for (int i = 2; i <= 8; i++) sum = (uint8_t)(sum + cmd[i]);
    cmd[9] = sum;
    geni_i2c_write(ext->i2c_va, SHENG_I2C_NANOSIC_ADDR, cmd, 16);
    ext->backlight_level = level;
}

static VOID NanosicIrqWork(PDEVICE_OBJECT Dev, PVOID Context) {
    (void)Context;
    NANOSIC_EXT *ext = get_ext(Dev);
    __atomic_store_n(&ext->work_queued, 0, __ATOMIC_RELEASE);
    if (!ext->i2c_va) return;

    uint8_t pkt[32];
    if (!NT_SUCCESS(geni_i2c_read(ext->i2c_va, SHENG_I2C_NANOSIC_ADDR, pkt, 32))) return;
    if (pkt[0] != NANOSIC_MAGIC_0) return;

    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->queue_lock);
    PIRP irp = ext->pending_read_irp;
    ext->pending_read_irp = NULL;
    KeReleaseSpinLock(&ext->queue_lock, irql);

    if (irp && irp->UserBuffer && pkt[2] == NANOSIC_TYPE_KEYBOARD) {
        uint8_t *dst = (uint8_t *)irp->UserBuffer;
        dst[0] = REPORT_ID_KEYBOARD;
        for (int i = 0; i < 8; i++) dst[1 + i] = pkt[4 + i];
        irp->IoStatus.Status = STATUS_SUCCESS;
        irp->IoStatus.Information = 9;
        IoCompleteRequest(irp, IO_NO_INCREMENT);
    } else if (irp) {
        /* Re-arm if packet was non-keyboard */
        irql = KeAcquireSpinLockRaiseToDpc(&ext->queue_lock);
        ext->pending_read_irp = irp;
        KeReleaseSpinLock(&ext->queue_lock, irql);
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
    } else if (code == IOCTL_HID_SET_FEATURE && Irp->UserBuffer) {
        nanosic_set_backlight(ext, *(uint8_t *)Irp->UserBuffer);
        st = STATUS_SUCCESS;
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
        PHYSICAL_ADDRESS tlmm_pa; tlmm_pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
        PHYSICAL_ADDRESS i2c_pa;  i2c_pa.QuadPart  = (LONGLONG)(SM8550_PA_QUP2_BASE + 1U * SM8550_QUP_SE_STRIDE);
        ext->tlmm_va = MmMapIoSpace(tlmm_pa, SM8550_SZ_TLMM, MmNonCached);
        ext->i2c_va  = MmMapIoSpace(i2c_pa, SM8550_QUP_SE_STRIDE, MmNonCached);
        if (ext->tlmm_va) {
            sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, TRUE);
            sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, TRUE);
        }
        KeInitializeDpc(&ext->irq_dpc, NanosicIrqDpc, Dev);
        ext->work_item = IoAllocateWorkItem(Dev);

        IO_CONNECT_INTERRUPT_PARAMETERS p;
        for (size_t i = 0; i < sizeof(p); i++) ((uint8_t *)&p)[i] = 0;
        p.Version = CONNECT_LINE_BASED;
        p.LineBased.PhysicalDeviceObject = h->PhysicalDeviceObject;
        p.LineBased.InterruptObject = &ext->irq_obj;
        p.LineBased.ServiceRoutine = NanosicIsr;
        p.LineBased.ServiceContext = Dev;
        IoConnectInterruptEx(&p);
    } else if (sl->MinorFunction == IRP_MN_REMOVE_DEVICE) {
        if (ext->irq_obj) {
            IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { ext->irq_obj } };
            IoDisconnectInterruptEx(&d);
            ext->irq_obj = NULL;
        }
        if (ext->work_item) { IoFreeWorkItem(ext->work_item); ext->work_item = NULL; }
        if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
        if (ext->i2c_va)  { MmUnmapIoSpace((PVOID)ext->i2c_va, SM8550_QUP_SE_STRIDE); ext->i2c_va = NULL; }
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Fdo) {
    (void)DriverObject;
    NANOSIC_EXT *ext = get_ext(Fdo);
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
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
