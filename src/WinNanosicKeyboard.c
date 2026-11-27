/*
 * WinNanosicKeyboard.c - Nanosic WN8030 Magnetic POGO Keyboard, Touchpad &
 * Backlight Driver for Xiaomi Pad 6S Pro (sheng: i2c9 @0x4c, IRQ GPIO 62).
 */
#include "win_nt_min.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_geni.h"

#define NANOSIC_PKT_LEN         64U
#define NANOSIC_MAGIC_0         0x57U
#define NANOSIC_TYPE_KEYBOARD   0x05U
#define NANOSIC_TYPE_TOUCHPAD   0x19U
#define NANOSIC_TYPE_CONSUMER   0x06U

typedef struct _NANOSIC_STATE {
    volatile void *tlmm_va;
    volatile void *i2c_va;
    KEVENT         stop_event;
    PVOID          thread_obj;
    KSPIN_LOCK     lock;
    BOOLEAN        attached;
    uint8_t        kbd_report[8];
    uint8_t        tp_report[16];
    uint8_t        backlight_level;
} NANOSIC_STATE;

static NANOSIC_STATE g_Kbd;

static void nanosic_set_backlight(uint8_t level) {
    if (!g_Kbd.i2c_va) return;
    /* Nanosic WN8030 backlight command packet */
    uint8_t cmd[16];
    for (int i = 0; i < 16; i++) cmd[i] = 0;
    cmd[0] = 0x32; cmd[1] = 0x00; cmd[2] = 0x4E; cmd[3] = 0x31;
    cmd[4] = 0x80; cmd[5] = 0x38; cmd[6] = 0x23; cmd[7] = 0x01;
    cmd[8] = level;
    uint8_t sum = 0;
    for (int i = 2; i <= 8; i++) sum = (uint8_t)(sum + cmd[i]);
    cmd[9] = sum;
    geni_i2c_write(g_Kbd.i2c_va, SHENG_I2C_NANOSIC_ADDR, cmd, 16);
    g_Kbd.backlight_level = level;
}

static VOID NanosicPollThread(PVOID Context) {
    (void)Context;
    LARGE_INTEGER delay;
    delay.QuadPart = -(8LL * 10000LL); /* 125 Hz */
    uint8_t pkt[NANOSIC_PKT_LEN];

    if (g_Kbd.tlmm_va) {
        /* De-assert reset (active low) and wake MCU */
        sm8550_gpio_write(g_Kbd.tlmm_va, SHENG_GPIO_KBD_RESET, TRUE);
        sm8550_gpio_write(g_Kbd.tlmm_va, SHENG_GPIO_KBD_SLEEP, TRUE);
    }

    while (KeWaitForSingleObject(&g_Kbd.stop_event, Executive, KernelMode, FALSE, &delay) != STATUS_SUCCESS) {
        if (!g_Kbd.tlmm_va || !g_Kbd.i2c_va) continue;
        g_Kbd.attached = sm8550_gpio_read(g_Kbd.tlmm_va, SHENG_GPIO_KBD_STATUS);
        if (!g_Kbd.attached) continue;
        if (sm8550_gpio_read(g_Kbd.tlmm_va, SHENG_GPIO_KBD_IRQ)) {
            if (NT_SUCCESS(geni_i2c_read(g_Kbd.i2c_va, SHENG_I2C_NANOSIC_ADDR, pkt, 32))) {
                if (pkt[0] == NANOSIC_MAGIC_0) {
                    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&g_Kbd.lock);
                    if (pkt[2] == NANOSIC_TYPE_KEYBOARD) {
                        for (int i = 0; i < 8; i++) g_Kbd.kbd_report[i] = pkt[4 + i];
                    } else if (pkt[2] == NANOSIC_TYPE_TOUCHPAD) {
                        for (int i = 0; i < 16; i++) g_Kbd.tp_report[i] = pkt[4 + i];
                    }
                    KeReleaseSpinLock(&g_Kbd.lock, irql);
                }
            }
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS NanosicDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
        sl->Parameters.DeviceIoControl.InputBufferLength >= 1 &&
        Irp->AssociatedIrp.SystemBuffer) {
        nanosic_set_backlight(*(uint8_t *)Irp->AssociatedIrp.SystemBuffer);
    }
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static VOID NanosicUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    KeSetEvent(&g_Kbd.stop_event, IO_NO_INCREMENT, FALSE);
    if (g_Kbd.thread_obj) {
        KeWaitForSingleObject(g_Kbd.thread_obj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_Kbd.thread_obj);
    }
    if (g_Kbd.tlmm_va) MmUnmapIoSpace((PVOID)g_Kbd.tlmm_va, SM8550_SZ_TLMM);
    if (g_Kbd.i2c_va)  MmUnmapIoSpace((PVOID)g_Kbd.i2c_va, SM8550_QUP_SE_STRIDE);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = NanosicUnload;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = NanosicDispatch;

    KeInitializeSpinLock(&g_Kbd.lock);
    KeInitializeEvent(&g_Kbd.stop_event, NotificationEvent, FALSE);

    PHYSICAL_ADDRESS tlmm_pa; tlmm_pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
    PHYSICAL_ADDRESS i2c_pa;  i2c_pa.QuadPart  = (LONGLONG)(SM8550_PA_QUP2_BASE + 1U * SM8550_QUP_SE_STRIDE);
    g_Kbd.tlmm_va = MmMapIoSpace(tlmm_pa, SM8550_SZ_TLMM, MmNonCached);
    g_Kbd.i2c_va  = MmMapIoSpace(i2c_pa, SM8550_QUP_SE_STRIDE, MmNonCached);

    HANDLE hThread = NULL;
    if (NT_SUCCESS(PsCreateSystemThread(&hThread, 0x001F03FFU, NULL, NULL, NULL, NanosicPollThread, NULL))) {
        ObReferenceObjectByHandle(hThread, 0x001F03FFU, NULL, KernelMode, &g_Kbd.thread_obj, NULL);
        ZwClose(hThread);
    }
    return STATUS_SUCCESS;
}
