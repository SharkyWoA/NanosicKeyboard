/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * QcomDevAuth.c - Native Windows 11 ARM64 Kernel QTEE SMCInvoke + SHMBridge +
 * Read-Only UFS RPMB Listener (service 0x2000 via storufs.sys) + Xiaomi
 * devauth.mbn Trusted Application client for WN8012 magnetic keyboard cover
 * offline authentication (MiAuth cmd 0x2020).
 */
#include "win_nt_min.h"
#include "win_file_log.h"
#include "QcomTeeWire.h"
#include "QcomDevAuth.h"

#define DEVAUTH_LOG_PATH      L"\\??\\C:\\Users\\Public\\winsheng_kbd.log"
#define DEVAUTH_FW_PATH       L"\\SystemRoot\\System32\\drivers\\devauth.mbn"
#define DEVAUTH_POOL_TAG      0x41445357U /* 'WSDA' */

/* Windows Storage RPMB IOCTLs (ntddstor.h / winioctl.h) */
#define IOCTL_STORAGE_QUERY_PROPERTY    0x002D1400UL
#define IOCTL_STORAGE_RPMB_COMMAND      0x002D1C98UL
#define STORAGE_ADAPTER_RPMB_PROPERTY   16UL
#define PROPERTY_STANDARD_QUERY         0UL

#define RPMB_REQ_READ_COUNTER           0x0002U
#define RPMB_REQ_AUTH_DATA_READ         0x0004U

typedef struct _STORAGE_PROPERTY_QUERY_MIN {
    ULONG PropertyId;
    ULONG QueryType;
    UCHAR AdditionalParameters[4];
} STORAGE_PROPERTY_QUERY_MIN;

typedef struct _STORAGE_RPMB_DESCRIPTOR_MIN {
    ULONG Version;
    ULONG Size;
    ULONG SizeInBytes;
    ULONG MaxReliableWriteSizeInBytes;
    ULONG FrameFormat;
} STORAGE_RPMB_DESCRIPTOR_MIN;

_Static_assert(sizeof(struct qtee_mapping_info) == 20U, "qtee_mapping_info size");
_Static_assert(sizeof(struct qtee_rpmb_init_res_v2) == 40U, "qtee_rpmb_init_res_v2 size");
_Static_assert(sizeof(struct qtee_rpmb_rw_req) == 24U, "qtee_rpmb_rw_req size");
_Static_assert(sizeof(struct qtee_rpmb_rw_res) == 20U, "qtee_rpmb_rw_res size");
_Static_assert(sizeof(STORAGE_RPMB_DESCRIPTOR_MIN) == 20U, "STORAGE_RPMB_DESCRIPTOR size");

#define SCM_INTERRUPTED       1LL
#define SCM_BUSY              (-12LL)

#define DEVAUTH_INBUF_BYTES   196608U /* 192 KiB: devauth.mbn (143 KiB) + headers + distName */
#define DEVAUTH_OUTBUF_BYTES  4096U   /* 4 KiB outbound / callback buffer */
#define DEVAUTH_RPMB_BYTES    QTEE_RPMB_BUF_ALLOC /* 24 KiB */

#define RPMB_MEM_ID           (QTEE_OBJ_NS_BIT | 1U)
#define RPMB_CBO_ID           (QTEE_OBJ_NS_BIT | 2U)
#define RPMB_MAP_ID           (QTEE_OBJ_NS_BIT | 3U)

typedef struct _DEVAUTH_SCM_RES {
    int64_t  x0;
    uint64_t x1;
    uint64_t x2;
    uint64_t x3;
} DEVAUTH_SCM_RES;

typedef struct _DEVAUTH_DMA {
    PVOID    va;
    uint64_t pa;
    uint32_t size;
    uint64_t shm_handle;
    BOOLEAN  has_shm;
} DEVAUTH_DMA;

typedef struct _DEVAUTH_STATE {
    volatile LONG busy;
    BOOLEAN       ready;
    BOOLEAN       shm_probed;
    BOOLEAN       shm_enabled;
    BOOLEAN       rpmb_registered;
    BOOLEAN       rpmb_inited;
    HANDLE        rpmb_handle;
    uint32_t      rpmb_sectors;
    uint32_t      rpmb_rel_wr;
    DEVAUTH_DMA   in_buf;
    DEVAUTH_DMA   out_buf;
    DEVAUTH_DMA   rpmb_buf;
    uint8_t      *rpmb_scratch;
    uint32_t      client_env;
    uint32_t      reg_cbo;
    uint32_t      app_loader;
    uint32_t      app_controller;
    int32_t       stage;
    int32_t       last_err;
    uint32_t      last_qres;
    uint32_t      last_ta_status;
    uint32_t      cb_count;
    uint32_t      map_count;
    uint32_t      rpmb_init_calls;
    uint32_t      rpmb_read_calls;
    uint32_t      rpmb_write_calls;
    uint32_t      rpmb_read_err_in_call;
    int32_t       last_rpmb_err;
    uint32_t      err_log_count;
} DEVAUTH_STATE;

static DEVAUTH_STATE g_auth;

static void flush_range(const void *ptr, size_t len) {
    if (!ptr || !len) return;
    uintptr_t addr = (uintptr_t)ptr & ~(uintptr_t)63U;
    uintptr_t end = (uintptr_t)ptr + len;
    for (; addr < end; addr += 64U) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static DEVAUTH_SCM_RES scm_call(uint32_t fn, uint32_t arginfo,
                                uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3) {
    DEVAUTH_SCM_RES res = { -1, 0, 0, 0 };
    for (unsigned busy = 0; busy < 20U; ++busy) {
        uint64_t cur_fn = fn;
        uint64_t session = 0;
        for (unsigned resumes = 0;; ++resumes) {
            register uint64_t x0 __asm__("x0") = cur_fn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a0;
            register uint64_t x3 __asm__("x3") = a1;
            register uint64_t x4 __asm__("x4") = a2;
            register uint64_t x5 __asm__("x5") = a3;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
                               "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13",
                                "x14", "x15", "x16", "x17", "memory");
            res.x0 = (int64_t)x0;
            res.x1 = x1;
            res.x2 = x2;
            res.x3 = x3;
            if (res.x0 != SCM_INTERRUPTED || resumes >= 200000U)
                break;
            cur_fn = (uint64_t)SCM_INTERRUPTED;
            session = x6;
        }
        if (res.x0 != SCM_BUSY)
            break;
        ws_sleep_ms(30);
    }
    return res;
}

static BOOLEAN alloc_dma(DEVAUTH_DMA *b, uint32_t size) {
    PHYSICAL_ADDRESS lo = { .QuadPart = 0 };
    PHYSICAL_ADDRESS hi32 = { .QuadPart = 0xFFFFFFFFLL };
    PHYSICAL_ADDRESS hi64 = { .QuadPart = 0x7FFFFFFFFFFFFFFFLL };
    PHYSICAL_ADDRESS bound = { .QuadPart = 0 };
    PVOID va = MmAllocateContiguousMemorySpecifyCache(size, lo, hi32, bound, MmCached);
    if (!va)
        va = MmAllocateContiguousMemorySpecifyCache(size, lo, hi64, bound, MmCached);
    if (!va)
        return FALSE;
    PHYSICAL_ADDRESS pa = MmGetPhysicalAddress(va);
    if (!pa.QuadPart || ((uint64_t)pa.QuadPart & 4095ULL)) {
        MmFreeContiguousMemorySpecifyCache(va, size, MmCached);
        return FALSE;
    }
    memset(va, 0, size);
    flush_range(va, size);
    b->va = va;
    b->pa = (uint64_t)pa.QuadPart;
    b->size = size;
    b->shm_handle = 0;
    b->has_shm = FALSE;
    return TRUE;
}

static BOOLEAN register_shm(DEVAUTH_DMA *b) {
    uint32_t arginfo = qcom_scm_args4(4, QCOM_SCM_ARG_VAL, QCOM_SCM_ARG_VAL,
                                      QCOM_SCM_ARG_VAL, QCOM_SCM_ARG_VAL);
    DEVAUTH_SCM_RES r = scm_call(QCOM_SCM_FN_SHM_CREATE, arginfo,
                                 b->pa | QCOM_SCM_PERM_RW,
                                 b->pa | QCOM_SCM_PERM_RW,
                                 (uint64_t)b->size | (1ULL << QCOM_SHM_BRIDGE_VM_SHIFT),
                                 QCOM_SCM_VMID_HLOS);
    if (r.x0 != 0 || r.x1 != 0) {
        g_auth.last_err = (int32_t)(r.x0 ? r.x0 : (int64_t)r.x1);
        return FALSE;
    }
    b->shm_handle = r.x2;
    b->has_shm = TRUE;
    return TRUE;
}

static void free_dma(DEVAUTH_DMA *b) {
    if (b->has_shm) {
        uint32_t arginfo = qcom_scm_args4(1, QCOM_SCM_ARG_VAL, 0, 0, 0);
        (void)scm_call(QCOM_SCM_FN_SHM_DELETE, arginfo, b->shm_handle, 0, 0, 0);
        b->shm_handle = 0;
        b->has_shm = FALSE;
    }
    if (b->va) {
        MmFreeContiguousMemorySpecifyCache(b->va, b->size, MmCached);
        b->va = NULL;
        b->pa = 0;
        b->size = 0;
    }
}

static int rpmb_init_device(void) {
    /* IOCTL_STORAGE_RPMB_COMMAND (0x002D1C98) is handled directly by Storport's
     * RaidAdapterDeviceControlIrp (\??\ScsiN: / \Device\RaidPortN), NOT by disk.sys
     * (\??\PhysicalDriveN). Probe adapter paths first and verify IOCTL_STORAGE_RPMB_COMMAND
     * with a read-only RPMB_REQ_READ_COUNTER (0x0002) frame before accepting the handle. */
    static const WCHAR *const kCandidates[] = {
        L"\\??\\Scsi0:",
        L"\\??\\Scsi1:",
        L"\\??\\Scsi2:",
        L"\\Device\\RaidPort0",
        L"\\Device\\RaidPort1",
        L"\\Device\\RaidPort2",
        L"\\Device\\ScsiPort0",
        L"\\Device\\ScsiPort1"
    };
    const unsigned n_cand = (unsigned)(sizeof(kCandidates) / sizeof(kCandidates[0]));

    if (g_auth.rpmb_inited && g_auth.rpmb_handle)
        return 0;

    NTSTATUS last_open_st = STATUS_UNSUCCESSFUL;
    NTSTATUS last_qry_st = STATUS_UNSUCCESSFUL;
    NTSTATUS last_cmd_st = STATUS_UNSUCCESSFUL;

    for (unsigned idx = 0; idx < n_cand; ++idx) {
        UNICODE_STRING us;
        OBJECT_ATTRIBUTES oa;
        IO_STATUS_BLOCK iosb;
        HANDLE h = NULL;
        RtlInitUnicodeString(&us, kCandidates[idx]);
        InitializeObjectAttributes(&oa, &us, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

        NTSTATUS st = ZwCreateFile(&h, GENERIC_READ | GENERIC_WRITE | SYNCHRONIZE,
                                   &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                                   FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                   FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
        if (!NT_SUCCESS(st)) {
            st = ZwCreateFile(&h, GENERIC_READ | SYNCHRONIZE,
                              &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                              FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                              FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
        }
        if (!NT_SUCCESS(st) || !h) {
            last_open_st = st;
            continue;
        }

        STORAGE_PROPERTY_QUERY_MIN q;
        STORAGE_RPMB_DESCRIPTOR_MIN d;
        memset(&q, 0, sizeof(q));
        memset(&d, 0, sizeof(d));
        q.PropertyId = STORAGE_ADAPTER_RPMB_PROPERTY;
        q.QueryType = PROPERTY_STANDARD_QUERY;

        st = ZwDeviceIoControlFile(h, NULL, NULL, NULL, &iosb,
                                   IOCTL_STORAGE_QUERY_PROPERTY,
                                   &q, sizeof(q), &d, sizeof(d));
        if (!NT_SUCCESS(st) || d.SizeInBytes < QTEE_RPMB_BLK_SIZE) {
            last_qry_st = st;
            ZwClose(h);
            continue;
        }

        /* Verify IOCTL_STORAGE_RPMB_COMMAND works on this handle with a read-only write-counter query. */
        uint8_t *probe_in = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, QTEE_RPMB_BLK_SIZE * 2U, DEVAUTH_POOL_TAG);
        if (!probe_in) {
            ZwClose(h);
            return -12;
        }
        uint8_t *probe_out = probe_in + QTEE_RPMB_BLK_SIZE;
        memset(probe_in, 0, QTEE_RPMB_BLK_SIZE * 2U);
        probe_in[510] = 0x00U;
        probe_in[511] = (uint8_t)RPMB_REQ_READ_COUNTER;
        memset(&iosb, 0, sizeof(iosb));
        st = ZwDeviceIoControlFile(h, NULL, NULL, NULL, &iosb,
                                   IOCTL_STORAGE_RPMB_COMMAND,
                                   probe_in, QTEE_RPMB_BLK_SIZE,
                                   probe_out, QTEE_RPMB_BLK_SIZE);
        uint16_t rsp_type = (uint16_t)(((uint16_t)probe_out[510] << 8) | probe_out[511]);
        uint16_t rsp_res = (uint16_t)(((uint16_t)probe_out[508] << 8) | probe_out[509]);
        uint32_t wc = ((uint32_t)probe_out[500] << 24) | ((uint32_t)probe_out[501] << 16) |
                      ((uint32_t)probe_out[502] << 8) | (uint32_t)probe_out[503];
        ExFreePoolWithTag(probe_in, DEVAUTH_POOL_TAG);

        if (NT_SUCCESS(st) && iosb.Information >= QTEE_RPMB_BLK_SIZE) {
            uint32_t sectors = d.SizeInBytes / QTEE_RPMB_BLK_SIZE;
            uint32_t rel_wr = d.MaxReliableWriteSizeInBytes / QTEE_RPMB_BLK_SIZE;
            if (rel_wr == 0U) rel_wr = 1U;
            if (rel_wr > 32U) rel_wr = 32U;

            g_auth.rpmb_handle = h;
            g_auth.rpmb_sectors = sectors;
            g_auth.rpmb_rel_wr = rel_wr;
            g_auth.rpmb_inited = TRUE;

            char line[224];
            size_t pos = 0;
            ws_append_str(line, sizeof(line), &pos, "DevAuth: rpmb_ready idx=");
            ws_append_u64(line, sizeof(line), &pos, idx, 0);
            ws_append_str(line, sizeof(line), &pos, " sz=");
            ws_append_u64(line, sizeof(line), &pos, d.SizeInBytes, 0);
            ws_append_str(line, sizeof(line), &pos, " maxrel=");
            ws_append_u64(line, sizeof(line), &pos, d.MaxReliableWriteSizeInBytes, 0);
            ws_append_str(line, sizeof(line), &pos, " sec=");
            ws_append_u64(line, sizeof(line), &pos, sectors, 0);
            ws_append_str(line, sizeof(line), &pos, " rel=");
            ws_append_u64(line, sizeof(line), &pos, rel_wr, 0);
            ws_append_str(line, sizeof(line), &pos, " rsp=0x");
            ws_append_u64(line, sizeof(line), &pos, rsp_type, 1);
            ws_append_str(line, sizeof(line), &pos, " res=0x");
            ws_append_u64(line, sizeof(line), &pos, rsp_res, 1);
            ws_append_str(line, sizeof(line), &pos, " wc=");
            ws_append_u64(line, sizeof(line), &pos, wc, 0);
            ws_append_str(line, sizeof(line), &pos, "\r\n");
#ifdef DEVAUTH_VERBOSE_LOG
            ws_log_write(DEVAUTH_LOG_PATH, line);
#endif
            return 0;
        }
        last_cmd_st = st;
        ZwClose(h);
    }

    if (g_auth.err_log_count < 8U) {
        g_auth.err_log_count++;
        char line[192];
        size_t pos = 0;
        ws_append_str(line, sizeof(line), &pos, "DevAuth: rpmb_probe_fail open=0x");
        ws_append_u64(line, sizeof(line), &pos, (uint32_t)last_open_st, 1);
        ws_append_str(line, sizeof(line), &pos, " qry=0x");
        ws_append_u64(line, sizeof(line), &pos, (uint32_t)last_qry_st, 1);
        ws_append_str(line, sizeof(line), &pos, " cmd=0x");
        ws_append_u64(line, sizeof(line), &pos, (uint32_t)last_cmd_st, 1);
        ws_append_str(line, sizeof(line), &pos, "\r\n");
        ws_log_write(DEVAUTH_LOG_PATH, line);
    }
    return -11;
}

static int handle_rpmb_init(void) {
    g_auth.rpmb_init_calls++;
    struct qtee_rpmb_init_req req;
    memcpy(&req, g_auth.rpmb_buf.va, sizeof(req));
    int rc = g_auth.rpmb_inited ? 0 : rpmb_init_device();
    if (rc != 0) g_auth.last_rpmb_err = rc;

    if (req.version <= 1U) {
        struct qtee_rpmb_init_res_v1 res;
        memset(&res, 0, sizeof(res));
        res.cmd_id = req.cmd_id;
        res.version = 1U;
        res.status = rc;
        res.num_sectors = (rc == 0) ? g_auth.rpmb_sectors : 0U;
        res.rel_wr_count = (rc == 0) ? g_auth.rpmb_rel_wr : 0U;
        memcpy(g_auth.rpmb_buf.va, &res, sizeof(res));
    } else {
        struct qtee_rpmb_init_res_v2 res;
        memset(&res, 0, sizeof(res));
        res.cmd_id = req.cmd_id;
        res.version = 2U;
        res.status = rc;
        res.num_sectors = (rc == 0) ? g_auth.rpmb_sectors : 0U;
        res.rel_wr_count = (rc == 0) ? g_auth.rpmb_rel_wr : 0U;
        res.dev_type = QTEE_RPMB_DEV_UFS;
        memcpy(g_auth.rpmb_buf.va, &res, sizeof(res));
    }
    return 0;
}

static int handle_rpmb_read(void) {
    g_auth.rpmb_read_calls++;
    struct qtee_rpmb_rw_req req;
    memcpy(&req, g_auth.rpmb_buf.va, sizeof(req));
    struct qtee_rpmb_rw_res res;
    memset(&res, 0, sizeof(res));
    res.cmd_id = req.cmd_id;
    res.res_buff_offset = sizeof(res);
    res.version = req.version;

    int rc = 0;
    if (!g_auth.rpmb_inited) rc = rpmb_init_device();
    const uint32_t rel = g_auth.rpmb_rel_wr ? g_auth.rpmb_rel_wr : 1U;
    const uint32_t blk_cnt = req.num_sectors;
    const uint32_t num_trans = blk_cnt ? ((blk_cnt + rel - 1U) / rel) : 0U;
    const uint32_t req_need = num_trans * QTEE_RPMB_BLK_SIZE;
    const uint32_t rsp_bytes = blk_cnt * QTEE_RPMB_BLK_SIZE;

    if (rc == 0 && (!blk_cnt || rsp_bytes > QTEE_RPMB_MAX_DATA_LEN ||
                    req_need > QTEE_RPMB_MAX_DATA_LEN ||
                    req.req_buff_offset > DEVAUTH_RPMB_BYTES ||
                    req_need > DEVAUTH_RPMB_BYTES - req.req_buff_offset ||
                    sizeof(res) + rsp_bytes > DEVAUTH_RPMB_BYTES)) {
        rc = -10;
    }

    if (rc == 0) {
        memcpy(g_auth.rpmb_scratch,
               (const uint8_t *)g_auth.rpmb_buf.va + req.req_buff_offset,
               req_need);
        uint8_t *dst = (uint8_t *)g_auth.rpmb_buf.va + sizeof(res);
        uint32_t rem = blk_cnt;

        for (uint32_t i = 0; i < num_trans; ++i) {
            const uint32_t chunk = (rem > rel) ? rel : rem;
            const uint32_t in_bytes = chunk * QTEE_RPMB_BLK_SIZE;
            uint8_t *req_frame = g_auth.rpmb_scratch + i * QTEE_RPMB_BLK_SIZE;
            uint16_t req_type = (uint16_t)(((uint16_t)req_frame[510] << 8) | req_frame[511]);

            /* Strictly enforce read-only RPMB access (counter read & authenticated read only). */
            if (req_type != RPMB_REQ_READ_COUNTER && req_type != RPMB_REQ_AUTH_DATA_READ) {
                rc = -13;
                break;
            }

            IO_STATUS_BLOCK iosb;
            memset(&iosb, 0, sizeof(iosb));
            NTSTATUS st = ZwDeviceIoControlFile(g_auth.rpmb_handle, NULL, NULL, NULL, &iosb,
                                                IOCTL_STORAGE_RPMB_COMMAND,
                                                req_frame, QTEE_RPMB_BLK_SIZE,
                                                dst, in_bytes);
            if (!NT_SUCCESS(st) || iosb.Information < in_bytes) {
                if (g_auth.err_log_count < 8U) {
                    g_auth.err_log_count++;
                    uint16_t f_bc = (uint16_t)(((uint16_t)req_frame[506] << 8) | req_frame[507]);
                    char line[192];
                    size_t pos = 0;
                    ws_append_str(line, sizeof(line), &pos, "DevAuth: rpmb_rd fail st=0x");
                    ws_append_u64(line, sizeof(line), &pos, (uint32_t)st, 1);
                    ws_append_str(line, sizeof(line), &pos, " info=");
                    ws_append_u64(line, sizeof(line), &pos, (uint64_t)iosb.Information, 0);
                    ws_append_str(line, sizeof(line), &pos, " type=0x");
                    ws_append_u64(line, sizeof(line), &pos, req_type, 1);
                    ws_append_str(line, sizeof(line), &pos, " fbc=");
                    ws_append_u64(line, sizeof(line), &pos, f_bc, 0);
                    ws_append_str(line, sizeof(line), &pos, " chunk=");
                    ws_append_u64(line, sizeof(line), &pos, chunk, 0);
                    ws_append_str(line, sizeof(line), &pos, "\r\n");
                    ws_log_write(DEVAUTH_LOG_PATH, line);
                }
                rc = -11;
                break;
            }
            dst += in_bytes;
            rem -= chunk;
        }
    }

    res.status = rc;
    res.res_buff_len = (rc == 0) ? rsp_bytes : 0U;
    if (rc != 0) {
        g_auth.last_rpmb_err = rc;
        g_auth.rpmb_read_err_in_call++;
    }
    memcpy(g_auth.rpmb_buf.va, &res, sizeof(res));
    return 0;
}

static int handle_rpmb_write_readonly(void) {
    /* Intentional read-only RPMB policy: devauth_OfflineToken_get (0x2020) computes
     * the 16-byte offline token using RPMB reads only; rejecting writes preserves
     * Android dual-boot RPMB write counter & rollback state untouched. */
    g_auth.rpmb_write_calls++;
    struct qtee_rpmb_rw_req req;
    memcpy(&req, g_auth.rpmb_buf.va, sizeof(req));
    struct qtee_rpmb_rw_res res;
    memset(&res, 0, sizeof(res));
    res.cmd_id = req.cmd_id;
    res.status = -1;
    res.res_buff_len = 0U;
    res.res_buff_offset = sizeof(res);
    res.version = req.version;
    memcpy(g_auth.rpmb_buf.va, &res, sizeof(res));
    return 0;
}

static int handle_rpmb_partition(void) {
    struct qtee_rpmb_part_req req;
    memcpy(&req, g_auth.rpmb_buf.va, sizeof(req));
    struct qtee_rpmb_part_res res;
    res.cmd_id = req.cmd_id;
    res.status = -1;
    res.num_partitions = 0;
    res.rsp_buff_offset = sizeof(res);
    memcpy(g_auth.rpmb_buf.va, &res, sizeof(res));
    return 0;
}

static int handle_rpmb_dispatch(void) {
    flush_range(g_auth.rpmb_buf.va, DEVAUTH_RPMB_BYTES);
    uint32_t cmd = 0;
    memcpy(&cmd, g_auth.rpmb_buf.va, sizeof(cmd));
    int rc = -1;
    switch (cmd) {
    case QTEE_RPMB_CMD_INIT:      rc = handle_rpmb_init(); break;
    case QTEE_RPMB_CMD_READ:      rc = handle_rpmb_read(); break;
    case QTEE_RPMB_CMD_WRITE:     rc = handle_rpmb_write_readonly(); break;
    case QTEE_RPMB_CMD_PARTITION: rc = handle_rpmb_partition(); break;
    default:
        g_auth.last_rpmb_err = -99;
        rc = -1;
        break;
    }
    flush_range(g_auth.rpmb_buf.va, DEVAUTH_RPMB_BYTES);
    return rc;
}

static void handle_callback(void) {
    g_auth.cb_count++;
    struct qtee_msg_callback *cb = (struct qtee_msg_callback *)g_auth.out_buf.va;
    const uint32_t cxt = cb->cxt;
    const uint32_t op = cb->op & QTEE_OP_MASK;
    const uint32_t counts = cb->counts;
    const unsigned nib = qtee_num_ib(counts);
    const unsigned nob = qtee_num_ob(counts);
    const unsigned nio = qtee_num_io(counts);
    const unsigned noo = qtee_num_oo(counts);

    uint32_t cb_end = qtee_align8((uint32_t)(sizeof(struct qtee_msg_callback) +
                                             (nib + nob + nio + noo) * sizeof(union qtee_msg_arg)));
    for (unsigned i = 0; i < nib + nob; ++i) {
        const uint32_t off = cb->args[i].b.offset;
        const uint32_t sz = cb->args[i].b.size;
        if (off <= DEVAUTH_OUTBUF_BYTES && sz <= DEVAUTH_OUTBUF_BYTES - off) {
            const uint32_t end = qtee_align8(off + sz);
            if (end > cb_end) cb_end = end;
        }
    }

    uint32_t result = QTEE_MSG_ERROR_INVALID;
    if (op == QTEE_OP_RETAIN || op == QTEE_OP_RELEASE) {
        result = QTEE_MSG_OK;
    } else if (cxt == QTEE_OBJ_PRIMORDIAL) {
        if (op == QTEE_PRIM_OP_MAP_REGION) {
            g_auth.map_count++;
            if (nob >= 1U && nio >= 1U && noo >= 1U) {
                const uint32_t off = cb->args[nib].b.offset;
                const uint32_t sz = cb->args[nib].b.size;
                const uint32_t mem_obj = cb->args[nib + nob].o;
                if (mem_obj == RPMB_MEM_ID && off <= DEVAUTH_OUTBUF_BYTES &&
                    sizeof(struct qtee_mapping_info) <= sz && sz <= DEVAUTH_OUTBUF_BYTES - off) {
                    struct qtee_mapping_info info;
                    info.paddr = g_auth.rpmb_buf.pa;
                    info.len = DEVAUTH_RPMB_BYTES;
                    info.perms = QCOM_SCM_PERM_RW;
                    memcpy((uint8_t *)g_auth.out_buf.va + off, &info, sizeof(info));
                    cb->args[nib].b.size = sizeof(info);
                    cb->args[nib + nob + nio].o = RPMB_MAP_ID;
                    result = QTEE_MSG_OK;
                }
            }
        } else if (op == QTEE_PRIM_OP_YIELD) {
            ws_sleep_ms(1);
            result = QTEE_MSG_OK;
        } else if (op == QTEE_PRIM_OP_SLEEP) {
            if (nib >= 1U && cb->args[0].b.size >= 4U && cb->args[0].b.offset <= DEVAUTH_OUTBUF_BYTES - 4U) {
                uint32_t ms = 0;
                memcpy(&ms, (const uint8_t *)g_auth.out_buf.va + cb->args[0].b.offset, 4U);
                if (ms > 5000U) ms = 5000U;
                ws_sleep_ms(ms);
                result = QTEE_MSG_OK;
            }
        }
    } else if (cxt == RPMB_CBO_ID) {
        if (op == QTEE_CBO_OP_REQUEST) {
            const int rc = handle_rpmb_dispatch();
            for (unsigned i = 0; i < nob; ++i) {
                const uint32_t off = cb->args[nib + i].b.offset;
                const uint32_t sz = cb->args[nib + i].b.size;
                if (off <= DEVAUTH_OUTBUF_BYTES && sz <= DEVAUTH_OUTBUF_BYTES - off && sz) {
                    memset((uint8_t *)g_auth.out_buf.va + off, 0, sz);
                }
                cb->args[nib + i].b.size = (sz == 4U) ? 4U : 0U;
            }
            for (unsigned i = 0; i < noo; ++i)
                cb->args[nib + nob + nio + i].o = QTEE_OBJ_NULL;
            result = (rc == 0) ? QTEE_MSG_OK : QTEE_MSG_ERROR;
        } else if (op == QTEE_CBO_OP_WAIT) {
            result = QTEE_MSG_OK;
        }
    }

    cb->result = result;
    if (cb_end < DEVAUTH_OUTBUF_BYTES) {
        memset((uint8_t *)g_auth.out_buf.va + cb_end, 0, DEVAUTH_OUTBUF_BYTES - cb_end);
    }
}

static int qtee_invoke(uint32_t cxt, uint32_t op,
                       const struct qtee_buf_desc *ib, unsigned nib,
                       const struct qtee_buf_desc *ob, unsigned nob, uint32_t *ob_sizes,
                       const uint32_t *io, unsigned nio,
                       uint32_t *oo, unsigned noo,
                       uint32_t *qres_out) {
    const uint32_t used = qtee_pack_invoke(g_auth.in_buf.va, DEVAUTH_INBUF_BYTES,
                                           cxt, op, ib, nib, ob, nob, io, nio, noo);
    if (!used) return -1;
    const uint32_t in_size = (used + 4095U) & ~4095U;
    memset(g_auth.out_buf.va, 0, DEVAUTH_OUTBUF_BYTES);
    flush_range(g_auth.in_buf.va, in_size);
    flush_range(g_auth.out_buf.va, DEVAUTH_OUTBUF_BYTES);

    const uint32_t inv_args = qcom_scm_args4(4, QCOM_SCM_ARG_RW, QCOM_SCM_ARG_VAL,
                                             QCOM_SCM_ARG_RW, QCOM_SCM_ARG_VAL);
    const uint32_t cb_args = qcom_scm_args4(2, QCOM_SCM_ARG_RW, QCOM_SCM_ARG_VAL, 0, 0);

    DEVAUTH_SCM_RES r = scm_call(QCOM_SCM_FN_QTEE_INVOKE, inv_args,
                                 g_auth.in_buf.pa, in_size,
                                 g_auth.out_buf.pa, DEVAUTH_OUTBUF_BYTES);
    for (unsigned iter = 0; iter < 512U; ++iter) {
        flush_range(g_auth.out_buf.va, DEVAUTH_OUTBUF_BYTES);
        if (r.x0 != 0) {
            g_auth.last_err = (int32_t)r.x0;
            return -2;
        }
        if (r.x1 != QTEE_RES_INBOUND_REQ) {
            flush_range(g_auth.in_buf.va, in_size);
            if (qres_out) *qres_out = (uint32_t)r.x2;
            if (r.x2 != QTEE_MSG_OK) {
                g_auth.last_qres = (uint32_t)r.x2;
                return -3;
            }
            return qtee_unpack_invoke(g_auth.in_buf.va, in_size, ob, nob, ob_sizes, oo, noo) == 0 ? 0 : -4;
        }
        handle_callback();
        flush_range(g_auth.out_buf.va, DEVAUTH_OUTBUF_BYTES);
        r = scm_call(QCOM_SCM_FN_QTEE_CB_RSP, cb_args, g_auth.out_buf.pa, DEVAUTH_OUTBUF_BYTES, 0, 0);
    }
    g_auth.last_err = -60;
    return -5;
}

static BOOLEAN fail_stage(int step, int32_t err, uint32_t qres) {
    g_auth.stage = -step;
    g_auth.last_err = err;
    g_auth.last_qres = qres;
    if (g_auth.err_log_count < 8U) {
        g_auth.err_log_count++;
        char line[160];
        size_t pos = 0;
        ws_append_str(line, sizeof(line), &pos, "DevAuth: init_fail stage=");
        ws_append_i64(line, sizeof(line), &pos, step);
        ws_append_str(line, sizeof(line), &pos, " err=");
        ws_append_i64(line, sizeof(line), &pos, err);
        ws_append_str(line, sizeof(line), &pos, " qres=0x");
        ws_append_u64(line, sizeof(line), &pos, qres, 1);
        ws_append_str(line, sizeof(line), &pos, "\r\n");
        ws_log_write(DEVAUTH_LOG_PATH, line);
    }
    return FALSE;
}

static BOOLEAN ensure_ready(void) {
    if (g_auth.ready && g_auth.rpmb_registered) return TRUE;

    /* Stage 1: Confirm storufs RPMB is reachable and allocate DMA buffers. */
    g_auth.stage = 1;
    if (!g_auth.rpmb_inited) {
        int rrc = -1;
        for (unsigned tries = 0; tries < 8U; ++tries) {
            rrc = rpmb_init_device();
            if (rrc == 0) break;
            ws_sleep_ms(250);
        }
        if (rrc != 0) return fail_stage(1, rrc, 0);
    }
    if (!g_auth.rpmb_scratch) {
        g_auth.rpmb_scratch = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                         QTEE_RPMB_MAX_DATA_LEN,
                                                         DEVAUTH_POOL_TAG);
        if (!g_auth.rpmb_scratch) return fail_stage(1, -12, 0);
    }
    if (!g_auth.in_buf.va && !alloc_dma(&g_auth.in_buf, DEVAUTH_INBUF_BYTES))
        return fail_stage(1, -13, 0);
    if (!g_auth.out_buf.va && !alloc_dma(&g_auth.out_buf, DEVAUTH_OUTBUF_BYTES))
        return fail_stage(1, -14, 0);
    if (!g_auth.rpmb_buf.va && !alloc_dma(&g_auth.rpmb_buf, DEVAUTH_RPMB_BYTES))
        return fail_stage(1, -15, 0);

    /* Stage 2: Enable SHMBridge and register our DMA buffers if active. */
    g_auth.stage = 2;
    if (!g_auth.shm_probed) {
        DEVAUTH_SCM_RES en = scm_call(QCOM_SCM_FN_SHM_ENABLE, 0, 0, 0, 0, 0);
        if (en.x0 != 0) return fail_stage(2, (int32_t)en.x0, 0);
        g_auth.shm_enabled = (en.x1 != QCOM_SHM_BRIDGE_NOTSUPP) ? TRUE : FALSE;
        g_auth.shm_probed = TRUE;
    }
    if (g_auth.shm_enabled) {
        if (!g_auth.in_buf.has_shm && !register_shm(&g_auth.in_buf))
            return fail_stage(2, g_auth.last_err, 0);
        if (!g_auth.out_buf.has_shm && !register_shm(&g_auth.out_buf))
            return fail_stage(2, g_auth.last_err, 0);
        if (!g_auth.rpmb_buf.has_shm && !register_shm(&g_auth.rpmb_buf))
            return fail_stage(2, g_auth.last_err, 0);
    }

    uint32_t qres = 0;

    /* Stage 3: ROOT::registerWithCredentials(NULL) -> client_env. */
    g_auth.stage = 3;
    if (!g_auth.client_env) {
        const uint32_t cred_obj = QTEE_OBJ_NULL;
        uint32_t out_obj = 0;
        if (qtee_invoke(QTEE_OBJ_ROOT, QTEE_ROOT_OP_REG_WITH_CRED, NULL, 0, NULL, 0, NULL,
                        &cred_obj, 1, &out_obj, 1, &qres) != 0 || !out_obj) {
            return fail_stage(3, g_auth.last_err, qres);
        }
        g_auth.client_env = out_obj;
    }

    /* Stage 4: client_env::open(CRegisterListenerCBO = 87) -> reg_cbo. */
    g_auth.stage = 4;
    if (!g_auth.reg_cbo) {
        const uint32_t uid = QTEE_UID_REG_LISTENER_CBO;
        const struct qtee_buf_desc ib = { &uid, NULL, sizeof(uid) };
        uint32_t out_obj = 0;
        if (qtee_invoke(g_auth.client_env, QTEE_CLIENT_ENV_OP_OPEN, &ib, 1, NULL, 0, NULL,
                        NULL, 0, &out_obj, 1, &qres) != 0 || !out_obj) {
            return fail_stage(4, g_auth.last_err, qres);
        }
        g_auth.reg_cbo = out_obj;
    }

    /* Stage 5: reg_cbo::register(0x2000, RPMB_CBO_ID, RPMB_MEM_ID). */
    g_auth.stage = 5;
    if (!g_auth.rpmb_registered) {
        const uint32_t svc = QTEE_RPMB_SERVICE_ID;
        const struct qtee_buf_desc ib = { &svc, NULL, sizeof(svc) };
        const uint32_t io[2] = { RPMB_CBO_ID, RPMB_MEM_ID };
        if (qtee_invoke(g_auth.reg_cbo, QTEE_REG_CBO_OP_REGISTER, &ib, 1, NULL, 0, NULL,
                        io, 2, NULL, 0, &qres) != 0) {
            return fail_stage(5, g_auth.last_err, qres);
        }
        g_auth.rpmb_registered = TRUE;
    }

    /* Stage 6: client_env::open(CAppLoader = 122) -> app_loader. */
    g_auth.stage = 6;
    if (!g_auth.app_loader) {
        const uint32_t uid = QTEE_UID_QSEECOM_LOADER;
        const struct qtee_buf_desc ib = { &uid, NULL, sizeof(uid) };
        uint32_t out_obj = 0;
        if (qtee_invoke(g_auth.client_env, QTEE_CLIENT_ENV_OP_OPEN, &ib, 1, NULL, 0, NULL,
                        NULL, 0, &out_obj, 1, &qres) != 0 || !out_obj) {
            return fail_stage(6, g_auth.last_err, qres);
        }
        g_auth.app_loader = out_obj;
    }

    /* Stage 7: load devauth.mbn from System32\drivers\ and invoke app_loader::loadFromBuffer. */
    g_auth.stage = 7;
    if (!g_auth.app_controller) {
        uint8_t *fw_buf = NULL;
        size_t fw_size = 0;
        NTSTATUS fst = STATUS_UNSUCCESSFUL;
        for (unsigned tries = 0; tries < 16U; ++tries) {
            fst = ws_read_file_alloc(DEVAUTH_FW_PATH, DEVAUTH_POOL_TAG, &fw_buf, &fw_size);
            if (NT_SUCCESS(fst) && fw_buf && fw_size) break;
            ws_sleep_ms(250);
        }
        if (!NT_SUCCESS(fst) || !fw_buf || !fw_size || fw_size > DEVAUTH_INBUF_BYTES - 4096U) {
            if (fw_buf) ExFreePoolWithTag(fw_buf, DEVAUTH_POOL_TAG);
            return fail_stage(7, (int32_t)fst, 0);
        }

        static const char kAppName[8] = "devauth";
        uint8_t dist_name[256];
        memset(dist_name, 0, sizeof(dist_name));
        const struct qtee_buf_desc ib[2] = {
            { fw_buf, NULL, (uint32_t)fw_size },
            { kAppName, NULL, sizeof(kAppName) },
        };
        const struct qtee_buf_desc ob[1] = {
            { NULL, dist_name, sizeof(dist_name) },
        };
        uint32_t ob_len = 0, out_obj = 0;
        int inv_rc = qtee_invoke(g_auth.app_loader, QTEE_LOADER_OP_LOAD_BUF, ib, 2,
                                 ob, 1, &ob_len, NULL, 0, &out_obj, 1, &qres);
        ExFreePoolWithTag(fw_buf, DEVAUTH_POOL_TAG);
        if (inv_rc != 0 || !out_obj) {
            return fail_stage(7, g_auth.last_err, qres);
        }
        g_auth.app_controller = out_obj;
    }

    g_auth.ready = TRUE;
    g_auth.stage = 8;
    ws_log_write(DEVAUTH_LOG_PATH, "DevAuth: QTEE+RPMB+devauth.mbn READY (stage=8)\r\n");
    return TRUE;
}

static void release_rpmb_listener_locked(void) {
    if (g_auth.reg_cbo && g_auth.in_buf.va && g_auth.out_buf.va) {
        (void)qtee_invoke(g_auth.reg_cbo, QTEE_OP_RELEASE, NULL, 0, NULL, 0, NULL, NULL, 0, NULL, 0, NULL);
    }
    g_auth.reg_cbo = 0;
    g_auth.rpmb_registered = FALSE;
}

static void reset_qtee_session_locked(void) {
    if (g_auth.in_buf.va && g_auth.out_buf.va) {
        uint32_t objs[4] = { g_auth.app_controller, g_auth.app_loader, g_auth.reg_cbo, g_auth.client_env };
        for (unsigned i = 0; i < 4U; ++i) {
            if (objs[i]) {
                (void)qtee_invoke(objs[i], QTEE_OP_RELEASE, NULL, 0, NULL, 0, NULL, NULL, 0, NULL, 0, NULL);
            }
        }
    }
    g_auth.app_controller = 0;
    g_auth.app_loader = 0;
    g_auth.reg_cbo = 0;
    g_auth.client_env = 0;
    g_auth.rpmb_registered = FALSE;
    g_auth.ready = FALSE;
}

int qcom_devauth_offline_token(const uint8_t uid[16],
                               const uint8_t challenge[16],
                               uint8_t token[16]) {
    if (!uid || !challenge || !token) return -22;
    while (__atomic_exchange_n(&g_auth.busy, 1, __ATOMIC_ACQUIRE) != 0)
        ws_sleep_ms(5);

    int rc = -1;
    for (unsigned attempt = 0; attempt < 2U; ++attempt) {
        if (!ensure_ready())
            break;

        uint8_t req[QTEE_DEVAUTH_REQ_BYTES];
        uint8_t rsp_in[QTEE_DEVAUTH_REQ_BYTES];
        uint8_t req_out[QTEE_DEVAUTH_REQ_BYTES];
        uint8_t rsp_out[QTEE_DEVAUTH_REQ_BYTES];
        qtee_build_devauth_offline_req(req, uid, challenge);
        memset(rsp_in, 0, sizeof(rsp_in));
        memset(req_out, 0, sizeof(req_out));
        memset(rsp_out, 0, sizeof(rsp_out));

        const uint32_t is64 = 1U;
        const uint8_t empty = 0U;
        const struct qtee_buf_desc ib[4] = {
            { req, NULL, sizeof(req) },
            { rsp_in, NULL, sizeof(rsp_in) },
            { &empty, NULL, 0U },
            { &is64, NULL, sizeof(is64) },
        };
        const struct qtee_buf_desc ob[2] = {
            { NULL, req_out, sizeof(req_out) },
            { NULL, rsp_out, sizeof(rsp_out) },
        };
        const uint32_t io[4] = { QTEE_OBJ_NULL, QTEE_OBJ_NULL, QTEE_OBJ_NULL, QTEE_OBJ_NULL };
        uint32_t ob_sizes[2] = { 0, 0 };
        uint32_t qres = 0;
        g_auth.rpmb_read_err_in_call = 0U;

        int inv_rc = qtee_invoke(g_auth.app_controller, QTEE_COMPAT_OP_SEND_REQ,
                                 ib, 4, ob, 2, ob_sizes, io, 4, NULL, 0, &qres);
        uint32_t tok_nz = 0U;
        if (inv_rc == 0 && ob_sizes[1] >= 24U) {
            uint32_t ta_status = 0;
            memcpy(&ta_status, rsp_out, sizeof(ta_status));
            g_auth.last_ta_status = ta_status;
            for (unsigned i = 0; i < 16U; ++i) tok_nz |= rsp_out[8U + i];
            if ((ta_status == 0U || ta_status == QTEE_DEVAUTH_NO_FS_STATUS) &&
                g_auth.rpmb_read_err_in_call == 0U && tok_nz != 0U) {
                memcpy(token, rsp_out + 8, 16);
                rc = 0;
            } else {
                rc = (g_auth.rpmb_read_err_in_call != 0U) ? -5 : (tok_nz == 0U ? -6 : -4);
            }
        } else {
            rc = -3;
        }

        char line[240];
        size_t pos = 0;
        ws_append_str(line, sizeof(line), &pos, "DevAuth: offline_token rc=");
        ws_append_i64(line, sizeof(line), &pos, rc);
        ws_append_str(line, sizeof(line), &pos, " taSt=0x");
        ws_append_u64(line, sizeof(line), &pos, g_auth.last_ta_status, 1);
        ws_append_str(line, sizeof(line), &pos, " qres=0x");
        ws_append_u64(line, sizeof(line), &pos, qres, 1);
        ws_append_str(line, sizeof(line), &pos, " cb=");
        ws_append_u64(line, sizeof(line), &pos, g_auth.cb_count, 0);
        ws_append_str(line, sizeof(line), &pos, " rinit=");
        ws_append_u64(line, sizeof(line), &pos, g_auth.rpmb_init_calls, 0);
        ws_append_str(line, sizeof(line), &pos, " rrd=");
        ws_append_u64(line, sizeof(line), &pos, g_auth.rpmb_read_calls, 0);
        ws_append_str(line, sizeof(line), &pos, " rwr=");
        ws_append_u64(line, sizeof(line), &pos, g_auth.rpmb_write_calls, 0);
        ws_append_str(line, sizeof(line), &pos, " rerr=");
        ws_append_i64(line, sizeof(line), &pos, g_auth.last_rpmb_err);
        ws_append_str(line, sizeof(line), &pos, " nz=");
        ws_append_u64(line, sizeof(line), &pos, tok_nz ? 1U : 0U, 0);
        ws_append_str(line, sizeof(line), &pos, "\r\n");
        if (rc != 0) {
            ws_log_write(DEVAUTH_LOG_PATH, line);
        }

        if (rc == 0)
            break;
        /* Stale QTEE TA session after D3/reload (e.g. qres=0xFFFFFFA4): reopen cleanly and retry once */
        if (attempt == 0U && rc == -3) {
            reset_qtee_session_locked();
            continue;
        }
        break;
    }

    /* Release global QTEE RPMB listener (0x2000) immediately after MiAuth so other
     * QTEE clients (e.g. WinShengFpc Windows Hello enrollment) can share 0x2000 cleanly. */
    release_rpmb_listener_locked();
    __atomic_store_n(&g_auth.busy, 0, __ATOMIC_RELEASE);
    return rc;
}

void qcom_devauth_shutdown(void) {
    while (__atomic_exchange_n(&g_auth.busy, 1, __ATOMIC_ACQUIRE) != 0)
        ws_sleep_ms(5);

    if (g_auth.in_buf.va && g_auth.out_buf.va) {
        uint32_t objs[4] = { g_auth.app_controller, g_auth.app_loader, g_auth.reg_cbo, g_auth.client_env };
        for (unsigned i = 0; i < 4U; ++i) {
            if (objs[i]) {
                (void)qtee_invoke(objs[i], QTEE_OP_RELEASE, NULL, 0, NULL, 0, NULL, NULL, 0, NULL, 0, NULL);
            }
        }
    }
    g_auth.app_controller = 0;
    g_auth.app_loader = 0;
    g_auth.reg_cbo = 0;
    g_auth.client_env = 0;
    g_auth.rpmb_registered = FALSE;
    g_auth.ready = FALSE;

    free_dma(&g_auth.rpmb_buf);
    free_dma(&g_auth.out_buf);
    free_dma(&g_auth.in_buf);
    if (g_auth.rpmb_scratch) {
        ExFreePoolWithTag(g_auth.rpmb_scratch, DEVAUTH_POOL_TAG);
        g_auth.rpmb_scratch = NULL;
    }
    if (g_auth.rpmb_handle) {
        ZwClose(g_auth.rpmb_handle);
        g_auth.rpmb_handle = NULL;
        g_auth.rpmb_inited = FALSE;
    }

    __atomic_store_n(&g_auth.busy, 0, __ATOMIC_RELEASE);
}
