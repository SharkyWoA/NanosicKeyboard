/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef QCOM_DEVAUTH_H
#define QCOM_DEVAUTH_H
#include <stdint.h>

/* Computes the 16-byte Xiaomi MiAuth offline token for the WN8012 magnetic
 * keyboard cover using Qualcomm TrustZone QTEE (devauth.mbn, cmd 0x2020) and
 * a read-only UFS RPMB listener (service 0x2000) via Windows storufs.sys.
 * Must be called at PASSIVE_LEVEL from a worker thread. Returns 0 on success.
 */
int qcom_devauth_offline_token(const uint8_t uid[16],
                               const uint8_t challenge[16],
                               uint8_t token[16]);

/* Releases QTEE TA handles, deletes SHMBridge mappings, frees DMA buffers,
 * and closes the UFS RPMB handle. Call during DriverUnload.
 */
void qcom_devauth_shutdown(void);

#endif /* QCOM_DEVAUTH_H */
