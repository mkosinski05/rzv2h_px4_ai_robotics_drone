/*
* Copyright (c) 2020 - 2024 Renesas Electronics Corporation and/or its affiliates
*
* SPDX-License-Identifier: BSD-3-Clause
*/

#ifndef RSC_TABLE_H_
#define RSC_TABLE_H_

#include <stddef.h>
#include "openamp/open_amp.h"
#include "platform_info.h"

/* Place resource table in special ELF section */
#if defined(__CC_ARM) || defined(__GNUC__)
 #define __section_t(S)    __attribute__((__section__(#S)))
 #define __resource              __section_t(.resource_table)
#else
 #define __resource
#endif

#define RPMSG_IPU_C0_FEATURES    (1U)

/* VirtIO rpmsg device id */
#define VIRTIO_ID_RPMSG_         (7U)

#define NUM_VRINGS               (2U)
#define NUM_TABLE_ENTRIES        (2U)
#define NO_RESOURCE_ENTRIES      (2U)

#ifndef VA_OFFSET
#if BSP_SUPPORT_CORE_CM33
#define VA_OFFSET                 (0x40000000U)
#else
#define VA_OFFSET                 (0x00000000U)
#endif
#endif

/* Resource table UIO device */
#define CFG_RSCTBL_DEV_NAME      "42f00000.rsctbl"
#define CFG_RSCTBL_MEM_PA        (0x42F00000U)
#define CFG_RSCTBL_MEM_VA        (CFG_RSCTBL_MEM_PA + VA_OFFSET)
#define CFG_RSCTBL_MAP_SIZE      (0x00001000U) // 4KB

#if defined(__CC_ARM) || defined(__GNUC__)

/* MDK_ARM compiler does not apply __packed__ for this */
struct remote_resource_table
{
    unsigned int version;
    unsigned int num;
    unsigned int reserved[2];
    unsigned int offset[NO_RESOURCE_ENTRIES];

    /* rproc memory entry */
    struct fw_rsc_rproc_mem rproc_mem;

    /* rpmsg vdev entry */
    struct fw_rsc_vdev       rpmsg_vdev;
    struct fw_rsc_vdev_vring rpmsg_vring0;
    struct fw_rsc_vdev_vring rpmsg_vring1;

    /* B2 — virtqueue reset_epoch handshake (tail-append, offset 0x70).
     * Lives AFTER all parsed resource entries so remoteproc's offset[]/num are
     * untouched. MUST stay byte-identical with the CA55 agent copy
     * (ca55/agent/core/rsc_table.h) and the per-product CR8 firmware copies.
     * CA55 owns reset_epoch; CR8 owns the ack. */
    uint32_t reset_epoch;          /* CA55-written: incremented on each reset    */
    uint32_t cr8_reset_ack_epoch;  /* CR8-written:  echoes reset_epoch after vq reset */
};

#elif __ICCARM__

/* Workaround for IAR compiler
 * IAR compiler does not allow array of zero length in struct definition
 * so the definition of fw_rsc_vdev must be overriden.
 */
OPENAMP_PACKED_BEGIN
struct my_fw_rsc_vdev
{
    uint32_t                 type;
    uint32_t                 id;
    uint32_t                 notifyid;
    uint32_t                 dfeatures;
    uint32_t                 gfeatures;
    uint32_t                 config_len;
    uint8_t                  status;
    uint8_t                  num_of_vrings;
    uint8_t                  reserved[2];
    struct fw_rsc_vdev_vring vring[NUM_VRINGS];
} OPENAMP_PACKED_END;

/* Resource table for the given remote */
OPENAMP_PACKED_BEGIN
struct remote_resource_table
{
    unsigned int version;
    unsigned int num;
    unsigned int reserved[2];
    unsigned int offset[NO_RESOURCE_ENTRIES];

    /* rproc memory entry */
    struct fw_rsc_rproc_mem rproc_mem;

    /* rpmsg vdev entry */
    struct my_fw_rsc_vdev rpmsg_vdev;

    /* B2 — virtqueue reset_epoch handshake (tail-append, offset 0x70). See note
     * in the __GNUC__ branch above. MUST match the CA55 agent copy byte-for-byte. */
    uint32_t reset_epoch;          /* CA55-written */
    uint32_t cr8_reset_ack_epoch;  /* CR8-written  */
} OPENAMP_PACKED_END;
#endif

/* B2 layout guard — the epoch handshake reads/writes these at fixed shared-DRAM
 * offsets from BOTH cores; CR8 (this file) and the CA55 agent
 * (ca55/agent/core/rsc_table.h) MUST agree on the same literals, and both the
 * __GNUC__ and __ICCARM__ branches MUST land at the same offsets. If OpenAMP's
 * fw_rsc_* layout ever changes, this fails the build instead of corrupting IPC.
 * tools/check-rsctbl-abi.py enforces these same literals across all copies. */
#if defined(__cplusplus)
#  define RSCTBL_STATIC_ASSERT(c, m) static_assert(c, m)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#  define RSCTBL_STATIC_ASSERT(c, m) _Static_assert(c, m)
#else
#  define RSCTBL_STATIC_ASSERT(c, m) typedef char rsctbl_static_assert_failed[(c) ? 1 : -1]
#endif
/* B2 reads/writes the virtio status byte directly; pin its offset too. It lives
 * inside the vdev entry (rproc_mem 0x14 after the 0x18 header => vdev @0x2c;
 * status @0x18 within the vdev => 0x44). Branch-specific because the vdev struct
 * type differs (OpenAMP fw_rsc_vdev vs the IAR my_fw_rsc_vdev override). */
#if defined(__CC_ARM) || defined(__GNUC__)
RSCTBL_STATIC_ASSERT(offsetof(struct remote_resource_table, rpmsg_vdev)
        + offsetof(struct fw_rsc_vdev, status) == 0x44,
    "rpmsg_vdev.status must be at offset 0x44 (identical on CR8 + CA55 agent)");
#elif __ICCARM__
RSCTBL_STATIC_ASSERT(offsetof(struct remote_resource_table, rpmsg_vdev)
        + offsetof(struct my_fw_rsc_vdev, status) == 0x44,
    "rpmsg_vdev.status must be at offset 0x44 (identical on CR8 + CA55 agent)");
#endif
RSCTBL_STATIC_ASSERT(offsetof(struct remote_resource_table, reset_epoch) == 0x70,
    "reset_epoch must be at offset 0x70 (identical on CR8 + CA55 agent)");
RSCTBL_STATIC_ASSERT(offsetof(struct remote_resource_table, cr8_reset_ack_epoch) == 0x74,
    "cr8_reset_ack_epoch must be at offset 0x74 (identical on CR8 + CA55 agent)");
RSCTBL_STATIC_ASSERT(sizeof(struct remote_resource_table) == 0x78,
    "remote_resource_table size must be 0x78 (identical on CR8 + CA55 agent)");
RSCTBL_STATIC_ASSERT(sizeof(struct remote_resource_table) <= CFG_RSCTBL_MAP_SIZE,
    "resource table must fit the mapped rsctbl window");

#ifndef __linux__                      /* FreeRTOS (CR8 firmware) */
void * get_resource_table(int rsc_id, unsigned int * len);

/* Idempotent boot init: copies the init image at most once so a later call
 * cannot clobber DRIVER_OK already set by the CA55 master. */
void   init_resource_table(void);

/* Unconditional re-arm: ALWAYS copies the init image. For products whose
 * master-disconnect watchdog re-initializes the table before tearing the
 * transport down (drone reconnect path). Leaves the init guard satisfied. */
void   reinit_resource_table(void);

#endif

#endif                                 /* RSC_TABLE_H_ */
