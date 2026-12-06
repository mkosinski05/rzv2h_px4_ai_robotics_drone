/*
 * Copyright (c) 2014, Mentor Graphics Corporation
 * All rights reserved.
 *
 * Copyright (C) 2015 Xilinx, Inc.  All rights reserved.
 * Copyright (c) 2020, eForce Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 ****************************************************************************
 * @par     History
 *          - rev 1.0 (2020.10.27) Imada
 *            First release for RZ/G2
 ****************************************************************************
 */

#ifndef RSC_TABLE_H_
#define RSC_TABLE_H_

#include <stddef.h>
#include "openamp/open_amp.h"
#include "platform_info.h"

/* Place resource table in special ELF section */
#if defined(__CC_ARM) || defined(__GNUC__)
#define __section_t(S)          __attribute__((__section__(#S)))
#define __resource              __section_t(.resource_table)
#else
#define __resource
#endif

#define RPMSG_IPU_C0_FEATURES   (1U)

/* VirtIO rpmsg device id */
#define VIRTIO_ID_RPMSG_        (7U)

#define NUM_VRINGS              (2U)
#define NUM_TABLE_ENTRIES       (2U)
#define NO_RESOURCE_ENTRIES     (2U)

/* Resource table UIO device */
#define CFG_RSCTBL_DEV_NAME     "42f00000.rsctbl"
#define CFG_RSCTBL_MEM_PA       (0x42f00000U)
#define CFG_RSCTBL_MAP_SIZE     (0x00001000U) // 4KB

#if defined(__CC_ARM) || defined(__GNUC__)
/* MDK_ARM compiler does not apply __packed__ for this */
struct remote_resource_table {
    unsigned int version;
    unsigned int num;
    unsigned int reserved[2];
    unsigned int offset[NO_RESOURCE_ENTRIES];
    /* rproc memory entry */
    struct fw_rsc_rproc_mem rproc_mem;
    /* rpmsg vdev entry */
    struct fw_rsc_vdev rpmsg_vdev;
    struct fw_rsc_vdev_vring rpmsg_vring0;
    struct fw_rsc_vdev_vring rpmsg_vring1;

    /* B2 — virtqueue reset_epoch handshake (tail-append, offset 0x70).
     * Byte-identical with the canonical platform copy + the drone CR8 copy
     * (src/soc_platform/rsc_table.h). drone is cap-OFF so this is inert here; present
     * for one canonical cross-product rsc_table ABI. */
    uint32_t reset_epoch;          /* CA55-written */
    uint32_t cr8_reset_ack_epoch;  /* CR8-written  */
};

#elif __ICCARM__
/* Workaround for IAR compiler
 * IAR compiler does not allow array of zero length in struct definition
 * so the definition of fw_rsc_vdev must be overriden.
 */
OPENAMP_PACKED_BEGIN
struct my_fw_rsc_vdev {
    uint32_t type;
    uint32_t id;
    uint32_t notifyid;
    uint32_t dfeatures;
    uint32_t gfeatures;
    uint32_t config_len;
    uint8_t status;
    uint8_t num_of_vrings;
    uint8_t reserved[2];
    struct fw_rsc_vdev_vring vring[NUM_VRINGS];
} OPENAMP_PACKED_END;

/* Resource table for the given remote */
OPENAMP_PACKED_BEGIN
struct remote_resource_table {
    unsigned int version;
    unsigned int num;
    unsigned int reserved[2];
    unsigned int offset[NO_RESOURCE_ENTRIES];
    /* rproc memory entry */
    struct fw_rsc_rproc_mem rproc_mem;
    /* rpmsg vdev entry */
    struct my_fw_rsc_vdev rpmsg_vdev;

    /* B2 — virtqueue reset_epoch handshake (tail-append, offset 0x70). See note
     * in the __GNUC__ branch above. MUST match the canonical copy byte-for-byte. */
    uint32_t reset_epoch;          /* CA55-written */
    uint32_t cr8_reset_ack_epoch;  /* CR8-written  */
} OPENAMP_PACKED_END;
#endif

/* B2 layout guard — fixed shared-DRAM offsets; both branches MUST agree. drone is
 * cap-OFF so the agent never touches reset_epoch/ack, but the canonical ABI is
 * uniform across products. tools/check-rsctbl-abi.py enforces these literals. */
#if defined(__cplusplus)
#  define RSCTBL_STATIC_ASSERT(c, m) static_assert(c, m)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#  define RSCTBL_STATIC_ASSERT(c, m) _Static_assert(c, m)
#else
#  define RSCTBL_STATIC_ASSERT(c, m) typedef char rsctbl_static_assert_failed[(c) ? 1 : -1]
#endif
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

#ifndef __linux__ /* uC3 */
void *get_resource_table (int rsc_id, unsigned int *len);
#endif

#endif /* RSC_TABLE_H_ */
