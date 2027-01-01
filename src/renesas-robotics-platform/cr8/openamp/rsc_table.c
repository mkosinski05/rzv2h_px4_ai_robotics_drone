/*
* Copyright (c) 2020 - 2024 Renesas Electronics Corporation and/or its affiliates
*
* SPDX-License-Identifier: BSD-3-Clause
*/

#include "rsc_table.h"
#include <stdbool.h>
#include <string.h>

#ifdef __ICCARM__
 #pragma location=".resource_table"
struct remote_resource_table resources[2];
#else
struct remote_resource_table __resource resources[2];
#endif

struct remote_resource_table resources_init[] =
{
    {
        /* Version */
        1,

        /* NUmber of table entries */
        NUM_TABLE_ENTRIES,

        /* reserved fields */
        {0,                   0},

        /* Offsets of rsc entries */
        {
            offsetof(struct remote_resource_table, rproc_mem),
            offsetof(struct remote_resource_table, rpmsg_vdev)
        },

        {RSC_RPROC_MEM,       RPMSG_MEM_BASE, RPMSG_MEM_BASE, RPMSG_MEM_SIZE, 0},

#ifdef __ICCARM__

        /* Virtio device entry */
        {
            RSC_VDEV, VIRTIO_ID_RPMSG_, VRING_NOTIFYID0, RPMSG_IPU_C0_FEATURES, 0, 0, 0,
            NUM_VRINGS,{0,                   0},
            {
                /* Vring rsc entry - part of vdev rsc entry */
                {CFG_VRING0_BASE0_PA, CFG_VRING_ALIGN0, CFG_RPMSG_NUM_BUFS0, 0, 0},
                {CFG_VRING1_BASE0_PA, CFG_VRING_ALIGN0, CFG_RPMSG_NUM_BUFS0, 0, 0}
            }
        }
#else

        /* Virtio device entry */
        {
            RSC_VDEV, VIRTIO_ID_RPMSG_, VRING_NOTIFYID0, RPMSG_IPU_C0_FEATURES, 0, 0, 0,
            NUM_VRINGS,{0,                   0},
        },

        /* Vring rsc entry - part of vdev rsc entry */
        {CFG_VRING0_BASE0_PA, CFG_VRING_ALIGN0, CFG_RPMSG_NUM_BUFS0, 0, 0},
        {CFG_VRING1_BASE0_PA, CFG_VRING_ALIGN0, CFG_RPMSG_NUM_BUFS0, 0, 0},

        /* B2 reset_epoch handshake (tail-append @0x70/0x74) — explicit zero init;
         * static storage already zero-initializes these, this only silences
         * -Wmissing-field-initializers (byte-identical object). */
        0, 0
#endif
    },
    {
        /* Version */
        1,

        /* NUmber of table entries */
        NUM_TABLE_ENTRIES,

        /* reserved fields */
        {0,                   0},

        /* Offsets of rsc entries */
        {
            offsetof(struct remote_resource_table, rproc_mem),
            offsetof(struct remote_resource_table, rpmsg_vdev)
        },

        {RSC_RPROC_MEM,       RPMSG_MEM_BASE, RPMSG_MEM_BASE, RPMSG_MEM_SIZE, 0},

#ifdef __ICCARM__

        /* Virtio device entry */
        {
            RSC_VDEV, VIRTIO_ID_RPMSG_, VRING_NOTIFYID1, RPMSG_IPU_C0_FEATURES, 0, 0, 0,
            NUM_VRINGS,{0,                   0},
            {
                /* Vring rsc entry - part of vdev rsc entry */
                {CFG_VRING0_BASE1_PA, CFG_VRING_ALIGN1, CFG_RPMSG_NUM_BUFS1, 1, 0},
                {CFG_VRING1_BASE1_PA, CFG_VRING_ALIGN1, CFG_RPMSG_NUM_BUFS1, 1, 0}
            }
        }
#else

        /* Virtio device entry */
        {
            RSC_VDEV, VIRTIO_ID_RPMSG_, VRING_NOTIFYID1, RPMSG_IPU_C0_FEATURES, 0, 0, 0,
            NUM_VRINGS,{0,                   0},
        },

        /* Vring rsc entry - part of vdev rsc entry */
        {CFG_VRING0_BASE1_PA, CFG_VRING_ALIGN1, CFG_RPMSG_NUM_BUFS1, 1, 0},
        {CFG_VRING1_BASE1_PA, CFG_VRING_ALIGN1, CFG_RPMSG_NUM_BUFS1, 1, 0},

        /* B2 reset_epoch handshake — explicit zero init (see vdev0 note). */
        0, 0
#endif
    },
};

/* Init-guard contract (Phase E):
 *   init_resource_table()   — copies the init image AT MOST ONCE (idempotent);
 *   reinit_resource_table() — ALWAYS copies the init image;
 *   no path ever clears the guard. The guard has static storage duration, so it
 *   resets exactly when the C runtime re-initializes .data/.bss — i.e. whenever
 *   `resources` itself is reloaded (U-Boot firmware load / remoteproc reload). */
static bool s_rsctbl_initialized = false;

static void rsctbl_copy_init_image (void)
{
    memcpy(resources, resources_init, sizeof(resources_init));
    s_rsctbl_initialized = true;
}

void init_resource_table (void)
{
    // Idempotent: skip if already initialized so we don't clobber the
    // DRIVER_OK status that the MASTER (CA55) may have already set.
    if (s_rsctbl_initialized)
        return;

    rsctbl_copy_init_image();
}

void reinit_resource_table (void)
{
    // Unconditional re-arm for master-disconnect watchdogs (drone reconnect
    // path): the master has exited, so clobbering its status is the point.
    rsctbl_copy_init_image();
}

void * get_resource_table (int rsc_id, unsigned int * len)
{
    *len = sizeof(resources[rsc_id]);

    return (void *) &resources[rsc_id];
}
