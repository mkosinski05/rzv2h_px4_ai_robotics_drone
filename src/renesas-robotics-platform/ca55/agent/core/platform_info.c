/*
 * Copyright (c) 2014, Mentor Graphics Corporation
 * All rights reserved.
 * Copyright (c) 2017 Xilinx, Inc.
 * Copyright (c) 2020, eForce Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**************************************************************************
 * FILE NAME
 *
 *       platform_info.c
 *
 * DESCRIPTION
 *
 *       This file define platform specific data and implements APIs to set
 *       platform specific information for OpenAMP.
 *
 * @par  History
 *       - rev 1.0 (2020.10.21) Imada
 *         Initial version.
 *
 **************************************************************************/

#include <metal/atomic.h>
#include <metal/assert.h>
#include <metal/device.h>
#include <metal/irq.h>
#include <metal/utilities.h>
#include <metal/sleep.h>
#include <metal/io.h>
#include <openamp/rpmsg_virtio.h>
#include "platform_info.h"
#include "rsc_table.h"
#include "helper.h"
#ifdef __linux__
#include <sched.h>
#include <stddef.h>
#include <pthread.h>
#include <errno.h>
#include <time.h>
#else /* uC3 */
#include <metal/sys.h>
#endif

#ifdef __linux__
#define _rproc_wait()  (sched_yield())
#endif

#define min(a,b) \
    ({ __typeof__ (a) _a = (a); \
        __typeof__ (b) _b = (b); \
      (_a > _b) ? _b : _a; })

/* Variables */
/* IPI dedicated task */
#ifndef __linux__ /* uC3 */
static ID ipi_tsk_id[CFG_RPMSG_SVCNO] = {0};
#endif

/** flag SIGINT or SIGTERM have been received */
extern int force_stop;

/** to stop execution until received an interrupt.  */
extern pthread_mutex_t mutex;
extern pthread_cond_t cond[MBX_CH_NUM];
extern pthread_key_t thkey;
extern int tindex;

struct mbx_channel chn_info[MBX_CH_NUM] ={
    {0, 0, 0                 }, //UIO MBX
	{5, 8 ,INT_MHU_RSP_CH8_NS}, //CM33
	{3, 6 ,INT_MHU_RSP_CH6_NS}, //CR8 core0
    {4, 7 ,INT_MHU_RSP_CH7_NS}, //CR8 core1
};

/** This strucure array is initilized in rz_proc_notify() */
struct mhu_send_type send_type_info[MBX_CH_NUM] ={
    {MHU_SEND_TYPE_MSG},
};

/* IPI(MBX) information */
struct ipi_info ipi[UIO_MAX] = {
{
    MBX_DEV_NAME, // name
    DEV_BUS_NAME, // bus_name
    NULL, // dev
    NULL, // io
    0, // irq_info
    0, // registered
    {0, 0}, // mbx_chn
    0, // chn_mask (not used on this SoC)
#ifdef __linux__
    ATOMIC_FLAG_INIT, // sync
    0, // notify_id
#else /* uC3 */
    {E_ID, E_ID}, // ipi_sem_id
#endif
},
{
    "receiver@10480100", // name
    DEV_BUS_NAME, // bus_name
    NULL, // dev
    NULL, // io
    0, // irq_info
    0, // registered
    {0, 0}, // mbx_chn
    0, // chn_mask (not used on this SoC)
#ifdef __linux__
    ATOMIC_FLAG_INIT, // sync
    0, // notify_id
#else /* uC3 */
    {E_ID, E_ID}, // ipi_sem_id
#endif
},
{
    "receiver@104800C0", // name1
    DEV_BUS_NAME, // bus_name
    NULL, // dev
    NULL, // io
    0, // irq_info
    0, // registered
    {0, 0}, // mbx_chn
    0, // chn_mask (not used on this SoC)
#ifdef __linux__
    ATOMIC_FLAG_INIT, // sync
    0, // notify_id
#else /* uC3 */
    {E_ID, E_ID}, // ipi_sem_id
#endif
},
{
    "receiver@104800E0", // name1
    DEV_BUS_NAME, // bus_name
    NULL, // dev
    NULL, // io
    0, // irq_info
    0, // registered
    {0, 0}, // mbx_chn
    0, // chn_mask (not used on this SoC)
#ifdef __linux__
    ATOMIC_FLAG_INIT, // sync
    0, // notify_id
#else /* uC3 */
    {E_ID, E_ID}, // ipi_sem_id
#endif
},
};

/* vring information */
struct vring_info vrinfo[CFG_RPMSG_SVCNO] = {
    {
        { // rsc
            CFG_RSCTBL_DEV_NAME, // name
            DEV_BUS_NAME, // bus_name
            NULL, // dev
            NULL, // io
            NULL, // mem
        },
        { // ctl
            CFG_VRING_CTL_NAME0, // name
            DEV_BUS_NAME, // bus_name
            NULL, // dev
            NULL, // io
            NULL, // mem
        },
        { // shm
            CFG_VRING_SHM_NAME0, // name
            DEV_BUS_NAME, // bus_name
            NULL, // dev
            NULL, // io
            NULL, // mem
        },
    },
    {
        { // rsc
            CFG_RSCTBL_DEV_NAME, // name
            DEV_BUS_NAME, // bus_name
            NULL, // dev
            NULL, // io
            NULL, // mem
        },
        { // ctl
            CFG_VRING_CTL_NAME1, // name
            DEV_BUS_NAME, // bus_name
            NULL, // dev
            NULL, // io
            NULL, // mem
        },
        { // shm
            CFG_VRING_SHM_NAME1, // name
            DEV_BUS_NAME, // bus_name
            NULL, // dev
            NULL, // io
            NULL, // mem
        },
    }
};

/* shared memory information */
struct shm_info shm = {
    SHM_DEV_NAME, // name
    DEV_BUS_NAME, // bus_name
    NULL, // dev
    NULL, // io
    NULL, // mem
};


/* processor operations at RZ/G2. It defines
 * notification operation and remote processor managementi operations. */
extern struct remoteproc_ops rz_proc_ops;

/* RPMsg virtio shared buffer pool */
static __thread struct rpmsg_virtio_shm_pool shpool;

/** Reusing shared resources */
static struct remote_resource_table *g_rsc_table = NULL;

#ifndef __linux__ /* uC3 */
static void start_ipi_task(void *platform);
#endif

#ifdef __linux__
static inline void virtio_clear_status(void *rsc_table) {
    struct remote_resource_table *rt = (struct remote_resource_table *)rsc_table;

    rt->rpmsg_vdev.status = 0x0;

    return ;
}

/* ===== Phase B2: OpenAMP reset_epoch recovery (capability-gated) =============
 *
 * This whole block is the platform-side of the openamp_reset_epoch_recovery
 * policy (agent_plugin.h). It is ENABLED per product: a CR8 peer that implements
 * the rsc_table reset_epoch tail ABI and acks on its create wait-path. When the
 * capability is OFF (LEGACY/drone), g_reset_recovery_enabled stays 0 and every
 * site below behaves exactly as before this commit (create-once, status-clear on
 * release / create-err / signal). custom_agent sets the flag once at startup. */
static int g_reset_recovery_enabled = 0;

/* Exact active resource-table pointer for the cap-ON vdev, cached at create time.
 * g_rsc_table is the BASE of the replicated table array; the active table for a
 * CLI-selected rsc_index may be &g_rsc_table[rsc_index]. The async-signal-safe
 * shutdown poison must target THIS table (rproc->rsc_table), not always table 0. */
static volatile struct remote_resource_table *g_signal_rsc_table = NULL;

void platform_set_reset_recovery(int enabled)
{
    g_reset_recovery_enabled = enabled ? 1 : 0;
}

/* Field offsets within struct remote_resource_table for the shared control fields
 * the handshake touches. Accessed via metal_io_* against rproc->rsc_io (with
 * explicit fences) rather than raw struct stores, so the epoch/status/ack
 * visibility ordering is well-defined across the CA55<->CR8 shared DRAM. */
#define RSC_OFF_STATUS      (offsetof(struct remote_resource_table, rpmsg_vdev) + \
                             offsetof(struct fw_rsc_vdev, status))
#define RSC_OFF_RESET_EPOCH (offsetof(struct remote_resource_table, reset_epoch))
#define RSC_OFF_ACK_EPOCH   (offsetof(struct remote_resource_table, cr8_reset_ack_epoch))

/* CR8 detects the status-clear by polling at ~1 Hz, so the ack-wait budget must
 * comfortably exceed one poll period + CR8 teardown. */
#define RESET_EPOCH_ACK_TIMEOUT_MS   5000u
#define RESET_EPOCH_POLL_INTERVAL_MS 5u

static uint32_t rsc_read32(struct remoteproc *rproc, size_t field_off)
{
    void *v = (uint8_t *)rproc->rsc_table + field_off;
    if (rproc->rsc_io) {
        unsigned long off = metal_io_virt_to_offset(rproc->rsc_io, v);
        if (off != METAL_BAD_OFFSET)
            return metal_io_read32(rproc->rsc_io, off);
    }
    return *(volatile uint32_t *)v;
}

static void rsc_write32(struct remoteproc *rproc, size_t field_off, uint32_t val)
{
    void *v = (uint8_t *)rproc->rsc_table + field_off;
    if (rproc->rsc_io) {
        unsigned long off = metal_io_virt_to_offset(rproc->rsc_io, v);
        if (off != METAL_BAD_OFFSET) {
            metal_io_write32(rproc->rsc_io, off, val);
            return;
        }
    }
    *(volatile uint32_t *)v = val;
}

static uint8_t rsc_read8(struct remoteproc *rproc, size_t field_off)
{
    void *v = (uint8_t *)rproc->rsc_table + field_off;
    if (rproc->rsc_io) {
        unsigned long off = metal_io_virt_to_offset(rproc->rsc_io, v);
        if (off != METAL_BAD_OFFSET)
            return metal_io_read8(rproc->rsc_io, off);
    }
    return *(volatile uint8_t *)v;
}

static void rsc_write8(struct remoteproc *rproc, size_t field_off, uint8_t val)
{
    void *v = (uint8_t *)rproc->rsc_table + field_off;
    if (rproc->rsc_io) {
        unsigned long off = metal_io_virt_to_offset(rproc->rsc_io, v);
        if (off != METAL_BAD_OFFSET) {
            metal_io_write8(rproc->rsc_io, off, val);
            return;
        }
    }
    *(volatile uint8_t *)v = val;
}

/* Reset-epoch barrier (run at the TOP of platform_create_rpmsg_vdev when the
 * capability is ON, before any vring-zero / vdev-create / DRIVER_OK). Forces a
 * stale/live CR8 to fully reset its private virtqueue state before we hand it a
 * fresh (avail->idx, used->idx) = (0, N) ring.
 *
 * Returns 0 to proceed with create; non-zero = FAIL-CLOSED (caller must NOT zero
 * rings, create the vdev, or set DRIVER_OK). */
static int platform_reset_epoch_barrier(struct remoteproc *rproc)
{
    uint8_t  status;
    uint32_t epoch, ack, new_epoch;
    unsigned waited;

    if (!rproc || !rproc->rsc_table)
        return 0;

    status = rsc_read8(rproc, RSC_OFF_STATUS);
    epoch  = rsc_read32(rproc, RSC_OFF_RESET_EPOCH);
    ack    = rsc_read32(rproc, RSC_OFF_ACK_EPOCH);

    /* Gate: run the handshake only when a prior/live CR8 session may hold stale
     * virtqueue state.
     *   status != 0  : agent kill/restart left stale DRIVER_OK in shared DRAM.
     *   epoch != ack : a previous handshake cleared status but CR8 never acked
     *                  (CA55 crashed/timed-out mid-handshake) — still stale.
     * Cold boot is (status=0, epoch=0, ack=0): skip — CR8 may be absent, so we
     * must NOT block here (the normal create path lets the master set DRIVER_OK
     * and CR8's rpmsg_virtio_wait_remote_ready unblocks). */
    if (status == 0 && epoch == ack)
        return 0;

    /* new_epoch = max(epoch, ack) + 1: a warm reboot does NOT zero the rsctbl, so
     * a prior session can leave cr8_reset_ack_epoch ahead of reset_epoch. Plain
     * epoch+1 could land exactly on that stale ack -> the wait below would pass
     * instantly with CR8 never acking. max(epoch,ack)+1 is strictly greater than
     * BOTH, so only a fresh CR8 write can satisfy the wait. Publish epoch BEFORE
     * clearing status so CR8 never observes status==0 with a stale epoch. */
    new_epoch = ((epoch > ack) ? epoch : ack) + 1u;
    rsc_write32(rproc, RSC_OFF_RESET_EPOCH, new_epoch);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    /* Signal reset by clearing virtio status. This is now the ONLY status-clear
     * path on the reconnect side (release no longer clears status when the
     * capability is ON — see platform_release_rpmsg_vdev). */
    rsc_write8(rproc, RSC_OFF_STATUS, 0);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    LPRINTF("[B2] reset_epoch barrier: status was 0x%x, epoch %u->%u (ack was %u); waiting CR8 ack...",
            (unsigned)status, epoch, new_epoch, ack);

    for (waited = 0; ; ) {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);

        /* Early-abort on CR8 reboot (Option B): reset_epoch is CA55-owned — the
         * only other writer is CR8's boot-time init_resource_table() memcpy, which
         * reinitializes the whole rsctbl (zeroing the epoch tail). If our own
         * reset_epoch no longer reads back what we just wrote, CR8 rebooted/reinit'd
         * the table under us; abort the wait immediately and let the caller re-run
         * the barrier (which then sees a fresh 0/0 -> cold path) instead of burning
         * the full ack timeout. */
        uint32_t cur_epoch = rsc_read32(rproc, RSC_OFF_RESET_EPOCH);
        if (cur_epoch != new_epoch) {
            LPRINTF("[B2] reset_epoch changed while waiting (%u -> %u) — CR8 rsctbl "
                    "reinit/reboot; aborting barrier for cold retry", new_epoch, cur_epoch);
            return -EAGAIN;
        }

        ack = rsc_read32(rproc, RSC_OFF_ACK_EPOCH);
        if (ack == new_epoch) {
            LPRINTF("[B2] CR8 acked epoch=%u after %u ms", new_epoch, waited);
            return 0;
        }
        if (waited >= RESET_EPOCH_ACK_TIMEOUT_MS) {
            LPRINTF("[B2] TIMEOUT waiting CR8 ack (epoch=%u ack=%u, %u ms) — fail-closed,"
                    " NOT proceeding to create/DRIVER_OK", new_epoch, ack, waited);
            return -1;
        }
        metal_sleep_usec((unsigned long)RESET_EPOCH_POLL_INTERVAL_MS * 1000ul);
        waited += RESET_EPOCH_POLL_INTERVAL_MS;
    }
}

/* B2 peer-reset detector. The agent (virtio master) sets DRIVER_OK on create. A
 * SILENT CR8 reboot (hard reset, no unbind, no platform_poll error) re-runs CR8's
 * init_resource_table(), whose memcpy reinitializes the rsctbl and clears the vdev
 * status. So once connected, a status that has lost its DRIVER_OK bit means CR8
 * reset underneath us -> reconnect. Returns 1 if a peer reset is detected, else 0.
 * Only valid to call AFTER create has set DRIVER_OK. */
int platform_peer_reset_detected(struct remoteproc *rproc)
{
    uint8_t status;

    if (!g_reset_recovery_enabled)
        return 0;
    if (!rproc || !rproc->rsc_table)
        return 0;

    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    status = rsc_read8(rproc, RSC_OFF_STATUS);
    return (status & VIRTIO_CONFIG_STATUS_DRIVER_OK) ? 0 : 1;
}

/* Orderly-shutdown teardown notify for the capability-ON path. ASYNC-SIGNAL-SAFE:
 * raw volatile stores to g_signal_rsc_table — the EXACT active table for the
 * created vdev (rproc->rsc_table), cached at create time, NOT the replicated-array
 * base g_rsc_table — with no metal_io offset lookup, no malloc, no locks, no printf
 * (like platform_clear_driver_ok()), so it is callable from the SIGINT/SIGTERM stop
 * handler, which is core's actual clean-shutdown path (it _exit()s; fini_function
 * does not run on a signal).
 *
 * Poisons the generation BEFORE clearing status: reset_epoch = max(epoch,ack)+1
 * then status=0. This gives CR8 a clean teardown signal AND guarantees a restarted
 * agent cannot observe (status==0 && epoch==ack) and skip the barrier before CR8
 * has retired its old virtqueue. Correctness does not depend on any post-clear wait. */
void platform_reset_generation_and_clear(void)
{
    volatile struct remote_resource_table *rt = g_signal_rsc_table;
    uint32_t epoch, ack, new_epoch;

    if (!rt)
        return;

    epoch     = rt->reset_epoch;
    ack       = rt->cr8_reset_ack_epoch;
    new_epoch = ((epoch > ack) ? epoch : ack) + 1u;

    rt->reset_epoch = new_epoch;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    rt->rpmsg_vdev.status = 0x0;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}
#endif

static struct remoteproc *
platform_create_proc(int proc_index, int rsc_index, int mbx_index)
{
    void *rsc_table;
    unsigned int rsc_size;
    int ret = 0;
    struct remoteproc *rproc_inst;
    struct remoteproc_priv *rproc_priv;
#ifdef __linux__
    metal_phys_addr_t pa;
    static struct metal_io_region *g_rsc_io = NULL;
#endif

    /* Allocate and initialize remoteproc_priv instance */
    rproc_priv = metal_allocate_memory(sizeof(struct remoteproc_priv));
    if (!rproc_priv) {
        return NULL;
    }
    memset(rproc_priv, 0, sizeof(*rproc_priv));
    rproc_priv->notify_id = (unsigned int)proc_index;
    rproc_priv->mbx_chn_id = mbx_index;

    /* Allocate remoteproc instance */
    rproc_inst = metal_allocate_memory(sizeof(struct remoteproc));
    if (!rproc_inst) {
        goto err1;
    }
    memset(rproc_inst, 0, sizeof(*rproc_inst));
    /* remoteproc initialization */
    if (!remoteproc_init(rproc_inst, &rz_proc_ops, rproc_priv)) {
        goto err2;
    }

    /*
     * Mmap shared memories
     * Or shall we constraint that they will be set as carved out
     * in the resource table?
     */
    if (g_rsc_table) {
        rproc_inst->rsc_table = rsc_table = &g_rsc_table[rsc_index];
        rproc_inst->rsc_len = rsc_size = sizeof(struct remote_resource_table);
        rproc_inst->rsc_io = g_rsc_io;

        goto skip;
    }
#ifdef __linux__
    rsc_size = sizeof(struct remote_resource_table);
    pa = CFG_RSCTBL_MEM_PA;
    rsc_table = remoteproc_mmap(rproc_inst, &pa,
                NULL, rsc_size * MBX_CH_NUM,
                0, NULL);
    if (!rsc_table) {
        LPRINTF("Failed to map the resource table.");
        goto err2;
    }
#else /* uC3 */
    rsc_table = get_resource_table(rsc_index, &rsc_size);
    rproc_inst->rsc_io = rproc_priv->vr_info[VRING_RSC].io;
#endif

    /* Parse resource table to remoteproc */
    ret = remoteproc_set_rsc_table(rproc_inst, rsc_table, rsc_size);
    if (ret) {
        /* If the resource table is not yet initialized by the remote, retry */
        unsigned int retries = 0;
        const unsigned int max_retries = 500;
        while (ret && retries++ < max_retries) {
            metal_sleep_usec(1000); /* wait 1ms */
            ret = remoteproc_set_rsc_table(rproc_inst, rsc_table, rsc_size);
        }
    }
    if (ret) {
        LPRINTF("Failed to intialize remoteproc");
        goto err2;
    }
    g_rsc_table = rsc_table;
    g_rsc_io = rproc_inst->rsc_io;
skip:
    LPRINTF("Initialize remoteproc successfully.");

    return rproc_inst;
err2:
    (void)remoteproc_remove(rproc_inst);
    metal_free_memory(rproc_inst);
err1:
    metal_free_memory(rproc_priv);
    return NULL;
}

struct  rpmsg_device *
platform_create_rpmsg_vdev(struct remoteproc *rproc, unsigned int vdev_index,
               unsigned int role,
               void (*rst_cb)(struct virtio_device *vdev),
               rpmsg_ns_bind_cb ns_bind_cb)
{
    struct remoteproc_priv *prproc;
    struct rpmsg_virtio_device *rpmsg_vdev;
    struct virtio_device *vdev = NULL;
    struct metal_io_region *shbuf_io;
    metal_phys_addr_t pa;
#ifdef __linux__
    void *shbuf;
    size_t len;
#endif
    int ret;

    prproc = rproc->priv;

#ifdef __linux__
    if (g_reset_recovery_enabled) {
        /* B2: before touching any ring, force a stale/live CR8 to reset its private
         * virtqueue via the reset_epoch handshake. Fail-closed — on timeout do NOT
         * zero rings, create the vdev, or set DRIVER_OK (returning here keeps the
         * stale state intact for the next create attempt to re-evaluate). */
        if (platform_reset_epoch_barrier(rproc) != 0) {
            LPRINTF("platform_create_rpmsg_vdev: reset_epoch barrier failed — aborting create");
            return NULL;
        }
        /* Cache the exact active table for the signal-safe shutdown poison (NOT the
         * array base): rproc->rsc_table is the authoritative table this vdev uses. */
        g_signal_rsc_table = (volatile struct remote_resource_table *)rproc->rsc_table;
        /* The handshake guarantees CR8 reset its private vq_available_idx, so both
         * sides now start from (avail->idx, used->idx) = (0, N). Zero the ENTIRE
         * vring-CTL region (descriptors + avail + used) and the SHM pool before
         * DRIVER_OK — this replaces the old "preserve avail ring" hack + avail->idx
         * bump (which platform core never carried). */
        {
            metal_phys_addr_t zpa = metal_io_phys(prproc->vr_info[VRING_SHM].io, 0x0U);
            struct metal_io_region *zshm = remoteproc_get_io_with_pa(rproc, zpa);
            if (zshm) {
                size_t shm_len = metal_io_region_size(zshm);
                for (size_t zoff = 0; zoff + 4 <= shm_len; zoff += 4)
                    metal_io_write32(zshm, zoff, 0);
                LPRINTF("vring-SHM pre-zeroed (%zu bytes)", shm_len);
            }
            if (prproc->vr_info[VRING_CTL].io) {
                metal_phys_addr_t ctl_pa = metal_io_phys(prproc->vr_info[VRING_CTL].io, 0);
                struct metal_io_region *ctl_io = remoteproc_get_io_with_pa(rproc, ctl_pa);
                if (ctl_io) {
                    size_t ctl_len = metal_io_region_size(ctl_io);
                    for (size_t zoff = 0; zoff + 4 <= ctl_len; zoff += 4)
                        metal_io_write32(ctl_io, zoff, 0);
                    LPRINTF("vring-CTL fully zeroed (descs+avail+used) — B2 (0,N) invariant");
                }
            }
        }
    }
#endif

    rpmsg_vdev = metal_allocate_memory(sizeof(*rpmsg_vdev));
    if (!rpmsg_vdev)
        return NULL;
    memset(rpmsg_vdev, 0, sizeof(*rpmsg_vdev));

    LPRINTF("creating remoteproc virtio");
    vdev = remoteproc_create_virtio(rproc, (int)vdev_index, role, rst_cb);
    if (!vdev) {
        LPRINTF("failed remoteproc_create_virtio");
        goto err;
    }

    pa = metal_io_phys(prproc->vr_info[VRING_SHM].io, 0x0U);
    shbuf_io = remoteproc_get_io_with_pa(rproc, pa);
    if (!shbuf_io) {
        LPRINTF("failed remoteproc_get_io_with_pa");
        goto err;
    }

    /* Only RPMsg virtio master needs to initialize the shared buffers pool */
#ifdef __linux__
    LPRINTF("initializing rpmsg shared buffer pool");
    shbuf = metal_io_phys_to_virt(shbuf_io, pa);
    len = metal_io_region_size(prproc->vr_info[VRING_SHM].io);
    rpmsg_virtio_init_shm_pool(&shpool, shbuf, len);
#endif

    LPRINTF("initializing rpmsg vdev");
    /* RPMsg virtio slave can set shared buffers pool argument to NULL */
    ret =  rpmsg_init_vdev(rpmsg_vdev, vdev, ns_bind_cb,
                   shbuf_io,
                   &shpool);
    if (ret) {
        LPRINTF("failed rpmsg_init_vdev");
        goto err;
    }

#ifndef __linux__ /* uC3 */
    start_ipi_task(rproc);
#endif

    return rpmsg_virtio_get_rpmsg_device(rpmsg_vdev);
err:
#ifdef __linux__
    /* cap ON (B2): do NOT clear status here — the reset_epoch barrier is the sole
     * status-clear owner. Leaving status as-is on a failed create lets the next
     * platform_create_rpmsg_vdev re-evaluate the gate and re-run the handshake. */
    if (!g_reset_recovery_enabled)
        virtio_clear_status(rproc->rsc_table);
#endif
    if (vdev)                       /* NULL if remoteproc_create_virtio() failed */
        remoteproc_remove_virtio(rproc, vdev);
    metal_free_memory(rpmsg_vdev);
    return NULL;
}

/**
 * @fn thread_specific_ipi
 * @brief Get the UIO in use by a thread
 * @return ipi_info
 */
static struct ipi_info *thread_specific_ipi(void)
{
    int *idx = pthread_getspecific(thkey);
    struct ipi_info *pipi;

    if ((*idx) < UIO_MAX) {
        pipi = &ipi[*idx];
    } else {
        pipi = NULL;
    }
    return pipi;
}

int platform_poll(struct remoteproc *rproc)
{
#ifdef __linux__
    unsigned int flags;
    int *idx = pthread_getspecific(thkey);
    struct ipi_info *pipi;

    pipi = thread_specific_ipi();
    if (!pipi) goto error_return;

    while(!force_stop) {
        flags = metal_irq_save_disable();
        if (!(atomic_flag_test_and_set(&pipi->sync))) {
            metal_irq_restore_enable(flags);
            __atomic_thread_fence(__ATOMIC_SEQ_CST); /* Memory barrier for cache coherency */
            remoteproc_get_notification(rproc, RSC_NOTIFY_ID_ANY);
            __atomic_thread_fence(__ATOMIC_SEQ_CST); /* Memory barrier after processing */
            break;
        }
        metal_irq_restore_enable(flags);

        /* Use timed wait instead of indefinite wait to enable periodic polling.
         * Use CLOCK_MONOTONIC: cond[*idx] is initialised with MONOTONIC in
         * init_global_vars(), so the absolute timeout must use the same clock.
         * CLOCK_REALTIME would cause immediate ETIMEDOUT on any wall-clock jump. */
        pthread_mutex_lock(&mutex);
        struct timespec timeout;
        clock_gettime(CLOCK_MONOTONIC, &timeout);

        /* Add 1ms timeout - poll every 1ms even if no IRQ */
        timeout.tv_nsec += 1000000; /* 1ms = 1,000,000 ns */
        if (timeout.tv_nsec >= 1000000000) {
            timeout.tv_sec += 1;
            timeout.tv_nsec -= 1000000000;
        }

        int wait_ret = pthread_cond_timedwait(&cond[*idx], &mutex, &timeout);
        pthread_mutex_unlock(&mutex);

        /* On timeout, actively poll virtqueue to check for pending messages */
        if (wait_ret == ETIMEDOUT) {
            __atomic_thread_fence(__ATOMIC_SEQ_CST); /* Memory barrier before checking virtqueue */
            /* Poll notification even on timeout to catch messages without IRQ */
            remoteproc_get_notification(rproc, RSC_NOTIFY_ID_ANY);
            __atomic_thread_fence(__ATOMIC_SEQ_CST); /* Memory barrier after processing */
        }
    }
#else /* uC3 */
    (void) rproc;
#endif
error_return:
    return 0;
}

int platform_init(unsigned long proc_id, unsigned long rsc_id, unsigned long mbx_id, struct remoteproc **platform)
{
    struct remoteproc *rproc;

    if (!platform) {
        LPRINTF("Failed to initialize platform," "NULL pointer to store platform data.");
        return -EINVAL;
    }

    if ((proc_id >= RPVDEV_MAX_NUM) || (rsc_id >= RPVDEV_MAX_NUM)) {
        LPRINTF("Invalid rproc number specified.");
        return -EINVAL;
    }

    LPRINTF("proc_id:%ld rsc_id:%ld mbx_id:%ld", proc_id, rsc_id, mbx_id);
    rproc = platform_create_proc((int)proc_id, (int)rsc_id,(int)mbx_id);
    if (!rproc) {
        LPRINTF("Failed to create remoteproc device.");
        return -EINVAL;
    }
    *platform = rproc;

    return 0;
}

void platform_release_rpmsg_vdev(struct remoteproc *rproc, struct rpmsg_device *rpdev)
{
    struct rpmsg_virtio_device *rpmsg_vdev;

    if (!rproc || !rpdev) {
        LPRINTF("platform_release_rpmsg_vdev: NULL rproc or rpdev, skipping");
        return;
    }

#ifdef __linux__
    /* cap OFF (legacy/drone): signal peer (CR8) we are tearing down by clearing
     * virtio status. cap ON (B2): the reset_epoch barrier owns status — do NOT
     * clear it on release, so the next create's gate (status!=0) fires and the
     * in-process reconnect re-runs the handshake. */
    if (!g_reset_recovery_enabled) {
        virtio_clear_status(rproc->rsc_table);
        LPRINTF("platform_release_rpmsg_vdev: virtio status cleared (peer notified)");
    } else {
        LPRINTF("platform_release_rpmsg_vdev: status preserved (B2 barrier owns it)");
    }
#endif

    rpmsg_vdev = metal_container_of(rpdev, struct rpmsg_virtio_device, rdev);
    rpmsg_deinit_vdev(rpmsg_vdev);
    remoteproc_remove_virtio(rproc, rpmsg_vdev->vdev);
    metal_free_memory(rpmsg_vdev);

    /*
     * The remoteproc (rproc) handle and its rsc_table are intentionally kept
     * alive so platform_create_rpmsg_vdev() can be called again on the same
     * handle.  g_rsc_table is preserved across release/re-create cycles.
     * platform_cleanup() is the only function that fully releases rproc.
     */
    LPRINTF("platform_release_rpmsg_vdev: vdev released, rproc handle reusable");
}

void platform_cleanup(struct remoteproc *rproc)
{
    if (rproc){
        (void)remoteproc_remove(rproc);

        /* Release the private area */
        metal_free_memory(rproc->priv);
        rproc->priv = NULL;
        metal_free_memory(rproc);
    }

    g_rsc_table = NULL;
}

/**
 * platform_clear_driver_ok - clear VIRTIO_CONFIG_STATUS_DRIVER_OK in the
 * shared SDRAM resource table so that CR8 stops sending MHU interrupts and
 * re-enters its "waiting for CA55 ready" poll loop.
 *
 * Safe to call from a signal handler (only performs a volatile store to
 * an already-mmap'd region — no malloc, no locks).
 */
void platform_clear_driver_ok(void)
{
#ifdef __linux__
    if (g_rsc_table) {
        virtio_clear_status(g_rsc_table);
    }
#endif
}

#ifndef __linux__ /* uC3 */
static void IpiTaskId(VP_INT exinf)
{
    struct remoteproc *rproc = exinf;
    struct remoteproc_priv *prproc = rproc->priv;
    int ret;

    while (1) {
        wai_sem(ipi[UIO_MBX].ipi_sem_id[prproc->notify_id]);

        /* Ignore a incoming interrupt if the virtio layer of a target remoteproc is not yet initialized */
        if (metal_list_is_empty(&rproc->vdevs)) {
            continue ;
        }

        ret = remoteproc_get_notification(rproc, RSC_NOTIFY_ID_ANY);
        if (ret) {
            LPRINTF("remoteproc_get_notification() failed with %d", reg);
        }
    }
}

static void start_ipi_task(void *platform)
{
    struct remoteproc *rproc = platform;
    struct remoteproc_priv *prproc = rproc->priv;
    const T_CSEM csem_ipi = { TA_TFIFO, 0, 1 };

    ipi[UIO_MBX].ipi_sem_id[prproc->notify_id] = acre_sem((T_CSEM*)&csem_ipi);

    T_CTSK ctsk_ipitask;
    ctsk_ipitask.tskatr = (TA_HLNG | TA_FPU | TA_ACT);
    ctsk_ipitask.name = "metal_ipi_tsk";
    ctsk_ipitask.itskpri = 2;
    ctsk_ipitask.stksz   = 0x400U;
    ctsk_ipitask.stk     = NULL;
    ctsk_ipitask.task =  (FP)IpiTaskId;
    ctsk_ipitask.exinf = (VP_INT)platform;
    ipi_tsk_id[prproc->notify_id] = acre_tsk((T_CTSK*)&ctsk_ipitask);

    if (ipi_tsk_id[prproc->notify_id] <= 0) {
        LPRINTF("Failed to register an interrupt service routine.");
    }
}
#endif
