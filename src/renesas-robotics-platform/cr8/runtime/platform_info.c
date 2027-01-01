/*
* Copyright (c) 2020 - 2024 Renesas Electronics Corporation and/or its affiliates
*
* SPDX-License-Identifier: BSD-3-Clause
*/

#include <metal/atomic.h>
#include <metal/assert.h>
#include <metal/device.h>
#include <metal/irq.h>
#include <metal/utilities.h>
#include <openamp/rpmsg_virtio.h>
#include <openamp/remoteproc.h>
#include "platform_info.h"
#include "rsc_table.h"
#include <metal/sys.h>
#include <sys/errno.h>

/*
 * W2 — reset_epoch ack capability (unified CR8 platform_info.c).
 *
 * Default OFF (drone PX4 / arm / hand): the ack wait-loop below is compiled out
 * entirely → legacy-equivalent (break on DRIVER_OK inside rpmsg_init_vdev's own wait).
 * WL defines CONFIG_OPENAMP_RESET_EPOCH_ACK=1 → the recovery handshake is compiled in.
 *
 * It MUST be a compile-time capability, never a runtime-dormant block: running the
 * loop unconditionally is NOT legacy-safe — state {DRIVER_OK, reset_epoch=1, ack=0}
 * never breaks (ep!=ak) and never acks (st!=0) → deadlock for a non-recovery peer.
 * See docs/cr8-runtime-w2-reset-epoch-plan.md.
 */
#ifndef CONFIG_OPENAMP_RESET_EPOCH_ACK
#define CONFIG_OPENAMP_RESET_EPOCH_ACK 0
#endif

#if CONFIG_OPENAMP_RESET_EPOCH_ACK
#include <metal/sleep.h>   /* metal_sleep_usec — reset_epoch ack wait loop */
#include <stdio.h>         /* printf — B2 instrumentation reaches the cr8_log_mem ring */
#endif

/* Variables */
/* IPI dedicated task */
static TaskHandle_t ipi_tsk_id[CFG_RPMSG_SVCNO] = {0, 0};

/* IPI(MBX) information */
struct ipi_info ipi =
{
    MBX_DEV_NAME,                      // name
    DEV_BUS_NAME,                      // bus_name
    NULL,                              // dev
    NULL,                              // io
    MBX_INT_NUM,                       // irq_info
    0,                                 // registered
    {0,    0         },                // mbx_chn (not used on this SoC)
    0,                                 // chn_mask (not used on this SoC)
    {NULL, NULL      },                // ipi_sem_id
};

/* vring information */
struct vring_info vrinfo[CFG_RPMSG_SVCNO] =
{
    {                                  // vinfo[0]
        {                              // rsc
            CFG_RSCTBL_DEV_NAME,       // name
            DEV_BUS_NAME,              // bus_name
            NULL,                      // dev
            NULL,                      // io
            {0},                       // mem
        },
        {                              // ctl
            CFG_VRING_CTL_NAME0,       // name
            DEV_BUS_NAME,              // bus_name
            NULL,                      // dev
            NULL,                      // io
            {0},                       // mem
        },
        {                              // shm
            CFG_VRING_SHM_NAME0,       // name
            DEV_BUS_NAME,              // bus_name
            NULL,                      // dev
            NULL,                      // io
            {0},                       // mem
        },
    },
    {                                  // vinfo[1]
        {                              // rsc
            CFG_RSCTBL_DEV_NAME,       // name
            DEV_BUS_NAME,              // bus_name
            NULL,                      // dev
            NULL,                      // io
            {0},                       // mem
        },
        {                              // ctl
            CFG_VRING_CTL_NAME1,       // name
            DEV_BUS_NAME,              // bus_name
            NULL,                      // dev
            NULL,                      // io
            {0},                       // mem
        },
        {                              // shm
            CFG_VRING_SHM_NAME1,       // name
            DEV_BUS_NAME,              // bus_name
            NULL,                      // dev
            NULL,                      // io
            {0},                       // mem
        },
    },
};

/* processor operations at RZ/V2. It defines
 * notification operation and remote processor managementi operations. */
extern struct remoteproc_ops rzv2_proc_ops;

/* RPMsg virtio shared buffer pool (one per resource table) */
static struct rpmsg_virtio_shm_pool shpool[CFG_RPMSG_SVCNO];

static void start_ipi_task(void * platform);

static struct remoteproc * platform_create_proc (int proc_index, int rsc_index)
{
    void                   * rsc_table;
    unsigned int             rsc_size;
    int                      ret;
    struct remoteproc      * rproc_inst;
    struct remoteproc_priv * rproc_priv;

    /* Allocate and initialize remoteproc_priv instance */
    rproc_priv = metal_allocate_memory(sizeof(struct remoteproc_priv));
    if (!rproc_priv)
    {
        return NULL;
    }

    memset(rproc_priv, 0, sizeof(*rproc_priv));
    rproc_priv->notify_id = (unsigned int) proc_index;
    rproc_priv->rsc_index = (unsigned int)rsc_index;
    rproc_priv->vr_info   = &vrinfo[rsc_index];

    /* Allocate remoteproc instance */
    rproc_inst = metal_allocate_memory(sizeof(struct remoteproc));
    if (!rproc_inst)
    {
        goto err1;
    }

    memset(rproc_inst, 0, sizeof(*rproc_inst));

    /* remoteproc initialization */
    if (!remoteproc_init(rproc_inst, &rzv2_proc_ops, rproc_priv))
    {
        goto err2;
    }

    /*
     * Mmap shared memories
     * Or shall we constraint that they will be set as carved out
     * in the resource table?
     */
    rsc_table          = get_resource_table(rsc_index, &rsc_size);
    rproc_inst->rsc_io = rproc_priv->vr_info->rsc.io;

    /* Parse resource table to remoteproc */
    ret = remoteproc_set_rsc_table(rproc_inst, rsc_table, rsc_size);
    if (ret)
    {
        LPRINTF("Failed to initialize remoteproc\n");
        goto err2;
    }

    LPRINTF("Initialize remoteproc successfully.\n");

    return rproc_inst;
err2:
    (void) remoteproc_remove(rproc_inst);
    metal_free_memory(rproc_inst);
err1:
    metal_free_memory(rproc_priv);

    return NULL;
}

struct  rpmsg_device * platform_create_rpmsg_vdev (void           * platform,
                                                   unsigned int     vdev_index,
                                                   unsigned int     role,
                                                   void (         * rst_cb)(struct virtio_device * vdev),
                                                   rpmsg_ns_bind_cb ns_bind_cb)
{
    struct remoteproc          * rproc = platform;
    struct remoteproc_priv     * prproc;
    struct rpmsg_virtio_device * rpmsg_vdev;
    struct virtio_device       * vdev;
    struct metal_io_region     * shbuf_io;
    metal_phys_addr_t            pa;
    int ret;

    prproc = rproc->priv;

    rpmsg_vdev = metal_allocate_memory(sizeof(*rpmsg_vdev));
    if (!rpmsg_vdev)
    {
        return NULL;
    }

    memset(rpmsg_vdev, 0, sizeof(*rpmsg_vdev));

    LPRINTF("creating remoteproc virtio\n");
    vdev = remoteproc_create_virtio(rproc, (int) vdev_index, role, rst_cb);
    if (!vdev)
    {
        LPRINTF("failed remoteproc_create_virtio\n");
        goto err;
    }

    pa       = metal_io_phys(prproc->vr_info->shm.io, 0x0U);
    shbuf_io = remoteproc_get_io_with_pa(rproc, pa);
    if (!shbuf_io)
    {
        LPRINTF("failed remoteproc_get_io_with_pa\n");
        goto err;
    }

#if CONFIG_OPENAMP_RESET_EPOCH_ACK
    /* B2 — service the reset_epoch handshake BEFORE the blocking wait inside
     * rpmsg_init_vdev (rpmsg_virtio_wait_remote_ready spins until DRIVER_OK).
     *
     * The CA55 barrier clears virtio status and WAITS for our ack BEFORE it sets
     * DRIVER_OK. If we just block in wait_remote_ready we deadlock: CA55 waits for an
     * ack we never write (the old ack path lived only in HilBridge's Phase-2 reconnect
     * block, unreachable while Phase-1 init() blocks here). Decouple it: ack on the wait
     * path. At this point our old virtqueue is already released (reconnect) or was never
     * created (cold boot) — no live vq — so acking here is safe.
     *
     * Break only on (DRIVER_OK && reset_epoch == cr8_reset_ack_epoch) so we never latch
     * a STALE DRIVER_OK while a fresh epoch barrier is mid-flight (ack still pending).
     * Ack ONLY when status==0: acking while a stale DRIVER_OK is visible races the CA55
     * barrier (it writes epoch BEFORE clearing status) — see W2 plan. */
    {
        struct remote_resource_table *rt =
            (struct remote_resource_table *) rproc->rsc_table;
        if (rt)
        {
            for (;;)
            {
                __atomic_thread_fence(__ATOMIC_SEQ_CST);
                uint8_t  st = *(volatile uint8_t  *) &rt->rpmsg_vdev.status;
                uint32_t ep = *(volatile uint32_t *) &rt->reset_epoch;
                uint32_t ak = *(volatile uint32_t *) &rt->cr8_reset_ack_epoch;

                if ((st & VIRTIO_CONFIG_STATUS_DRIVER_OK) && (ep == ak))
                {
                    printf("[B2] CR8 observed DRIVER_OK (epoch=ack=%u) — proceeding\n",
                            (unsigned) ep);
                    break;
                }
                if (st == 0u && ep != ak)
                {
                    *(volatile uint32_t *) &rt->cr8_reset_ack_epoch = ep;
                    __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    printf("[B2] CR8 acked reset_epoch=%u (status=0)\n", (unsigned) ep);
                }
                metal_sleep_usec(1000);
            }
        }
    }
#endif /* CONFIG_OPENAMP_RESET_EPOCH_ACK */

    LPRINTF("initializing rpmsg vdev\n");

    /* RPMsg virtio slave can set shared buffers pool argument to NULL */
    ret = rpmsg_init_vdev(rpmsg_vdev, vdev, ns_bind_cb, shbuf_io,
                          &shpool[prproc->rsc_index]);
    if (ret)
    {
        LPRINTF("failed rpmsg_init_vdev\n");
        goto err;
    }

    start_ipi_task(rproc);

    return rpmsg_virtio_get_rpmsg_device(rpmsg_vdev);
err:
    remoteproc_remove_virtio(rproc, vdev);
    metal_free_memory(rpmsg_vdev);

    return NULL;
}

int platform_poll (void * priv)
{
    struct remoteproc * rproc = priv;

    if (rproc != NULL)
    {
        /* Drive notifications manually when no IRQ kick arrives */
        remoteproc_get_notification(rproc, RSC_NOTIFY_ID_ANY);
    }

    /* Yield to other FreeRTOS tasks so ControlTask is not starved while
     * rpmsg_virtio_wait_remote_ready() polls for CA55 to become ready. */
    taskYIELD();

    return 0;
}

int platform_init (unsigned long proc_id, unsigned long rsc_id, void ** platform)
{
    struct remoteproc * rproc;

    if (!platform)
    {
        LPRINTF("Failed to initialize platform," "NULL pointer to store platform data.\n");

        return -EINVAL;
    }

    if ((proc_id >= RSC_MAX_NUM) || (rsc_id >= RSC_MAX_NUM))
    {
        LPRINTF("Invalid rproc number specified.\n");

        return -EINVAL;
    }

    rproc = platform_create_proc((int) proc_id, (int) rsc_id);
    if (!rproc)
    {
        LPRINTF("Failed to create remoteproc device.\n");

        return -EINVAL;
    }

    *platform = rproc;

    return 0;
}

void platform_release_rpmsg_vdev (void * platform, struct rpmsg_device * rpdev)
{
    /* Need to free memory regions already allocated but not used anymore? */
    struct remoteproc          * rproc = platform;
    struct rpmsg_virtio_device * rpmsg_vdev;
    struct remoteproc_priv     * prproc;
    SemaphoreHandle_t semid;

    if (!rproc || !rpdev)
    {
        LPRINTF("platform_release_rpmsg_vdev: NULL rproc or rpdev, skipping\n");
        return;
    }

    prproc = rproc->priv;

    /* Cleanup IPI task and semaphore so they can be re-created on next
     * platform_create_rpmsg_vdev() call (start_ipi_task). */
    if (ipi_tsk_id[prproc->notify_id] != NULL)
    {
        vTaskDelete(ipi_tsk_id[prproc->notify_id]);
        ipi_tsk_id[prproc->notify_id] = NULL;
    }
    semid = ipi.ipi_sem_id[prproc->notify_id];
    ipi.ipi_sem_id[prproc->notify_id] = NULL;
    if (semid != NULL)
    {
        vSemaphoreDelete(semid);
    }

    rpmsg_vdev = metal_container_of(rpdev, struct rpmsg_virtio_device, rdev);
    rpmsg_deinit_vdev(rpmsg_vdev);
    remoteproc_remove_virtio(rproc, rpmsg_vdev->vdev);
    metal_free_memory(rpmsg_vdev);

    /*
     * NOTE: The remoteproc (rproc) handle and rsc_table are kept alive so
     * that platform_create_rpmsg_vdev() can be called again on the same
     * handle.  platform_cleanup() is the only function that fully destroys
     * the rproc.
     */
}

/**
 * platform_get_virtio_status - read virtio status from resource table
 *
 * Returns the current virtio device status byte.  Useful for detecting
 * when the remote peer (CA55) has reset (status goes to 0).
 *
 * @platform: pointer to the platform (remoteproc)
 * @return: virtio status value (0 = peer disconnected/not ready)
 */
uint8_t platform_get_virtio_status (void * platform)
{
    struct remoteproc * rproc = platform;

    if (!rproc || !rproc->rsc_table)
    {
        return 0;
    }

    struct remote_resource_table * rt =
        (struct remote_resource_table *) rproc->rsc_table;

    return rt->rpmsg_vdev.status;
}

void platform_cleanup (void * platform)
{
    struct remoteproc      * rproc = platform;
    struct remoteproc_priv * prproc;
    struct metal_device    * dev;

    if (rproc)
    {
        prproc = rproc->priv;
        if (rproc->priv)
        {
            /* Release allocated resource */
            /* Shared memory devices */
            metal_list_del(&(prproc->vr_info->ctl.mem.node));
            dev = prproc->vr_info->ctl.dev;
            if (dev)
            {
                metal_device_close(dev);
            }

            metal_list_del(&(prproc->vr_info->shm.mem.node));
            dev = prproc->vr_info->shm.dev;
            if (dev)
            {
                metal_device_close(dev);
            }

            /* Resource table device */
            metal_list_del(&(prproc->vr_info->rsc.mem.node));
            dev = prproc->vr_info->rsc.dev;
            if (dev)
            {
                metal_device_close(dev);
            }

            /* Release the private area */
            metal_free_memory(rproc->priv);
        }

        (void) remoteproc_remove(rproc);
        metal_free_memory(rproc);
    }
}

static void IpiTaskId(void * exinf);

static void IpiTaskId (void * exinf)
{
    struct remoteproc      * rproc  = exinf;
    struct remoteproc_priv * prproc = rproc->priv;
    int ret;

    while (1)
    {
        xSemaphoreTake(ipi.ipi_sem_id[prproc->notify_id], -1);

        /* Ignore a incoming interrupt if the virtio layer of a target remoteproc is not yet initialized */
        if (metal_list_is_empty(&rproc->vdevs))
        {
            continue;
        }

        ret = remoteproc_get_notification(rproc, RSC_NOTIFY_ID_ANY);
        if (ret)
        {
            LPRINTF("remoteproc_get_notification() failed with %d", ret);
        }
    }
}

static void start_ipi_task (void * platform)
{
    struct remoteproc      * rproc  = platform;
    struct remoteproc_priv * prproc = rproc->priv;

    ipi.ipi_sem_id[prproc->notify_id] = xSemaphoreCreateCounting(1, 0);

    BaseType_t xReturned;
    xReturned =
        xTaskCreate(IpiTaskId,
                    "metal_ipi_task",
                    0x400U,
                    platform,
                    (tskIDLE_PRIORITY + 4),
                    &ipi_tsk_id[prproc->notify_id]);

    if (xReturned != pdPASS)
    {
        LPRINTF("Failed to register an interrupt service routine.\n");
    }
}
