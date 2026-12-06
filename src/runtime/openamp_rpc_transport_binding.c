/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/*
 * Drone strong binding for the RPC transport hook seam (openamp_rpc_transport.h).
 *
 * Binds the generic RPC client to this product's OpenAMP integration:
 * rpmsg_ept (RPMsg channel 0) and the global transport lock, both owned by
 * src/runtime/main_task_entry.c.  The remoteproc poll walk moved here
 * verbatim from openamp_rpc_client.c (RPC move PR-B) — it assumes the
 * rpmsg-virtio-over-remoteproc topology and is product integration, not
 * generic client logic.
 */

#include "openamp_rpc_transport.h"

#include "openamp/open_amp.h"
#include "openamp/rpmsg.h"
#include "openamp/remoteproc.h"
#include "openamp/remoteproc_virtio.h"
#include <metal/utilities.h>

#include <stddef.h>

extern struct rpmsg_endpoint rpmsg_ept;

// Global OpenAMP transport lock to serialize RPC and UXRCE-DDS operations
extern void px4_openamp_transport_lock(void);
extern void px4_openamp_transport_unlock(void);

struct rpmsg_endpoint *cr8_rpc_transport_ept(void)
{
    return &rpmsg_ept;
}

void cr8_rpc_transport_lock(void)
{
    px4_openamp_transport_lock();
}

void cr8_rpc_transport_unlock(void)
{
    px4_openamp_transport_unlock();
}

bool cr8_rpc_transport_ready(void)
{
    if (rpmsg_ept.rdev == NULL) {
        return false;
    }

    if (rpmsg_ept.dest_addr == RPMSG_ADDR_ANY) {
        return false;
    }

    return is_rpmsg_ept_ready(&rpmsg_ept) != 0;
}

/* Poll rpmsg/remoteproc notifications when IRQ kicks may be missing. */
void cr8_rpc_transport_poll(void)
{
    struct rpmsg_device *rdev = rpmsg_ept.rdev;

    if (!rdev) {
        return;
    }

    /* rpmsg_device is the first member of rpmsg_virtio_device */
    struct rpmsg_virtio_device *rvdev = metal_container_of(rdev, struct rpmsg_virtio_device, rdev);
    if (!rvdev || rvdev->vdev == NULL) {
        return;
    }

    /* virtio_device is embedded in remoteproc_virtio */
    struct remoteproc_virtio *rpvdev = metal_container_of(rvdev->vdev, struct remoteproc_virtio, vdev);
    if (!rpvdev || rpvdev->priv == NULL) {
        return;
    }

    remoteproc_get_notification((struct remoteproc *)rpvdev->priv, RSC_NOTIFY_ID_ANY);
}
