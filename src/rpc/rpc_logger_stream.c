/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file rpc_logger_stream.c
 * @brief PX4 .ulg logger fast-path (latch/SHM/acked-ctrl) — split from remote_storage_rpc.c (PR A)
 */

#include "openamp_rpc_client.h"
#include "openamp_rpc.h"
#include "rzv_sdram_layout.h"
#include "remote_storage_rpc_async.h"

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#include <time.h>

#include "rpc_logger_stream.h"

// Logger stream channel: fire-and-forget RPMsg writes bypassing RPC round-trip overhead
#include "openamp/rpmsg.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

// rpmsg_ept_logger is created by main_task_entry.c (optional - dest_addr=RPMSG_ADDR_ANY if CA55 not connected)
extern struct rpmsg_endpoint rpmsg_ept_logger;

// Transport lock shared with UXRCE-DDS (protects virtio device access)
extern void px4_openamp_transport_lock(void);
extern void px4_openamp_transport_unlock(void);

// Logger stream wire + SHM ABI — canonical shared header (L1 de-dup; the CA55 agent
// includes the SAME file). Do NOT redefine the protocol types/constants here.
#include "../renesas-robotics-platform/shared/logger/rpmsg_logger_stream_abi.h"

// Logger fd table (option-B D2.1: the TRANSPORT IS LATCHED AT OPEN TIME).
// An fd registered while the stream is ready uses the STREAM for its whole life;
// an fd registered while it is not stays on RPC for its whole life. No mid-session
// switching in either direction — the old deliberate RPC->stream upgrade raced the
// close/flush ordering.
#define LOG_STREAM_MAX_FDS  4
struct logger_fd_entry {
    int  fd;          /* -1 = free slot */
    bool use_stream;  /* latched at registration */
};
static struct logger_fd_entry s_logger_fds[LOG_STREAM_MAX_FDS];
static int s_logger_fd_count = 0;

/* Ack rendezvous for the FLUSH/FSYNC handshakes (D2.2/D2.4). PX4 logger I/O is
 * serialized on its writer task, but the mutex makes that a non-assumption. */
#define LOG_STREAM_ACK_TIMEOUT_MS  500u
#define LOG_STREAM_ACK_ATTEMPTS    2
static SemaphoreHandle_t s_logger_ack_sem;
static StaticSemaphore_t s_logger_ack_sem_buf;
static SemaphoreHandle_t s_logger_ack_mutex;
static StaticSemaphore_t s_logger_ack_mutex_buf;
static volatile uint8_t  s_logger_ack_pending_type = 0;
static volatile int32_t  s_logger_ack_pending_fd = -1;

static void logger_fd_table_init(void)
{
    for (int i = 0; i < LOG_STREAM_MAX_FDS; i++) {
        s_logger_fds[i].fd = -1;
        s_logger_fds[i].use_stream = false;
    }
}

// Call once at startup - FreeRTOS static init is fine since we run before PX4 logger
__attribute__((constructor)) static void logger_fd_table_ctor(void)
{
    logger_fd_table_init();
    s_logger_ack_sem   = xSemaphoreCreateBinaryStatic(&s_logger_ack_sem_buf);
    s_logger_ack_mutex = xSemaphoreCreateMutexStatic(&s_logger_ack_mutex_buf);
}

static struct logger_fd_entry *logger_fd_lookup(int fd)
{
    for (int i = 0; i < LOG_STREAM_MAX_FDS; i++) {
        if (s_logger_fds[i].fd == fd) { return &s_logger_fds[i]; }
    }
    return NULL;
}

bool is_logger_fd(int fd)
{
    return logger_fd_lookup(fd) != NULL;
}

bool logger_open_intends_write(int flags)
{
    const int access_mode = flags & O_ACCMODE;

    if (access_mode == O_WRONLY || access_mode == O_RDWR) {
        return true;
    }

    return (flags & (O_CREAT | O_TRUNC | O_APPEND)) != 0;
}

// Check if logger stream endpoint is connected (CA55 bound its side)
bool logger_stream_ready(void)
{
    return (rpmsg_ept_logger.rdev != NULL) &&
           (rpmsg_ept_logger.dest_addr != RPMSG_ADDR_ANY);
}

void logger_fd_register(int fd)
{
    if (is_logger_fd(fd)) {
        return;
    }

    for (int i = 0; i < LOG_STREAM_MAX_FDS; i++) {
        if (s_logger_fds[i].fd == -1) {
            s_logger_fds[i].fd = fd;
            /* D2.1: latch the transport NOW, for the lifetime of this fd. */
            s_logger_fds[i].use_stream = logger_stream_ready();
            s_logger_fd_count++;
            fprintf(stderr, "[RPC][LOGGER] fd=%d latched to %s\n", fd,
                    s_logger_fds[i].use_stream ? "STREAM" : "RPC");
            return;
        }
    }
    // Table full - fall back to RPC for this fd
    fprintf(stderr, "[RPC][LOGGER] register skipped fd=%d table_full=%d\n", fd, LOG_STREAM_MAX_FDS);
}

void logger_fd_unregister(int fd)
{
    for (int i = 0; i < LOG_STREAM_MAX_FDS; i++) {
        if (s_logger_fds[i].fd == fd) {
            s_logger_fds[i].fd = -1;
            s_logger_fds[i].use_stream = false;
            if (s_logger_fd_count > 0) { s_logger_fd_count--; }
            return;
        }
    }
}

/* True only for an fd LATCHED to the stream. A latched-stream fd whose stream has
 * died (agent restart) must FAIL VISIBLY (-EIO) at the call sites — never silently
 * fall back to RPC mid-fd. */
bool logger_fd_latched_stream(int fd)
{
    struct logger_fd_entry *e = logger_fd_lookup(fd);
    return (e != NULL) && e->use_stream;
}

static volatile struct logger_shm_region *g_log_shm = (volatile struct logger_shm_region *)RZV_SDRAM_LOGGER_SHM_ADDR;

/* D3: the logger SHM windows are Shareable normal NON-CACHEABLE on CR8 (MPU
 * regions 11/12 override region 10) — no dcache maintenance, only ordering.
 * Publish order: data stores -> DSB -> head store -> DSB -> KICK; consume order:
 * DMB after reading the CA55-written tail before reusing freed ring space.
 * DSB SY / DMB SY: the observer (CA55) sits across the DDR interconnect, outside
 * the R8's inner-shareable domain (same domain the old dcache helpers used). */
static inline void logger_shm_dsb(void) { __asm__ volatile("dsb" ::: "memory"); }
static inline void logger_shm_dmb(void) { __asm__ volatile("dmb" ::: "memory"); }

// Assign an SHM stream out of the pool for the given fd
static volatile struct logger_shm_ctrl *get_shm_stream(int fd) {
    for (int i = 0; i < (int)RZV_SDRAM_LOGGER_STREAM_COUNT; i++) {
        if (g_log_shm->streams[i].magic == LOG_SHM_MAGIC && g_log_shm->streams[i].active_fd == fd) {
            return &g_log_shm->streams[i];
        }
    }
    // Allocate new (D2.3: active_fd is single-writer = CR8; CA55 never writes it)
    for (int i = 0; i < (int)RZV_SDRAM_LOGGER_STREAM_COUNT; i++) {
        if (g_log_shm->streams[i].magic != LOG_SHM_MAGIC || g_log_shm->streams[i].active_fd < 0) {
            volatile struct logger_shm_ctrl *ctrl = &g_log_shm->streams[i];
            ctrl->buffer_size = RZV_SDRAM_LOGGER_BUF_SIZE;
            ctrl->head = 0;
            ctrl->tail = 0;
            ctrl->dropped_bytes = 0;
            ctrl->active_fd = fd;
            logger_shm_dsb();           /* fields visible before magic publishes */
            ctrl->magic = LOG_SHM_MAGIC;
            logger_shm_dsb();
            return ctrl;
        }
    }
    return NULL;
}

/* D2.3/D4: CR8 owns the stream lifecycle — release after the acked flush (or its
 * timeout), and wholesale reset on transport teardown. */
void rzv_logger_stream_release(int ca55_fd)
{
    for (int i = 0; i < (int)RZV_SDRAM_LOGGER_STREAM_COUNT; i++) {
        volatile struct logger_shm_ctrl *ctrl = &g_log_shm->streams[i];
        if (ctrl->magic == LOG_SHM_MAGIC && ctrl->active_fd == ca55_fd) {
            ctrl->active_fd = -1;
            logger_shm_dsb();
        }
    }
}

/* D4: called from cleanup_openamp_transport() (CR8 reconnect path). Every CA55 fd
 * number dies with the agent process — a latch or an SHM active_fd surviving the
 * reconnect could route an UNRELATED new fd onto the stream or make the new agent
 * drain into an arbitrary fd (H3). */
void rzv_logger_stream_reset(void)
{
    logger_fd_table_init();
    s_logger_fd_count = 0;
    s_logger_ack_pending_type = 0;
    s_logger_ack_pending_fd = -1;
    for (int i = 0; i < (int)RZV_SDRAM_LOGGER_STREAM_COUNT; i++) {
        volatile struct logger_shm_ctrl *ctrl = &g_log_shm->streams[i];
        ctrl->magic = 0;
        ctrl->active_fd = -1;
        ctrl->head = 0;
        ctrl->tail = 0;
    }
    logger_shm_dsb();
    fprintf(stderr, "[RPC][LOGGER] stream state reset (transport teardown)\n");
}

/* Called from the logger ept RX callback (task context: OpenAMP poll task) when a
 * FLUSH_ACK/FSYNC_ACK arrives. Wakes the single pending waiter if it matches. */
void rzv_logger_stream_ack_deliver(uint8_t msg_type, int32_t ca55_fd)
{
    if ((msg_type == LOG_STREAM_MSG_FLUSH_ACK || msg_type == LOG_STREAM_MSG_FSYNC_ACK) &&
        s_logger_ack_pending_type == msg_type && s_logger_ack_pending_fd == ca55_fd) {
        xSemaphoreGive(s_logger_ack_sem);
    }
}

/* Send req and wait (bounded) for the matching ack: 0 = acked, -ETIMEDOUT = no ack
 * after LOG_STREAM_ACK_ATTEMPTS x LOG_STREAM_ACK_TIMEOUT_MS. Never unbounded. */
int logger_stream_request_ack(uint8_t req_type, uint8_t ack_type, int ca55_fd)
{
    int rc = -ETIMEDOUT;
    struct log_stream_hdr hdr = {
        .msg_type = req_type,
        .reserved = 0,
        .data_len = 0,
        .ca55_fd  = ca55_fd,
    };

    xSemaphoreTake(s_logger_ack_mutex, portMAX_DELAY);
    (void)xSemaphoreTake(s_logger_ack_sem, 0);   /* drain any stale give */
    s_logger_ack_pending_fd = ca55_fd;
    s_logger_ack_pending_type = ack_type;

    for (int attempt = 0; attempt < LOG_STREAM_ACK_ATTEMPTS; attempt++) {
        px4_openamp_transport_lock();
        rpmsg_trysend(&rpmsg_ept_logger, &hdr, sizeof(hdr));
        px4_openamp_transport_unlock();

        if (xSemaphoreTake(s_logger_ack_sem, pdMS_TO_TICKS(LOG_STREAM_ACK_TIMEOUT_MS)) == pdTRUE) {
            rc = 0;
            break;
        }
    }

    s_logger_ack_pending_type = 0;
    s_logger_ack_pending_fd = -1;
    xSemaphoreGive(s_logger_ack_mutex);

    if (rc != 0) {
        fprintf(stderr, "[LOGSTREAM] %s-ack timeout fd=%d\n",
                (req_type == LOG_STREAM_MSG_FSYNC) ? "fsync" : "flush", ca55_fd);
    }
    return rc;
}

/* D2.5 backpressure: the ring-full path NEVER returns a
 * negative value — LogWriterFile treats written<0 as a fatal backend error and
 * would kill the log session. Short positive writes / 0 leave unread bytes in the
 * PX4 writer ring; sustained overload fills it and the PRODUCER records dropouts
 * (ULog 'O' records) — controlled, visible, session stays alive. The bounded
 * tail-poll below is also the pacing for the writer thread's re-attempts. */
#define LOG_STREAM_FULL_WAIT_MS   20u
#define LOG_STREAM_FULL_POLL_MS   1u

ssize_t rzv_logger_stream_write(int ca55_fd, const void *buffer, size_t buflen)
{
    volatile struct logger_shm_ctrl *ctrl = get_shm_stream(ca55_fd);
    if (!ctrl) return 0; // No streams available

    uint32_t size = ctrl->buffer_size;
    uint32_t head = ctrl->head;
    uint32_t tail = ctrl->tail;

    uint32_t free_space = (tail > head) ? (tail - head - 1) : (size - head + tail - 1);

    if (free_space == 0) {
        /* Bounded wait for drain progress; zero progress -> visible 0-return. */
        for (uint32_t waited = 0; waited < LOG_STREAM_FULL_WAIT_MS && free_space == 0;
             waited += LOG_STREAM_FULL_POLL_MS) {
            vTaskDelay(pdMS_TO_TICKS(LOG_STREAM_FULL_POLL_MS));
            tail = ctrl->tail;
            free_space = (tail > head) ? (tail - head - 1) : (size - head + tail - 1);
        }
        if (free_space == 0) {
            /* Diagnostic only — the bytes are NOT lost (they stay in the PX4 ring);
             * counts the backpressured bytes of this zero-progress attempt. */
            ctrl->dropped_bytes += (uint32_t)buflen;
            return 0;
        }
    }

    /* DMB: order the tail read above against the data stores below (we are about
     * to overwrite ring space the consumer just freed). */
    logger_shm_dmb();

    uint32_t chunk = (buflen < free_space) ? (uint32_t)buflen : free_space;
    const uint8_t *src = (const uint8_t *)buffer;
    uint32_t until_end = size - head;

    if (chunk <= until_end) {
        memcpy((void *)&ctrl->data[head], src, chunk);
    } else {
        memcpy((void *)&ctrl->data[head], src, until_end);
        memcpy((void *)&ctrl->data[0], src + until_end, chunk - until_end);
    }

    /* Publish order: data -> DSB -> head -> DSB (-> KICK below). */
    logger_shm_dsb();
    ctrl->head = (head + chunk) % size;
    logger_shm_dsb();

    static uint32_t last_kick_head[RZV_SDRAM_LOGGER_STREAM_COUNT] = {0};
    int idx = ctrl - &g_log_shm->streams[0];
    uint32_t diff = (ctrl->head >= last_kick_head[idx]) ? (ctrl->head - last_kick_head[idx]) : (size - last_kick_head[idx] + ctrl->head);
    
    if (diff >= 16384) {
        struct log_stream_hdr hdr = {
            .msg_type = LOG_STREAM_MSG_KICK,
            .reserved = 0,
            .data_len = 0,
            .ca55_fd  = ca55_fd,
        };
        px4_openamp_transport_lock();
        rpmsg_trysend(&rpmsg_ept_logger, &hdr, sizeof(hdr));
        px4_openamp_transport_unlock();
        last_kick_head[idx] = ctrl->head;
    }

    return (ssize_t)chunk;   /* short write when the ring had less room (>= 1) */
}

/* D2.2: ACKNOWLEDGED flush — the agent drains the stream for this fd, fdatasyncs,
 * and replies FLUSH_ACK; only then may FS_CLOSE proceed. Returns 0 on ack,
 * -ETIMEDOUT after the bounded wait (the caller surfaces -EIO to PX4: "file tail
 * suspect" is VISIBLE, never silent). CR8 releases the stream either way (D2.3). */
int rzv_logger_stream_flush_acked(int ca55_fd)
{
    int rc = logger_stream_request_ack(LOG_STREAM_MSG_FLUSH, LOG_STREAM_MSG_FLUSH_ACK, ca55_fd);
    rzv_logger_stream_release(ca55_fd);
    return rc;
}

