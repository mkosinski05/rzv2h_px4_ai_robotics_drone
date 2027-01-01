/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file syscalls.c
 * @brief Newlib system-call stubs for FreeRTOS / CR8 targets.
 *
 * Common heap functions are always compiled.
 * PX4-specific IO routing (UART fd mux, RPC-backed file I/O) is compiled only
 * when CONFIG_PX4_ENABLED is set (derived from __PX4_FREERTOS via
 * rzv2h_platform_config.h, or set directly by the project build system).
 * WL builds get minimal SEGGER RTT stubs for stdout/stderr.
 */

#include "rzv2h_platform_config.h"
#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>
#include <reent.h>
#include <stdbool.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include <limits.h>

#ifndef errno
extern int errno;
#endif

#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT.h"

/* Optional auxiliary console sink for stdout/stderr (fd 1/2), product-neutral.
 * A product board layer may provide a strong definition (e.g. the drone's
 * rzv_debug_console.c mirrors the stream to a physical debug UART → host TTY).
 * Weak: when no product provides it the reference resolves to NULL → no-op. */
void rzv_console_aux_write(const char *buf, size_t len) __attribute__((weak));

/* limits for the aux console (see _write). The sink is a polled
 * busy-wait UART (~87 us/byte @115200 ≈ 11.5 KB/s hard ceiling), so the rate is
 * kept well under that: ~1000 B/s sustained (~12 log lines/s, human-readable)
 * bounds worst-case console CPU to ~9%; a 2600 B burst budget lets a short
 * multi-line message through intact before throttling kicks in. */
#define RZV_CONSOLE_BYTES_PER_SEC     1000u
#define RZV_CONSOLE_BUCKET_MAX_BYTES  2600u

/* -----------------------------------------------------------------------
 * PX4-specific headers and declarations
 * ----------------------------------------------------------------------- */
#if defined(CONFIG_PX4_ENABLED)

void mavlink_shell_stdout_hook(const char *buffer, size_t len) __attribute__((weak));
bool mavlink_shell_stdout_active(void) __attribute__((weak));

/* UART bridge — provided by FreeRTOS/FSP layer */
int  uart_open_channel(uint8_t channel, uint32_t baudrate, bool mode_8N1);
int  uart_set_baudrate_channel(uint8_t channel, uint32_t baudrate);
int  uart_close_channel(uint8_t channel);
void uart_set_rc_serial_mode(bool use_8n1);
int  uart_set_serial_mode_channel(uint8_t channel, bool mode_8n1);

#include "rzv_fsp/uart_channel_map.h"
#include "rzv_fsp/uart_transport.h"

#include <fcntl.h>
#include <stdio.h>   /* SEEK_END, SEEK_SET, SEEK_CUR */
#include "services/embedded_metadata.h"

/* RPC-backed file I/O — routes through OpenAMP to CA55 */
extern int     px4_open(const char *path, int flags, ...);
extern int     px4_close(int fd);
extern ssize_t px4_read(int fd, void *buf, size_t count);
extern ssize_t px4_write(int fd, const void *buf, size_t count);
extern off_t   px4_lseek(int fd, off_t offset, int whence);
extern int     rzv_remote_fs_rename_impl(const char *old_path, const char *new_path);
extern int     rzv_remote_fs_stat_impl(const char *path, int32_t *out_mode, int64_t *out_size, int64_t *out_mtime);

#define UART_FD_BASE            200
#define UART_MAX_CHANNELS       4
#define UART_SUPPORTED_CHANNELS 4

/* Remote fds [4000, 4064) — must match kRemoteFdBase in remote_storage.cpp */
#define REMOTE_FD_BASE 4000
static inline bool is_px4_file_fd(int fd)
{
    return ((fd >= 3) && (fd < UART_FD_BASE)) || (fd >= REMOTE_FD_BASE);
}

typedef struct {
    int      fd;
    uint16_t refcount;
    bool     mode_8n1;
    uint32_t baudrate;
} uart_channel_state_t;

static uart_channel_state_t s_uart_channels[UART_MAX_CHANNELS] = {
    { -1, 0, true, 0 }, { -1, 0, true, 0 }, { -1, 0, true, 0 }, { -1, 0, true, 0 }
};

static inline bool uart_fd_is_valid(int fd)
{
    int channel = fd - UART_FD_BASE;
    if (channel < 0 || channel >= UART_MAX_CHANNELS) { return false; }
    return (s_uart_channels[channel].refcount > 0);
}

static inline int uart_fd_to_channel(int fd) { return fd - UART_FD_BASE; }

static inline bool uart_channel_supported(uint8_t channel)
{
    return channel < UART_SUPPORTED_CHANNELS;
}

static int uart_path_to_channel(const char *name, bool *mode_8n1, uint32_t *default_baud)
{
    if (!name) { return -1; }
    const uart_channel_info_t *info = uart_channel_get_info_by_device(name);
    if (info == NULL) { return -1; }
    if (!uart_channel_supported(info->channel)) { return -1; }
    if (mode_8n1)     { *mode_8n1 = info->mode_8n1; }
    if (default_baud) { *default_baud = info->default_baud; }
    return (int)info->channel;
}

#endif /* CONFIG_PX4_ENABLED */

/* -----------------------------------------------------------------------
 * Optional debug log sink (non-PX4 builds).
 * Weak so that targets without DebugLogTask link without error.
 * ----------------------------------------------------------------------- */
#if !defined(CONFIG_PX4_ENABLED)
extern void DebugLog_write(const char *buf, unsigned int len) __attribute__((weak));
#endif

/* -----------------------------------------------------------------------
 * Debug macro (opt-in verbose logging)
 * ----------------------------------------------------------------------- */
#ifdef CONFIG_SYSCALL_DEBUG_VERBOSE
#define SYSCALL_DBG(fmt, ...) \
    SEGGER_RTT_printf(0, "[SYSCALL] " fmt "\r\n", ##__VA_ARGS__)
#else
#define SYSCALL_DBG(fmt, ...) do { (void)sizeof(fmt); } while (0)
#endif

/* -----------------------------------------------------------------------
 * Heap — common (use drone's more robust pvPortRealloc)
 * ----------------------------------------------------------------------- */
void  vPortFree(void *pv);
void *pvPortMalloc(size_t xWantedSize);
void *pvPortCalloc(size_t num, size_t xWantedSize);

#define heapBITS_PER_BYTE ((size_t)8)

typedef struct A_BLOCK_LINK {
    struct A_BLOCK_LINK *pxNextFreeBlock;
    size_t               xBlockSize;
} BlockLink_t;

static const size_t xHeapStructSize =
    (sizeof(BlockLink_t) + ((size_t)(portBYTE_ALIGNMENT - 1))) &
    ~((size_t)portBYTE_ALIGNMENT_MASK);
static size_t xBlockAllocatedBit =
    ((size_t)1) << ((sizeof(size_t) * heapBITS_PER_BYTE) - 1);

static bool prvHeapBlockIsValid(const BlockLink_t *pxLink, size_t *usable_size_out)
{
    if (pxLink == NULL) { return false; }
    const size_t raw_size   = pxLink->xBlockSize;
    if ((raw_size & xBlockAllocatedBit) == 0U) { return false; }
    const size_t block_size = raw_size & ~xBlockAllocatedBit;
    if (block_size <= xHeapStructSize) { return false; }
#if defined(configTOTAL_HEAP_SIZE)
    if (block_size > configTOTAL_HEAP_SIZE) { return false; }
#endif
    if (usable_size_out) { *usable_size_out = block_size - xHeapStructSize; }
    return true;
}

void *pvPortRealloc(void *pointer, size_t xWantedSize)
{
    void *result = NULL;
    vTaskSuspendAll();
    if (xWantedSize == 0) {
        vPortFree(pointer);
        (void)xTaskResumeAll();
        return NULL;
    }
    result = pvPortMalloc(xWantedSize);
    if ((result != NULL) && (pointer != NULL)) {
        size_t copy_bytes = 0U;
        bool   can_copy   = false;
        const uintptr_t pv = (uintptr_t)pointer;
        if (pv >= xHeapStructSize) {
            BlockLink_t *pxLink = (BlockLink_t *)(pv - xHeapStructSize);
            can_copy = prvHeapBlockIsValid(pxLink, &copy_bytes);
        }
        if (can_copy && copy_bytes > 0U) {
            if (xWantedSize < copy_bytes) { copy_bytes = xWantedSize; }
            memcpy(result, pointer, copy_bytes);
            vPortFree(pointer);
        }
    }
    (void)xTaskResumeAll();
    return result;
}

void *malloc(size_t xSize)  { return pvPortMalloc(xSize); }
void  free(void *pv)        { vPortFree(pv); }

void *calloc(size_t xNum, size_t xSize)
{
    if ((xNum != 0U) && (xSize > (SIZE_MAX / xNum))) { errno = ENOMEM; return NULL; }
    size_t total = xNum * xSize;
    if (total == 0U) { return NULL; }
    void *pv = pvPortMalloc(total);
    if (pv) { memset(pv, 0, total); return pv; }
    errno = ENOMEM;
    return NULL;
}

void *realloc(void *pv, size_t xSize)
{
    void *result = pvPortRealloc(pv, xSize);
    if ((result == NULL) && (xSize != 0U)) { errno = ENOMEM; }
    return result;
}

void *_malloc_r(struct _reent *r, size_t size)   { (void)r; return pvPortMalloc(size); }
void  _free_r(struct _reent *r, void *ptr)        { (void)r; vPortFree(ptr); }

void *_calloc_r(struct _reent *r, size_t num, size_t size)
{
    errno = 0;
    void *ptr = calloc(num, size);
    if ((ptr == NULL) && r) { r->_errno = errno; }
    return ptr;
}

void *_realloc_r(struct _reent *r, void *ptr, size_t size)
{
    errno = 0;
    void *result = realloc(ptr, size);
    if ((result == NULL) && (size != 0U) && r) { r->_errno = errno; }
    return result;
}

/* -----------------------------------------------------------------------
 * _write
 * ----------------------------------------------------------------------- */
int _write(int file, char *ptr, int len)
{
    if (!ptr || len < 0) { errno = EBADF; return -1; }

    if ((file == 1) || (file == 2)) {
        /* RTT is a best-effort mirror: with no J-Link attached its ring fills
         * once and every subsequent write returns 0. Returning that 0 (or a
         * short count) to newlib makes stdio keep the unwritten tail buffered
         * and re-flush it on EVERY later print — the aux UART below then
         * replays the same tail forever (console "storm" replaying the last
         * log line). The UART sink is the authoritative console; always
         * report the full length as written. */
        if (len > 0) {
            (void)SEGGER_RTT_Write(0, ptr, (unsigned)len);
        }

        /* Mirror stdout/stderr to an optional physical console (e.g. the drone
         * debug UART → /dev/ttyUSB0). Weak hook: no-op if no product provides it.
         *
         * rate-limit: the aux UART sink is a polled busy-wait
         * (~87 us/byte @115200). Under a log flood — e.g. a failing preflight
         * check (cold accel bias → "Accel N inconsistent") whose mavlink_log_*
         * expands to a per-cycle PX4_WARN — an unbounded console steals CR8 CPU
         * from the sensor/uxrce tasks, observed as an "SPI error storm" plus QGC
         * losing altitude. Cap the aux-console byte rate so debug logging can
         * never starve real-time work; overflow whole-lines are dropped here.
         * RTT (above) and the uORB mavlink_log topic still carry the full text
         * to a J-Link and to QGC. Bucket starts full so boot banners burst
         * through; only sustained floods are throttled. */
        if ((len > 0) && (rzv_console_aux_write != NULL)) {
            static uint32_t   s_console_tokens = RZV_CONSOLE_BUCKET_MAX_BYTES;
            static TickType_t s_console_last_tick = 0;
            bool emit = false;

            taskENTER_CRITICAL();
            {
                const TickType_t now = xTaskGetTickCount();          /* 1 tick = 1 ms */
                const uint32_t   dt_ms = (uint32_t)(now - s_console_last_tick);
                s_console_last_tick = now;

                uint32_t refill = (dt_ms >= 1000u)
                                  ? RZV_CONSOLE_BUCKET_MAX_BYTES
                                  : (dt_ms * RZV_CONSOLE_BYTES_PER_SEC) / 1000u;
                uint32_t tok = s_console_tokens + refill;
                if (tok > RZV_CONSOLE_BUCKET_MAX_BYTES) { tok = RZV_CONSOLE_BUCKET_MAX_BYTES; }

                if ((uint32_t)len <= tok) {
                    tok -= (uint32_t)len;
                    emit = true;
                }
                /* else: bucket exhausted — drop this whole write so the surviving
                 * console output stays coherent rather than truncated mid-line. */
                s_console_tokens = tok;
            }
            taskEXIT_CRITICAL();

            if (emit) {
                rzv_console_aux_write(ptr, (size_t)len);   /* slow path OUTSIDE the critical section */
            }
        }

#if defined(CONFIG_PX4_ENABLED)
        bool shell_forwarded = false;
        if ((len > 0) && (mavlink_shell_stdout_hook != NULL)) {
            bool shell_active = (mavlink_shell_stdout_active != NULL)
                                    ? mavlink_shell_stdout_active() : false;
            if (shell_active) {
                mavlink_shell_stdout_hook(ptr, (size_t)len);
                shell_forwarded = true;
            }
        }
        if (shell_forwarded) { return len; }
#else
        /* WL: also forward to DebugLogTask → shared SDRAM → CA55 (weak; may be NULL) */
        if (len > 0 && DebugLog_write) { DebugLog_write(ptr, (unsigned)len); }
#endif

        return len;
    }

#if defined(CONFIG_PX4_ENABLED)
    if (is_px4_file_fd(file)) {
        if (len <= 0) { errno = EINVAL; return -1; }
        /* POSIX boundary consistency (logger option-B G3): the px4 layer can return
         * negative-errno values; newlib callers expect -1 + errno. The logger's own
         * ::write path already converts (px4_rzv_remote_write) — this keeps the
         * newlib _write entry on the same convention. */
        int w_ret = (int)px4_write(file, ptr, (size_t)len);
        if (w_ret < 0) {
            if (w_ret < -1) { errno = -w_ret; w_ret = -1; }
            else if (errno == 0) { errno = EIO; }
        }
        return w_ret;
    }
    if (!uart_fd_is_valid(file)) { errno = EBADF; return -1; }
    int channel = uart_fd_to_channel(file);
    int ret = rzv_uart_transport_write_channel((uint8_t)channel, (const uint8_t *)ptr, (unsigned)len);
    if (ret < 0) { errno = EIO; return -1; }
    return ret;
#else
    errno = EBADF;
    return -1;
#endif
}

/* -----------------------------------------------------------------------
 * _read
 * ----------------------------------------------------------------------- */
int _read(int file, char *ptr, int len)
{
#if defined(CONFIG_PX4_ENABLED)
    if (is_px4_file_fd(file)) {
        if (!ptr || len <= 0) { errno = EINVAL; return -1; }
        /* Retry loop: RPMsg frames cap at ~496 bytes; wrap for caller transparency */
        int ret_total = 0;
        while (ret_total < len) {
            ssize_t ret = px4_read(file, ptr + ret_total, (size_t)(len - ret_total));
            if (ret < 0) { return (ret_total > 0) ? ret_total : -1; }
            if (ret == 0) { break; }
            ret_total += (int)ret;
        }
        return ret_total;
    }

    if (!uart_fd_is_valid(file) || !ptr || len <= 0) { errno = EBADF; return -1; }
    int channel = uart_fd_to_channel(file);
    if (!uart_channel_supported((uint8_t)channel)) { errno = EBADF; return -1; }
    int ret = rzv_uart_transport_read_with_policy((uint8_t)channel, (uint8_t *)ptr, len);

    if (channel == 0) {
        static unsigned warn_counter = 0U;
        if (ret <= 0 && warn_counter < 20U) {
            uint32_t rx = 0, overflow = 0, isr_writes = 0, app_reads = 0;
            uint32_t widx = 0, ridx = 0;
            rzv_uart_transport_get_extended_stats(0U, &rx, &overflow, &isr_writes, &app_reads);
            if (rzv_uart_transport_get_indices(0U, &widx, &ridx) != 0) { widx = ridx = 0; }
            SEGGER_RTT_printf(0,
                "[syscalls] _read ch0 len=%d ret=%d errno=%d "
                "rx=%u overflow=%u isr=%u app=%u widx=%u ridx=%u\r\n",
                len, ret, errno,
                (unsigned)rx, (unsigned)overflow,
                (unsigned)isr_writes, (unsigned)app_reads,
                (unsigned)widx, (unsigned)ridx);
            warn_counter++;
        } else if (ret > 0) {
            warn_counter = 0U;
        }
    }

    if (ret < 0) { errno = EIO; return -1; }
    return ret;
#else
    /* WL: stdin via SEGGER RTT */
    if (file == 0) { return (int)SEGGER_RTT_Read(0, ptr, (unsigned)len); }
    return 0;
#endif
}

/* -----------------------------------------------------------------------
 * _open
 * ----------------------------------------------------------------------- */
int _open(const char *name, int flags, int mode)
{
#if defined(CONFIG_PX4_ENABLED)
    (void)flags; (void)mode;
    SYSCALL_DBG("_open() path='%s' flags=0x%X mode=0x%X", name ? name : "(null)", flags, mode);

    bool mode_8n1 = true;
    uint32_t default_baud = 0;
    int channel = uart_path_to_channel(name, &mode_8n1, &default_baud);

    if (channel < 0) {
        int fd = px4_open(name, flags, (mode_t)mode);
        if (fd < 0) { SYSCALL_DBG("_open(): px4_open('%s') failed (errno=%d)", name ? name : "(null)", errno); }
        return fd;
    }

    if (!uart_channel_supported((uint8_t)channel)) { errno = ENODEV; return -1; }

    uart_channel_state_t *state = &s_uart_channels[channel];
    if (state->refcount > 0U) {
        if ((channel == 0) && (mode_8n1 != state->mode_8n1)) { uart_set_rc_serial_mode(mode_8n1); }
        if (mode_8n1 != state->mode_8n1) {
            (void)uart_set_serial_mode_channel((uint8_t)channel, mode_8n1);
            state->mode_8n1 = mode_8n1;
        }
        if ((default_baud != 0U) && (default_baud != state->baudrate)) {
            if (uart_set_baudrate_channel((uint8_t)channel, default_baud) == 0) {
                state->baudrate = default_baud;
            }
        }
        state->refcount++;
        return state->fd;
    }

    if (channel == 0) { uart_set_rc_serial_mode(mode_8n1); }
    if (uart_open_channel((uint8_t)channel, default_baud, mode_8n1) != 0) { errno = EIO; return -1; }

    state->fd       = UART_FD_BASE + channel;
    state->refcount = 1;
    state->mode_8n1 = mode_8n1;
    state->baudrate = default_baud;
    return state->fd;
#else
    (void)name; (void)flags; (void)mode;
    return -1;
#endif
}

/* -----------------------------------------------------------------------
 * _close
 * ----------------------------------------------------------------------- */
int _close(int file)
{
#if defined(CONFIG_PX4_ENABLED)
    if (is_px4_file_fd(file)) { return px4_close(file); }
    if (!uart_fd_is_valid(file)) { errno = EBADF; return -1; }
    int channel = uart_fd_to_channel(file);
    uart_channel_state_t *state = &s_uart_channels[channel];
    if (state->refcount > 0U) {
        state->refcount--;
        if (state->refcount == 0U) {
            (void)uart_close_channel((uint8_t)channel);
            state->fd = -1; state->baudrate = 0U; state->mode_8n1 = true;
        }
    }
    return 0;
#else
    (void)file;
    return 0;
#endif
}

/* -----------------------------------------------------------------------
 * _lseek
 * ----------------------------------------------------------------------- */
int _lseek(int file, int ptr, int dir)
{
#if defined(CONFIG_PX4_ENABLED)
    if (is_px4_file_fd(file)) { return (int)px4_lseek(file, (off_t)ptr, dir); }
#else
    (void)file; (void)ptr; (void)dir;
#endif
    return 0;
}

/* -----------------------------------------------------------------------
 * _fstat
 * ----------------------------------------------------------------------- */
int _fstat(int file, struct stat *st)
{
    if (!st) { errno = EINVAL; return -1; }
    memset(st, 0, sizeof(*st));

#if defined(CONFIG_PX4_ENABLED)
    if (rzv_embedded_metadata_is_fd(file)) {
        off_t sz = rzv_embedded_metadata_size(file);
        if (sz >= 0) { st->st_mode = S_IFREG | 0444; st->st_size = sz; return 0; }
        errno = EBADF; return -1;
    }
    if (is_px4_file_fd(file)) {
        off_t cur = px4_lseek(file, 0, SEEK_CUR);
        if (cur >= 0) {
            off_t end = px4_lseek(file, 0, SEEK_END);
            if (end >= 0) {
                (void)px4_lseek(file, cur, SEEK_SET);
                st->st_mode = S_IFREG | 0666; st->st_size = end; return 0;
            }
            (void)px4_lseek(file, cur, SEEK_SET);
        }
    }
#else
    (void)file;
#endif

    st->st_mode = S_IFCHR;
    return 0;
}

/* -----------------------------------------------------------------------
 * Common stubs
 * ----------------------------------------------------------------------- */
int  _isatty(int file) { (void)file; return 1; }
int  _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
int  _getpid(void) { return 1; }
void _exit(int status) { (void)status; while (1) {} }

int _link(const char *oldpath, const char *newpath)
{
    (void)oldpath; (void)newpath; errno = ENOSYS; return -1;
}
int _link_r(struct _reent *r, const char *oldpath, const char *newpath)
{
    if (r) { r->_errno = ENOSYS; } (void)oldpath; (void)newpath; return -1;
}

/* -----------------------------------------------------------------------
 * _stat / _unlink / _rename / _access — PX4 routes via RPC; WL: stubs
 * ----------------------------------------------------------------------- */
int _stat(const char *file, struct stat *st)
{
    if (!file || !st) { errno = EINVAL; return -1; }
    memset(st, 0, sizeof(*st));

#if defined(CONFIG_PX4_ENABLED)
    if (strncmp(file, "/dev/ttyS", 9) == 0) { st->st_mode = S_IFCHR; return 0; }
    if (strncmp(file, "/fs/", 4) == 0) {
        int32_t rpc_mode = 0; int64_t rpc_size = 0, rpc_mtime = 0;
        int ret = rzv_remote_fs_stat_impl(file, &rpc_mode, &rpc_size, &rpc_mtime);
        if (ret < 0) { errno = ENOENT; return -1; }
        st->st_mode = (mode_t)rpc_mode; st->st_size = (off_t)rpc_size;
        st->st_mtime = (time_t)rpc_mtime; return 0;
    }
    st->st_mode = S_IFREG; st->st_size = 0; return 0;
#else
    errno = ENOSYS; return -1;
#endif
}
int _stat_r(struct _reent *r, const char *file, struct stat *st)
{
    if (r) { r->_errno = 0; }
    int ret = _stat(file, st);
    if (ret < 0 && r) { r->_errno = errno; }
    return ret;
}

int _unlink(const char *name)
{
    if (!name) { errno = EINVAL; return -1; }
#if defined(CONFIG_PX4_ENABLED)
    if (strncmp(name, "/dev/", 5) == 0) { errno = ENOENT; return -1; }
    errno = EROFS; return -1;
#else
    (void)name; errno = ENOSYS; return -1;
#endif
}
int _unlink_r(struct _reent *r, const char *name)
{
    if (r) { r->_errno = 0; }
    int ret = _unlink(name);
    if (ret < 0 && r) { r->_errno = errno; }
    return ret;
}

int _rename(const char *old_path, const char *new_path)
{
    if (!old_path || !new_path) { errno = EINVAL; return -1; }
#if defined(CONFIG_PX4_ENABLED)
    if (strncmp(old_path, "/fs/", 4) == 0 || strncmp(new_path, "/fs/", 4) == 0) {
        int ret = rzv_remote_fs_rename_impl(old_path, new_path);
        if (ret < 0) { errno = -ret; return -1; }
        return 0;
    }
    errno = EROFS; return -1;
#else
    (void)old_path; (void)new_path; errno = ENOSYS; return -1;
#endif
}
int _rename_r(struct _reent *r, const char *old_path, const char *new_path)
{
    if (r) { r->_errno = 0; }
    int ret = _rename(old_path, new_path);
    if (ret < 0 && r) { r->_errno = errno; }
    return ret;
}

int _access(const char *name, int mode)
{
    (void)mode;
    if (!name) { errno = EINVAL; return -1; }
#if defined(CONFIG_PX4_ENABLED)
    bool mode_8n1 = true; uint32_t baud = 0;
    if (uart_path_to_channel(name, &mode_8n1, &baud) >= 0) { return 0; }
#endif
    errno = ENOENT; return -1;
}

/* -----------------------------------------------------------------------
 * PX4-only: UART RC helpers
 * ----------------------------------------------------------------------- */
#if defined(CONFIG_PX4_ENABLED)

void uart_set_rc_serial_mode(bool use_8n1)
{
    if (uart_set_serial_mode_channel(0U, use_8n1) != 0) {
        SYSCALL_DBG("uart_set_rc_serial_mode: failed (mode=%d errno=%d)", use_8n1 ? 1 : 0, errno);
    }
}

int uart_reopen_rc_channel(uint32_t baudrate)
{
    const uint32_t target_baud = (baudrate != 0U) ? baudrate : 100000U;
    return (uart_set_baudrate_channel(0U, target_baud) != 0) ? -1 : 0;
}

#endif /* CONFIG_PX4_ENABLED */
