#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "linux/types.h"

struct nv_rs_irq_ops;
struct nv_rs_extent;

static pthread_mutex_t registry_lock = PTHREAD_MUTEX_INITIALIZER;

size_t nv_rs_gpu_registry_lock(void)
{
    if (pthread_mutex_lock(&registry_lock))
        abort();
    return 0;
}

void nv_rs_gpu_registry_unlock(size_t flags)
{
    if (flags || pthread_mutex_unlock(&registry_lock))
        abort();
}

static _Thread_local u64 clock_step;
void fixture_clock_step(u64 ns);
void fixture_clock_step(u64 ns) { clock_step = ns; }
static _Thread_local u64 clock_override;
void fixture_clock_set(u64 now);
void fixture_clock_set(u64 now) { clock_override = now; }

u64 nv_rs_clock_monotonic_ns(void)
{
    if (clock_override)
        return clock_override += clock_step;
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now))
        abort();
    return (u64)now.tv_sec * 1000000000 + (u64)now.tv_nsec;
}

int nv_rs_uvm_alloc_pt_page(uint64_t *phys, void **cpu)
{
    *cpu = calloc(1, 4096);
    *phys = (uintptr_t)*cpu;
    return *cpu ? 0 : -ENOMEM;
}
int nv_rs_uvm_alloc_pt_page_for_dev(void *dev, uint64_t *dma, void **cpu, bool *coherent)
{
    if (dev)
        abort();
    *coherent = false;
    return nv_rs_uvm_alloc_pt_page(dma, cpu);
}
void nv_rs_uvm_free_pt_page(void *cpu) { free(cpu); }
bool nv_rs_uvm_pt_location_vid(void) { return true; }
void nv_rs_uvm_write64_for_dev(void *dev, void *cpu, u64 dma, bool coherent, u32 offset, u64 val)
{
    if (dev || dma != (uintptr_t)cpu || coherent || offset > 4096 - sizeof(val))
        abort();
    *(u64 *)((unsigned char *)cpu + offset) = val;
}
static void nv_rs_uvm_store64_batch_for_dev(void *dev, void *cpu, u64 dma, bool coherent,
                                            u32 first_offset, const u64 *vals, u32 count)
{
    size_t bytes;
    u64 *dst;
    u32 i;
    if (dev || !cpu || dma != (uintptr_t)cpu || coherent ||
        count == 0 || count > 4096 / sizeof(u64))
        abort();
    bytes = (size_t)count * sizeof(u64);
    if (first_offset > 4096 - bytes || (first_offset & (sizeof(u64) - 1)) != 0)
        abort();
    dst = (u64 *)((unsigned char *)cpu + first_offset);
    for (i = 0; i < count; i++)
        dst[i] = vals ? vals[i] : 0;
}
void nv_rs_uvm_write64_batch_for_dev(void *dev, void *cpu, u64 dma, bool coherent,
                                     u32 first_offset, const u64 *vals, u32 count)
{
    if (!vals)
        abort();
    nv_rs_uvm_store64_batch_for_dev(dev, cpu, dma, coherent, first_offset, vals, count);
}
void nv_rs_uvm_zero64_batch_for_dev(void *dev, void *cpu, u64 dma, bool coherent,
                                    u32 first_offset, u32 count)
{
    nv_rs_uvm_store64_batch_for_dev(dev, cpu, dma, coherent, first_offset, NULL, count);
}
void nv_rs_uvm_free_pt_page_for_dev(void *dev, void *cpu, uint64_t dma, bool coherent)
{
    (void)dev;
    (void)dma;
    (void)coherent;
    nv_rs_uvm_free_pt_page(cpu);
}
void *nv_rs_rmapi_kvzalloc(size_t bytes) { return calloc(1, bytes); }
void nv_rs_rmapi_kvfree(void *ptr) { free(ptr); }

void nv_rs_acpi_invalidate_gpu(u32) {}
void nv_rs_uvm_vid_area_ending(u32) {}
bool nv_rs_ga10x_events_enabled(void) { return false; }
void nv_rs_ga10x_note(void *, const uint8_t *, u64, u64, u64, u64) {}
bool nv_rs_ga10x_route_trace(void) { return false; }
/* Copies a recorded line out and forgets it. */
static u32 take_line(const uint8_t *line, u32 *line_len, uint8_t *out, u32 len)
{
    u32 n = *line_len < len ? *line_len : len;
    for (u32 i = 0; i < n; i++)
        out[i] = line[i];
    *line_len = 0;
    return n;
}
/* The text of the last ga10x_gsp::error, without its numbers. */
static char last_error_line[96];
static u32 last_error_len;
void nv_rs_ga10x_error(void *, const uint8_t *what, u64, u64, u64, u64)
{
    int n = snprintf(last_error_line, sizeof(last_error_line), "%s", what ? (const char *)what : "");
    last_error_len = n < 0 ? 0 : (u32)n < sizeof(last_error_line) ? (u32)n : (u32)sizeof(last_error_line) - 1;
}
u32 nv_rs_test_last_error_line(uint8_t *out, u32 len)
{
    return take_line((const uint8_t *)last_error_line, &last_error_len, out, len);
}
/* The ga10x_adapter.c dev_err text without the device prefix. */
static char last_text_line[512];
static u32 last_text_len;
void nv_rs_ga10x_text(void *, const uint8_t *what, u32 a, u32 b, u32 c, const uint8_t *text, u32 len)
{
    int n = snprintf(last_text_line, sizeof(last_text_line), "ga10x: %s %u %u %u: %.*s",
                     what ? (const char *)what : "", a, b, c, (int)(len < 256 ? len : 256),
                     text ? (const char *)text : "");
    last_text_len = n < 0 ? 0 : (u32)n < sizeof(last_text_line) ? (u32)n : (u32)sizeof(last_text_line) - 1;
}
u32 nv_rs_test_last_text_line(uint8_t *out, u32 len)
{
    return take_line((const uint8_t *)last_text_line, &last_text_len, out, len);
}
static uint8_t last_xid_line[384];
static u32 last_xid_len;
void nv_rs_ga10x_xid(const uint8_t *line, u32 len)
{
    last_xid_len = len < sizeof(last_xid_line) ? len : (u32)sizeof(last_xid_line);
    for (u32 i = 0; i < last_xid_len; i++)
        last_xid_line[i] = line[i];
}
u32 nv_rs_test_last_xid_line(uint8_t *out, u32 len)
{
    return take_line(last_xid_line, &last_xid_len, out, len);
}
u32 nv_rs_pci_gpu_id(void *) { return UINT32_MAX; }
void nv_rs_gsp_falcon_stop_error(void *, u32) {}
void nv_rs_nvlink_hshub_log(u32, u32, u32, u32, u32, u32) {}
bool nv_rs_os_capable_admin(void) { return false; }
bool nv_rs_os_capable_nice(void) { return false; }
void nv_rs_os_sleep_us(u32) {}
u32 nv_rs_os_tgid(void) { return (u32)getpid(); }
int nv_rs_rmapi_engine_events(u32, u32) { return 0; }
void nv_rs_rmapi_engine_events_later(void) {}
bool nv_rs_test_rmapi_contended(void);
bool nv_rs_rmapi_lock_is_contended(void) { return nv_rs_test_rmapi_contended(); }
void nv_rs_rusd_schedule(u32 ms) { (void)ms; }

struct nv_rs_fast_nonstall_entry {
    u32 gpu_id;
    u32 slot_mask;
    u64 owner;
};

struct nv_rs_fast_nonstall_gpu {
    u32 gpu_id;
    u32 fallback_mask;
};

struct nv_rs_fast_nonstall_unposted {
    u32 gpu_id;
    u32 mask;
};

#define NV_RS_TEST_FAST_NONSTALL_MAX 64u
#define NV_RS_TEST_FAST_NONSTALL_MAX_GPUS 32u
#define NV_RS_TEST_POST_LOG_MAX 128u

static pthread_mutex_t fast_nonstall_lock = PTHREAD_MUTEX_INITIALIZER;
static struct nv_rs_fast_nonstall_entry fast_nonstall_entries[NV_RS_TEST_FAST_NONSTALL_MAX];
static struct nv_rs_fast_nonstall_gpu fast_nonstall_gpus[NV_RS_TEST_FAST_NONSTALL_MAX_GPUS];
static u32 fast_nonstall_count;
static u32 fast_nonstall_gpu_count;
static bool fast_nonstall_has_async;
static bool fast_nonstall_overflow;
static bool fast_nonstall_ready;
static struct nv_rs_fast_nonstall_unposted fast_nonstall_unposted[NV_RS_TEST_FAST_NONSTALL_MAX_GPUS];
static u32 fast_nonstall_unposted_count;
static u32 fast_nonstall_unposted_all;
static u64 fast_nonstall_posts[NV_RS_TEST_POST_LOG_MAX];
static u32 fast_nonstall_post_count;

static void fast_nonstall_mark_unposted_locked(u32 gpu_id, u32 mask)
{
    if (!mask)
        return;
    for (u32 i = 0; i < fast_nonstall_unposted_count; i++) {
        if (fast_nonstall_unposted[i].gpu_id == gpu_id) {
            fast_nonstall_unposted[i].mask |= mask;
            return;
        }
    }
    if (fast_nonstall_unposted_count < NV_RS_TEST_FAST_NONSTALL_MAX_GPUS) {
        fast_nonstall_unposted[fast_nonstall_unposted_count].gpu_id = gpu_id;
        fast_nonstall_unposted[fast_nonstall_unposted_count].mask = mask;
        fast_nonstall_unposted_count++;
    } else {
        fast_nonstall_unposted_all |= mask;
    }
}

void nv_rs_rmapi_file_post(u64 owner)
{
    if (fast_nonstall_post_count < NV_RS_TEST_POST_LOG_MAX)
        fast_nonstall_posts[fast_nonstall_post_count++] = owner;
}

bool nv_rs_rmapi_file_post_data(u64 owner, u32 h_object, u32 notify_index, u32 info32, uint16_t info16)
{
    (void)owner;
    (void)h_object;
    (void)notify_index;
    (void)info32;
    (void)info16;
    return true;
}

void nv_rs_rmapi_nonstall_fast_sync(const struct nv_rs_fast_nonstall_entry *entries,
                                    u32 count,
                                    const struct nv_rs_fast_nonstall_gpu *gpus,
                                    u32 gpu_count,
                                    bool has_async,
                                    bool overflow)
{
    u32 n_ent = count > NV_RS_TEST_FAST_NONSTALL_MAX ? NV_RS_TEST_FAST_NONSTALL_MAX : count;
    u32 n_gpu = gpu_count > NV_RS_TEST_FAST_NONSTALL_MAX_GPUS
                    ? NV_RS_TEST_FAST_NONSTALL_MAX_GPUS
                    : gpu_count;

    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    fast_nonstall_has_async = has_async;
    if (overflow || count > NV_RS_TEST_FAST_NONSTALL_MAX ||
        gpu_count > NV_RS_TEST_FAST_NONSTALL_MAX_GPUS) {
        fast_nonstall_overflow = true;
        fast_nonstall_count = 0;
        fast_nonstall_gpu_count = 0;
    } else {
        fast_nonstall_overflow = false;
        for (u32 i = 0; i < n_ent; i++)
            fast_nonstall_entries[i] = entries[i];
        for (u32 i = 0; i < n_gpu; i++)
            fast_nonstall_gpus[i] = gpus[i];
        fast_nonstall_count = n_ent;
        fast_nonstall_gpu_count = n_gpu;
    }
    fast_nonstall_ready = true;
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
}

void nv_rs_rmapi_nonstall_fast_invalidate(void)
{
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    fast_nonstall_ready = false;
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
}

u32 nv_rs_rmapi_fast_post_nonstall(u32 gpu_id, u32 mask)
{
    u32 remaining = 0;

    if (!mask)
        return 0;
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    if (!fast_nonstall_ready || fast_nonstall_overflow) {
        fast_nonstall_mark_unposted_locked(gpu_id, mask);
        if (pthread_mutex_unlock(&fast_nonstall_lock))
            abort();
        return mask;
    }
    for (u32 i = 0; i < fast_nonstall_count; i++) {
        if (fast_nonstall_entries[i].gpu_id == gpu_id &&
            (fast_nonstall_entries[i].slot_mask & mask) != 0) {
            nv_rs_rmapi_file_post(fast_nonstall_entries[i].owner);
        }
    }
    if (fast_nonstall_has_async) {
        remaining = mask;
    } else {
        for (u32 i = 0; i < fast_nonstall_gpu_count; i++) {
            if (fast_nonstall_gpus[i].gpu_id == gpu_id) {
                remaining = mask & fast_nonstall_gpus[i].fallback_mask;
                break;
            }
        }
    }
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
    return remaining;
}

u32 nv_rs_rmapi_nonstall_fast_take_unposted(u32 gpu_id, u32 mask)
{
    u32 unposted = 0;

    if (!mask)
        return 0;
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    if (fast_nonstall_unposted_all != 0) {
        unposted |= fast_nonstall_unposted_all & mask;
        fast_nonstall_unposted_all &= ~mask;
    }
    for (u32 i = 0; i < fast_nonstall_unposted_count; i++) {
        if (fast_nonstall_unposted[i].gpu_id == gpu_id) {
            unposted |= fast_nonstall_unposted[i].mask & mask;
            fast_nonstall_unposted[i].mask &= ~mask;
            if (fast_nonstall_unposted[i].mask == 0) {
                fast_nonstall_unposted[i] =
                    fast_nonstall_unposted[--fast_nonstall_unposted_count];
            }
            break;
        }
    }
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
    return unposted;
}

void nv_rs_test_fast_nonstall_reset(void)
{
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    fast_nonstall_count = 0;
    fast_nonstall_gpu_count = 0;
    fast_nonstall_has_async = false;
    fast_nonstall_overflow = false;
    fast_nonstall_ready = false;
    fast_nonstall_unposted_count = 0;
    fast_nonstall_unposted_all = 0;
    fast_nonstall_post_count = 0;
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
}

void nv_rs_test_fast_nonstall_clear_posts(void)
{
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    fast_nonstall_post_count = 0;
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
}

bool nv_rs_test_fast_nonstall_is_ready(void)
{
    bool ready;
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    ready = fast_nonstall_ready;
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
    return ready;
}

u32 nv_rs_test_fast_nonstall_posted_count(u64 owner)
{
    u32 count = 0;
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    for (u32 i = 0; i < fast_nonstall_post_count; i++) {
        if (fast_nonstall_posts[i] == owner)
            count++;
    }
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
    return count;
}

u32 nv_rs_test_fast_nonstall_total_posts(void)
{
    u32 total;
    if (pthread_mutex_lock(&fast_nonstall_lock))
        abort();
    total = fast_nonstall_post_count;
    if (pthread_mutex_unlock(&fast_nonstall_lock))
        abort();
    return total;
}
bool nv_rs_rmapi_gp104_ce_config(u32, u32 *) { return false; }
bool nv_rs_stock_surface_replies(void) { return false; }
u64 nv_rs_rmapi_os_ctl_fd_owner(int) { return 0; }
u32 nv_rs_rmapi_os_ns_pid(u32 pid) { return pid; }
void nv_rs_rmapi_os_sleep_us(u32) {}
bool nv_rs_rmapi_userd_block_available(u32, u32, u64) { return false; }
void nv_rs_uvm_fault_poll_start(void) {}
void nv_rs_uvm_schedule_deferred_drain(void) {}

#define UNEXPECTED_KERNEL_CALL(result, name, ...) \
    result name(__VA_ARGS__) \
    { \
        fputs("unexpected kernel call: " #name "\n", stderr); \
        abort(); \
    }

UNEXPECTED_KERNEL_CALL(void, nv_rs_uvm_dev_put, void *)
u32 nv_rs_current_tgid(void) { return nv_rs_os_tgid(); }
u64 nv_rs_current_start_time(void) { return 0; }
u32 nv_rs_current_uid(void) { return 0; }
int nv_rs_current_nice(void) { return 0; }
bool nv_rs_current_has_desktop_cap(void) { return 0; }
void nv_rs_current_comm(uint8_t *s, size_t n) { memset(s, 0, n); }
UNEXPECTED_KERNEL_CALL(int, nv_rs_ga10x_bar0_fill32, void *, u64, u32, u32)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_radix3_abandon_pci, void *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_radix3_free, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_gsp_radix3_alloc, void *, const uint8_t *, size_t, u64 *, void **)
UNEXPECTED_KERNEL_CALL(int, nv_rs_gsp_queue_alloc, void *, u32, u32, u64 *, uint8_t **, size_t *, u32 *, void **)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_sync_write, void *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_sync_write_range, void *, size_t, size_t)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_sync_page, void *, size_t)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_sync_read, void *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_sync_read_range, void *, size_t, size_t)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_free, void *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_gsp_queue_abandon_pci, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_gsp_pci_info, void *, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_gsp_read_vbios, void *, uint8_t *, size_t, size_t *)
void nv_rs_gsp_log(void *, u32, u32, u32) {}
UNEXPECTED_KERNEL_CALL(int, nv_rs_runtime_request_gr_reset, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_ga10x_bar0_write_sysmem_ptes, void *, u64, const u64 *, u64, u32)
UNEXPECTED_KERNEL_CALL(int, nv_rs_ga10x_bar0_write_vram_ptes, void *, u64, u64, u64, u64, u32)
UNEXPECTED_KERNEL_CALL(void, nv_rs_ga10x_link_caps, void *, u32 *, u32 *, u32 *, u32 *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_irq_arm, void *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_irq_first_enable, void *, u32, bool, u64, void (*)(void *, u64 *))
UNEXPECTED_KERNEL_CALL(int, nv_rs_irq_bind, void *, const struct nv_rs_irq_ops *, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_irq_close, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_irq_close_lost, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_irq_quiesce, void *)
UNEXPECTED_KERNEL_CALL(u64, nv_rs_os_cpu_clock, u32)
UNEXPECTED_KERNEL_CALL(int, nv_rs_pci_bar1_map, void *, u64, u64)
UNEXPECTED_KERNEL_CALL(int, nv_rs_pci_bar1_read32, void *, u64, u32 *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_pci_bar1_unmap, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_pci_bar1_wc_write_words, void *, u64, const u32 *, u32)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_put_tgid, void *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_pci_bar1_wc_unmap, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_pci_bar1_wc_write_sysmem_ptes, void *, u64, const u64 *, u64, u32)
UNEXPECTED_KERNEL_CALL(int, nv_rs_pci_bar1_write32, void *, u64, u32)
UNEXPECTED_KERNEL_CALL(int, nv_rs_pci_bar1_zero, void *, u64, u64)
// Kernel-side video memory (`fixture_vram(bytes)`, 0 = off): plain memory behind the BAR1 write-combined window. While
// it is on, registers take every write and read as zero, so a flush and a TLB invalidate are done at once; with
// `fixture_vram_tlb(false)` no invalidate ends. Off, and outside of it, the window is not expected to be used.
static uint8_t *vram;
static u64 vram_bytes;
static bool vram_tlb_stuck;
/* What the last store still needs: 2 = the framebuffer flush of a GB20x and a TLB invalidate after it, 1 = the
 * invalidate, 0 = nothing. */
static unsigned vram_owed;
unsigned fixture_vram_owed(void) { return vram_owed; }
void fixture_vram(u64 bytes)
{
    free(vram);
    vram = bytes ? calloc(1, bytes) : NULL;
    if (bytes && !vram)
        abort();
    vram_bytes = bytes;
    vram_tlb_stuck = false;
    vram_owed = 0;
}
void fixture_vram_tlb(bool works)
{
    vram_tlb_stuck = !works;
}
static uint8_t *vram_at(const char *name, void *pci, u64 offset, u64 bytes)
{
    if (pci || offset > vram_bytes || bytes > vram_bytes - offset) {
        fprintf(stderr, "unexpected kernel call: %s\n", name);
        abort();
    }
    return vram + offset;
}
static int vram_fill32(const char *name, void *pci, u64 offset, u32 value, u32 count)
{
    uint8_t *p = vram_at(name, pci, offset, (u64)count * 4);

    vram_owed = 2;
    for (u32 i = 0; i < count; i++)
        memcpy(p + (u64)i * 4, &value, 4);
    return 0;
}
static int vram_read64(const char *name, void *pci, u64 offset, u64 *value)
{
    memcpy(value, vram_at(name, pci, offset, 8), 8);
    return 0;
}
static int vram_write64(const char *name, void *pci, u64 offset, u64 value)
{
    memcpy(vram_at(name, pci, offset, 8), &value, 8);
    vram_owed = 2;
    return 0;
}
static int vram_write_vram_ptes(const char *name, void *pci, u64 offset, u64 pa, u64 step, u64 flags, u32 count)
{
    uint8_t *p = vram_at(name, pci, offset, (u64)count * 8);

    for (u32 i = 0; i < count; i++) {
        u64 pte = ((pa + i * step) >> 4) | flags;

        memcpy(p + (u64)i * 8, &pte, 8);
    }
    return 0;
}
/* A test registers its own BAR1 memory on the calling thread. While it is set it comes before `fixture_vram`. */
static _Thread_local u64 *pt_base;
static _Thread_local u64 pt_bytes;
/* Per word: the number of fences before its last store, 0 = not stored to since the test cleared it. */
static _Thread_local u32 *pt_epochs;
static _Thread_local u32 pt_epoch = 1;
/* Stores that no fence has followed yet. */
static _Thread_local u32 pt_open;
static _Thread_local bool pt_runs = true;
static _Thread_local bool pt_large;
static _Thread_local unsigned int pt_sync;
/* Words stored since the last FB flush began, and whether the card answers a TLB invalidate. */
static _Thread_local u64 pt_unflushed;
static _Thread_local bool pt_tlb_stuck;
static _Thread_local int pt_reads_before_error = -1;

void fixture_pt_window(u64 *base, u64 bytes)
{
    pt_base = base;
    pt_bytes = bytes;
    pt_epochs = NULL;
    pt_runs = true;
    pt_large = false;
    pt_sync = 0;
    pt_unflushed = 0;
    pt_tlb_stuck = false;
    pt_reads_before_error = -1;
}

void fixture_pt_epochs(u32 *epochs) { pt_epochs = epochs; }
u32 fixture_pt_fences(void) { return pt_epoch; }
u32 fixture_pt_open(void) { return pt_open; }
void fixture_pt_runs(bool on) { pt_runs = on; }
void fixture_pt_large(bool on) { pt_large = on; }
u32 fixture_pt_sync(void) { return pt_sync; }
void fixture_pt_sync_again(bool tlb_stuck) { pt_sync = 0; pt_tlb_stuck = tlb_stuck; }
void fixture_pt_resume(void) { pt_tlb_stuck = false; }
void fixture_pt_fail_read(int reads) { pt_reads_before_error = reads; }

static void pt_stored(const u64 *word, u64 words, bool fence)
{
    if (pt_epochs)
        for (u64 i = 0; i < words; i++) pt_epochs[word - pt_base + i] = pt_epoch;
    pt_open += words;
    pt_unflushed += words;
    if (fence) {
        pt_epoch++;
        pt_open = 0;
    }
}

static u64 *pt_words(void *pci, u64 off, u64 len)
{
    if (!pt_base || pci != pt_base || (off & 7) || off > pt_bytes || len > pt_bytes - off)
        abort();
    return pt_base + off / 8;
}

void nv_rs_pci_context_wc_flush(void)
{
    if (pt_base)
        pt_stored(pt_base, 0, true);
}

int nv_rs_pci_bar1_wc_fill32(void *pci, u64 off, u32 value, u32 count)
{
    if (!pt_base)
        return vram_fill32(__func__, pci, off, value, count);
    u32 *dst = (u32 *)pt_words(pci, off, (u64)count * 4);
    for (u32 i = 0; i < count; i++) dst[i] = value;
    pt_stored((u64 *)dst, count / 2, true);
    return 0;
}

int nv_rs_pci_bar1_wc_read64(void *pci, u64 off, u64 *value)
{
    if (!pt_base)
        return vram_read64(__func__, pci, off, value);
    if (!pt_reads_before_error)
        return -ENODEV;
    if (pt_reads_before_error > 0)
        pt_reads_before_error--;
    *value = *pt_words(pci, off, 8);
    return 0;
}

int nv_rs_pci_bar1_wc_write64(void *pci, u64 off, u64 value, bool last)
{
    if (!pt_base)
        return vram_write64(__func__, pci, off, value);
    u64 *dst = pt_words(pci, off, 8);
    *dst = value;
    pt_stored(dst, 1, last);
    return 0;
}

int nv_rs_pci_bar1_wc_write_vram_ptes(void *pci, u64 off, u64 pa, u64 step, u64 flags, u32 count)
{
    if (!pt_base)
        return vram_write_vram_ptes(__func__, pci, off, pa, step, flags, count);
    u64 *dst = pt_words(pci, off, (u64)count * 8);
    for (u32 i = 0; i < count; i++) dst[i] = ((pa + i * step) >> 4) | flags;
    pt_stored(dst, count, true);
    return 0;
}

bool nv_rs_pci_pte_write_runs(void) { return pt_runs; }
bool nv_rs_pci_pte_large_vram(void) { return pt_large; }
// GSP registers of the 615 status queue fixture (`fixture_gsp_regs(true)`): written values read back, unwritten
// ones read as zero. Off, no register is read and the 580 GSP queue fixture only rings the command doorbell.
#define NV_RS_TEST_GSP_REGS 8u
static bool gsp_regs_on;
static unsigned gsp_reg_count;
static u64 gsp_reg_offsets[NV_RS_TEST_GSP_REGS];
static u32 gsp_reg_values[NV_RS_TEST_GSP_REGS];
void fixture_gsp_regs(bool on)
{
    gsp_regs_on = on;
    gsp_reg_count = 0;
}
static u32 *gsp_reg(u64 offset)
{
    for (unsigned i = 0; i < gsp_reg_count; i++)
        if (gsp_reg_offsets[i] == offset)
            return &gsp_reg_values[i];
    if (gsp_reg_count == NV_RS_TEST_GSP_REGS)
        abort();
    gsp_reg_offsets[gsp_reg_count] = offset;
    gsp_reg_values[gsp_reg_count] = 0;
    return &gsp_reg_values[gsp_reg_count++];
}
int nv_rs_pci_read32_irq(void *pci, u64 offset, u32 *value)
{
    if (pt_large && pci && pci == pt_base) {
        *value = 0;
        /* A split: the small table, flush, the one word that clears the leaf, flush, invalidate; nothing else in between.
         * Without an answer to the invalidate: restore the leaf, then retry synchronization.
         * States 10 and 12 start recovery flushes with no further stores. After the second
         * timeout the next walker completes states 13..18 before staging another table. */
        if (offset == 0x10f800 && !pt_open
            && ((pt_sync == 0 && pt_unflushed >= 512)
                || ((pt_sync == 2 || (pt_sync == 8 && pt_tlb_stuck)) && pt_unflushed == 1)
                || ((pt_sync == 10 || pt_sync == 12) && !pt_unflushed))) {
            pt_unflushed = 0;
            pt_sync++;
        } else if (offset == 0x10f804
                   && (pt_sync == 1 || pt_sync == 3 || pt_sync == 9 || pt_sync == 11 || pt_sync == 13))
            pt_sync++;
        else if (offset == 0xb830b0 && !pt_unflushed && (pt_sync == 4 || pt_sync == 14))
            pt_sync++;
        else if (offset == 0xb830b0 && !pt_unflushed
                 && (pt_sync == 8 || pt_sync == 10 || pt_sync == 12) && pt_tlb_stuck)
            *value = 0x80000000u;
        else if (offset == 0xb830b0 && !pt_unflushed && pt_sync == 8)
            pt_sync++;
        else if (offset == 0xb830b0 && !pt_unflushed && pt_sync == 18)
            pt_sync = 0;
        else
            abort();
        return 0;
    }
    if (!pci && vram) {
        if (offset == 0x10f800 && vram_owed == 2)
            vram_owed = 1;
        *value = offset == 0xb830b0 && vram_tlb_stuck ? 0x80000000u : 0;
        return 0;
    }
    if (clock_step) { *value = 0; return 0; }
    if (pci || !gsp_regs_on) {
        fputs("unexpected kernel call: nv_rs_pci_read32_irq\n", stderr);
        abort();
    }
    *value = *gsp_reg(offset);
    return 0;
}
int nv_rs_pci_write32_irq(void *pci, u64 offset, u32 value)
{
    if (pt_large && pci && pci == pt_base) {
        if ((offset == 0xb830a0 && (pt_sync == 5 || pt_sync == 15) && value)
            || (offset == 0xb830a4 && (pt_sync == 6 || pt_sync == 16) && !value)
            || (offset == 0xb830b0 && (pt_sync == 7 || pt_sync == 17) && value == 0x80000001u)) {
            pt_sync++;
            return 0;
        }
        abort();
    }
    if (pci)
        abort();
    if (vram) {
        if (offset == 0xb830b0 && vram_owed == 1)
            vram_owed = 0;
        return 0;
    }
    if (gsp_regs_on) {
        *gsp_reg(offset) = value;
        return 0;
    }
    if (offset != 0x110c00 || value)
        abort();
    return 0;
}
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_abandon_pages, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_acquire_cap, u32, int, u64 *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_engine_events_now, void)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_add_context, int, u32, u64, u64, u32)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_alloc_pages, u64, u64, bool, u32, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_alloc_rusd, u32, u64, u64 *, u64 *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_flush_gpu_cache, void)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_free_pages, u64)
UNEXPECTED_KERNEL_CALL(u64, nv_rs_rmapi_os_kernel_address, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_cmpxchg_u32, u32, u64, u64, u32, u32, u32 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_cmpxchg_u64, u32, u64, u64, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_map, u64, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_map_register, u32, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_map_va, u64, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_map_video, u32, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_read, u32, u64, u64, uint8_t *, size_t)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_read_u32_status, u32, u64, u64, u32 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_read_u64, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_read_u64_status, u32, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_kernel_unmap, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_kernel_unmap_io, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_kernel_unmap_video, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_video_phys, u32, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_kernel_write, u32, u64, u64, const uint8_t *, size_t)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_lock_user_pages, u64, u64, bool, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_map_doorbell, u32, u64, u64, int, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_map_pascal_userd, u32, u64, u64, int, u64, u32, u64 *, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_map_register, u32, u64, u64, bool, int, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_map_video, u32, u64, u64, int, u64 *, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_map_video_dyn, u32, const struct nv_rs_extent *, size_t, bool, u64, int, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_map_video_scatter, u32, u64, const struct nv_rs_extent *, size_t, int, u64 *, u64 *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_revoke_bar1_cookie, u32, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_dyn_bar1_ready, u32)
UNEXPECTED_KERNEL_CALL(bool, nv_rs_rmapi_dyn_bar1_is_live, u32)
UNEXPECTED_KERNEL_CALL(int, nv_rs_rmapi_os_acquire_kms_pages, u64, u64, void **, u32 *, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_page_dma_batch, u32, u64, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_page_dma_peek_batch, u32, u64, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_match_offset, u64, u64, u64 *)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_mem_check_atomic, u32, u64, u64, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_mem_pin_atomic, u32, u64, u64, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_mem_unpin_atomic, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_release_cap, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_release_retained, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_retain_pages, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_unlock_user_pages, u64)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_os_unmap_pascal_userd, u64)
UNEXPECTED_KERNEL_CALL(u32, nv_rs_rmapi_os_user_map, u64, u64, u32, u64 *)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_retire_pci_dma, void *)
UNEXPECTED_KERNEL_CALL(int, nv_rs_runtime_request_hshub_update, void *, u32, u32, u32, u32)
bool nv_rs_runtime_gr_reset_in_flight(void *pci) { (void)pci; return false; }
UNEXPECTED_KERNEL_CALL(void, nv_rs_uvm_free_fault_ring, void *, void *, u64)

static u32 test_os_pages_uc_calls;
static u32 test_os_pages_wc_calls;
static u32 test_os_pages_wb_calls;
static bool test_os_pages_uc_ok = true;
static bool test_os_pages_wc_ok = true;
static bool test_os_pages_wb_ok = true;

void nv_rs_test_os_pages_reset(bool uc_ok, bool wc_ok, bool wb_ok)
{
    test_os_pages_uc_calls = 0;
    test_os_pages_wc_calls = 0;
    test_os_pages_wb_calls = 0;
    test_os_pages_uc_ok = uc_ok;
    test_os_pages_wc_ok = wc_ok;
    test_os_pages_wb_ok = wb_ok;
}

void nv_rs_test_os_pages_counts(u32 *uc, u32 *wc, u32 *wb)
{
    if (uc)
        *uc = test_os_pages_uc_calls;
    if (wc)
        *wc = test_os_pages_wc_calls;
    if (wb)
        *wb = test_os_pages_wb_calls;
}

bool nv_rs_rmapi_os_pages_uc(void *pages, u64 count)
{
    (void)pages;
    (void)count;
    test_os_pages_uc_calls++;
    return test_os_pages_uc_ok;
}

bool nv_rs_rmapi_os_pages_wc(void *pages, u64 count)
{
    (void)pages;
    (void)count;
    test_os_pages_wc_calls++;
    return test_os_pages_wc_ok;
}

bool nv_rs_rmapi_os_pages_wb(void *pages, u64 count)
{
    (void)pages;
    (void)count;
    test_os_pages_wb_calls++;
    return test_os_pages_wb_ok;
}
UNEXPECTED_KERNEL_CALL(void, nv_rs_hwmon_set_limits, u32, u32, u32, u32)
UNEXPECTED_KERNEL_CALL(void, nv_rs_rmapi_set_power_cap_mw, u32, u32)
