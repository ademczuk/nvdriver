"""Replay a first system-memory DMA map against a picture's semaphore CAS."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(os.environ.get("X59_ROOT", Path(__file__).resolve().parents[2]))
SOURCE = ROOT / "kernel-open/nvidia/rmapi_node.c"


def function(source, name):
    start = re.search(r"^\w[^\n]*\b" + name + r"\([^;{}]*\)\n\{", source, re.M)
    assert start, name
    return source[start.start():source.index("\n}", start.start()) + 2]


PRE = r"""
#include <assert.h>
#include <limits.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef u64 dma_addr_t;
#define noinline
#define PAGE_SHIFT 12
#define PAGE_SIZE (1U << PAGE_SHIFT)
#define PAGE_COUNT 65536U
#define NV_RS_DMA_MAX_SEGMENT_SIZE 0x80000000u
#define GFP_KERNEL 0
#define DMA_ATTR_SKIP_CPU_SYNC 1
#define NV_RS_STATUS_INVALID_ARGUMENT 1
#define NV_RS_STATUS_NO_MEMORY 2
#define NV_RS_STATUS_BUSY_RETRY 3
#define NV_RS_STATUS_NOT_SUPPORTED 4
#define pr_debug(...) ((void)0)
struct device { bool held, live; unsigned int refs; };
struct page { u64 unused; };
struct scatterlist { u64 dma, len; };
struct sg_table { struct scatterlist *sgl; unsigned int nents, orig_nents; };
struct nv_rs_rmapi_dma_map {
    struct device *dev;
    struct sg_table sgt;
    int dir;
    u64 count, alloc_token;
    u32 gpu_id;
    bool sg_mapped, needs_sync, user_pinned, contiguous;
    void *mapped_pfn_ranks, *mapped_pfn_bits, *sorted_mapped_pfns;
    u64 sorted_mapped_count, sorted_mapped_charge, mapped_pfn_charge;
    u64 charge, reserved;
    u64 encoded[PAGE_COUNT];
};
struct nv_rs_rmapi_alloc {
    u64 count, token;
    bool whole_map_in_flight, external_dma, writable;
    bool user_pinned, kms_pages;
    void *kernel, *coherent_cpu, *external_dma_addrs, *sorted_pfns;
    u64 sorted_pfns_charge, sorted_pfn_count, deferred_charge;
    unsigned int atomic_pin_count;
    struct nv_rs_ext_release_work *external_rel_work;
    struct nv_rs_rmapi_alloc *deferred_next;
    unsigned int refs;
    bool freed, contiguous;
    u32 cache;
    struct page *pages[PAGE_COUNT];
};
struct nv_rs_dma_check_ctx {
    struct nv_rs_rmapi_alloc *alloc;
    u64 offset, length;
    bool needs_sync;
};

static struct nv_rs_rmapi_dma_map map;
static struct nv_rs_rmapi_alloc large, semaphore;
static struct device gpu;
struct nv_rs_rmapi_sysmem_pending;
static bool require_publication, published;
static u64 charged_pages, record_charge;
static u64 sem_value, nv_rs_rmapi_extra_charge_need;
static bool nv_rs_rmapi_extra_charge_user_pinned;
static pthread_mutex_t ledger = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t sync_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t sync_cond = PTHREAD_COND_INITIALIZER;
static _Thread_local bool ledger_held;
static bool paused, progress, pause_map, fail_map, bounce_map, reject_admission;
static bool lose_device;
static int pending_late;
static u64 first_wanted, pages_wanted = PAGE_COUNT, returned_extra, returned_reserved;
static unsigned int held_steps, total_steps, destroyed, refunded, discards, admissions;
static struct scatterlist segments[2];
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "check at %d: %s\n", __LINE__, #expr); exit(1); } } while (0)
#define nv_rs_rmapi_alloc_lock ledger
static void mutex_lock(pthread_mutex_t *mutex) {
    CHECK(!ledger_held);
    CHECK(!pthread_mutex_lock(mutex));
    ledger_held = true;
}
static void mutex_unlock(pthread_mutex_t *mutex) {
    CHECK(ledger_held);
    ledger_held = false;
    CHECK(!pthread_mutex_unlock(mutex));
}
#define nv_rs_rmapi_alloc_lock_acquire() mutex_lock(&ledger)
#define nv_rs_rmapi_alloc_lock_release() mutex_unlock(&ledger)
static void page_step(void) {
    ++total_steps;
    held_steps += ledger_held;
}
static int sg_alloc_table_from_pages_segment(struct sg_table *sgt, struct page **pages,
                                             unsigned int count, unsigned long off,
                                             unsigned long bytes, unsigned int max, int flags) {
    CHECK(count == PAGE_COUNT && pages == large.pages && bytes == PAGE_COUNT * (u64)PAGE_SIZE);
    for (unsigned int i = 0; i < count; ++i) {
        page_step();
        if (pause_map && i == count / 2) {
            CHECK(!pthread_mutex_lock(&sync_lock));
            paused = true;
            pthread_cond_broadcast(&sync_cond);
            while (!progress)
                CHECK(!pthread_cond_wait(&sync_cond, &sync_lock));
            CHECK(!pthread_mutex_unlock(&sync_lock));
        }
    }
    sgt->sgl = segments;
    sgt->nents = sgt->orig_nents = 2;
    return 0;
}
static int dma_map_sgtable(struct device *dev, struct sg_table *sgt, int dir, unsigned long attrs) {
    if (!ledger_held)
        CHECK(dev->held && attrs == DMA_ATTR_SKIP_CPU_SYNC && large.refs >= 1);
    for (unsigned int i = 0; i < PAGE_COUNT; ++i)
        page_step();
    segments[0] = (struct scatterlist){ .dma = 0x100000, .len = PAGE_COUNT / 2 * PAGE_SIZE };
    segments[1] = (struct scatterlist){ .dma = 0x20000000, .len = PAGE_COUNT / 2 * PAGE_SIZE };
    if (lose_device)
        dev->live = false;
    return fail_map;
}
#define for_each_sgtable_dma_sg(table, sg, index) \
    for ((index) = 0; (index) < (table)->nents && ((sg) = &(table)->sgl[index]); ++(index))
#define sg_dma_len(sg) ((sg)->len)
#define sg_dma_address(sg) (page_step(), (sg)->dma)
static void sg_free_table(struct sg_table *sgt) { sgt->sgl = NULL; }
static void dma_unmap_sgtable(struct device *dev, struct sg_table *sgt, int dir, unsigned long attrs) {
    CHECK(attrs == DMA_ATTR_SKIP_CPU_SYNC && sgt->sgl);
    ++discards;
}
static bool dev_is_pci(struct device *dev) { return true; }
static bool dev_is_dma_coherent(struct device *dev) { return true; }
static bool device_trylock(struct device *dev) {
    if (dev->held)
        return false;
    return dev->held = true;
}
static void device_unlock(struct device *dev) { CHECK(dev->held); dev->held = false; }
static void put_device(struct device *dev) { CHECK(dev->refs); --dev->refs; }
static bool nv_rs_rmapi_gpu_device_live(u32 id, struct device *dev) { return dev->live && id == 7; }
static struct nv_rs_rmapi_alloc *nv_rs_rmapi_alloc_find(u64 token) {
    CHECK(ledger_held);
    if (token == large.token)
        return large.freed || (require_publication && !published) ? NULL : &large;
    return token == semaphore.token ? &semaphore : NULL;
}
static void *nv_rs_alloc_reg_retain(u64 token) {
    struct nv_rs_rmapi_alloc *alloc = nv_rs_rmapi_alloc_find(token);
    CHECK(alloc);
    ++alloc->refs;
    return alloc;
}
static bool nv_rs_alloc_reg_put_token(u64 token, void **out, u64 *charge) {
    CHECK(ledger_held && token == large.token && large.refs);
    *out = &large;
    if (--large.refs)
        return false;
    *charge = require_publication ? record_charge : PAGE_COUNT;
    record_charge = 0;
    return true;
}
static bool nv_rs_alloc_reg_mark_freed_and_put(u64 token, void **out, u64 *charge) {
    CHECK(!large.freed);
    large.freed = true;
    return nv_rs_alloc_reg_put_token(token, out, charge);
}
static void nv_rs_rmapi_alloc_unmap(struct nv_rs_rmapi_alloc *alloc) {
    CHECK(alloc == &large && ledger_held == !!large.refs);
}

static void nv_rs_rmapi_alloc_destroy_pages(struct nv_rs_rmapi_alloc *alloc, u64 charge) {
    CHECK(!ledger_held && alloc == &large && !large.refs && alloc->freed);
    CHECK(!map.sg_mapped);
    if (require_publication) {
        CHECK(refunded == 1 && returned_reserved == map.reserved);
        CHECK(charge == charged_pages);
        charged_pages -= charge;
    }
    ++destroyed;
}
static void nv_rs_rmapi_alloc_destroy(struct nv_rs_rmapi_alloc *alloc, u64 charge);
#define WARN_ON_ONCE(cond) CHECK(!(cond))
static void kvfree(void *p) {
    if (p) {
        CHECK(ledger_held && p == &map);
        ++refunded;
    }
}
static bool nv_rs_alloc_reg_insert(void *alloc, u64 count, u64 resident, u64 reserved,
                                   bool pinned, u64 *token) {
    CHECK(ledger_held && require_publication && !published && !large.whole_map_in_flight);
    CHECK(alloc == &large && !large.refs && count == PAGE_COUNT && resident == count && !pinned);
    CHECK(charged_pages == count + reserved);
    record_charge = charged_pages;
    published = true;
    large.refs = 1;
    *token = 17;
    return true;
}
static u32 nv_rs_rmapi_os_alloc_pages(u64 count, u64 page, bool contiguous, u32 cache, u64 *token) {
    CHECK(false); /* The caller supplied prepared pages. */
    return NV_RS_STATUS_NO_MEMORY;
}
static int nv_rs_rmapi_has_pending_dma_unmap_budget_locked(struct nv_rs_rmapi_alloc *alloc,
                                                           u64 start, u64 count, size_t *budget) {
    CHECK(ledger_held && *budget && !start && count == PAGE_COUNT);
    return pending_late;
}
static void nv_rs_alloc_reg_uncharge_extra(u64 pages, bool pinned) {
    returned_extra += pages;
    if (require_publication) {
        CHECK(charged_pages >= pages);
        charged_pages -= pages;
    }
}
static void nv_rs_alloc_reg_return_map_charge(u64 token, u64 pages, bool pinned) {
    returned_reserved += pages;
    if (require_publication) {
        CHECK(token == large.token && charged_pages >= pages);
        if (large.refs)
            record_charge += pages;
        else
            charged_pages -= pages;
    }
}
#define min(a, b) ((a) < (b) ? (a) : (b))
#define struct_size(ptr, member, count) (sizeof(*(ptr)) + sizeof(*(ptr)->member) * (count))
static int nv_rs_rmapi_has_pending_dma_unmap_locked(struct nv_rs_rmapi_alloc *alloc, u64 start, u64 count) {
    CHECK(ledger_held && alloc == &semaphore && start == 0 && count == 1);
    return 0;
}
static u32 nv_rs_rmapi_dma_can_admit_range_budget_locked(struct nv_rs_rmapi_alloc *alloc,
        void *exclude, u64 start, u64 count, bool bounce, size_t *budget) {
    CHECK(ledger_held && alloc == &large && !start && count == PAGE_COUNT && *budget);
    ++admissions;
    return reject_admission ? NV_RS_STATUS_NOT_SUPPORTED : 0;
}
static void nv_rs_dma_check_needs_sync(void *dm, void *vp) {
    struct nv_rs_dma_check_ctx *ctx = vp;
    CHECK(dm == &map && ctx->alloc == &large && ctx->length == PAGE_COUNT * (u64)PAGE_SIZE);
    for (unsigned int i = 0; i < PAGE_COUNT; ++i)
        page_step();
    ctx->needs_sync = bounce_map;
}
static void nv_rs_dma_reg_for_each_alloc(struct nv_rs_rmapi_alloc *alloc,
                                       void (*check)(void *, void *), void *ctx) {
    CHECK(ledger_held && alloc == &semaphore);
}
static int nv_rs_rmapi_has_bounced_alias_locked(struct nv_rs_rmapi_alloc *alloc, u64 off, u64 size) {
    CHECK(ledger_held && alloc == &semaphore && off == 0 && size == 8);
    return 0;
}
static void *nv_rs_rmapi_kernel_map_pages(struct nv_rs_rmapi_alloc *alloc) {
    CHECK(alloc == &semaphore);
    return &sem_value;
}
static u64 cmpxchg64(u64 *ptr, u64 expected, u64 desired) {
    u64 old = *ptr;
    if (old == expected)
        *ptr = desired;
    return old;
}
"""

DEFERRED_STUBS = r"""
struct nv_rs_ext_release_work { int work; };
static void *nv_rs_ext_release_wq;
static unsigned int nv_rs_rmapi_total_atomic_pins;
static struct nv_rs_rmapi_sysmem_pending *nv_rs_rmapi_sysmem_inflight;
static unsigned int nv_rs_rmapi_sysmem_epoch, wakes;
#define atomic64_inc(p) (++*(p))
#define wake_up_all(wait) (++wakes)
#define queue_work(...) CHECK(false)
#define nv_rs_ext_release_work_fn(...) CHECK(false)
#define nv_rs_rmapi_release_charge(...) CHECK(false)
#define nv_rs_rmapi_uncharge_extra(...) CHECK(false)
#define nv_rs_rmapi_discard_prepared_pages(...) CHECK(false)
static void nv_rs_rmapi_alloc_unmap_dma(struct nv_rs_rmapi_alloc *alloc) {
    CHECK(!ledger_held && alloc == &large && !map.sg_mapped);
}
"""

POST = r"""
static bool mapped, needs_sync, opt_in;
static u32 status;
static void *mapper(void *unused) {
    nv_rs_rmapi_alloc_lock_acquire();
    status = run_map(&large, &map, opt_in, &mapped, &needs_sync);
    if (!status)
        nv_rs_rmapi_alloc_lock_release();
    else
        CHECK(!ledger_held);
    return NULL;
}
static void reset(void) {
    large = (struct nv_rs_rmapi_alloc){ .count = PAGE_COUNT, .token = 17, .refs = 1 };
    semaphore = (struct nv_rs_rmapi_alloc){ .count = 1, .token = 18, .writable = true };
    gpu = (struct device){ .live = true, .refs = 1 };
    map = (struct nv_rs_rmapi_dma_map){ .count = PAGE_COUNT, .alloc_token = 17, .gpu_id = 7, .dev = &gpu };
    paused = progress = pause_map = fail_map = bounce_map = reject_admission = false;
    lose_device = false;
    pending_late = 0;
    first_wanted = 0;
    pages_wanted = PAGE_COUNT;
    mapped = needs_sync = false;
    opt_in = true;
    total_steps = held_steps = destroyed = refunded = discards = admissions = 0;
    require_publication = published = false;
    charged_pages = record_charge = returned_extra = returned_reserved = 0;
    sem_value = 10;
}
static void interleave(bool free_buffer) {
    pthread_t thread;
    u64 previous = 0;
    reset();
    pause_map = true;
    CHECK(!pthread_create(&thread, NULL, mapper, NULL));
    CHECK(!pthread_mutex_lock(&sync_lock));
    while (!paused)
        CHECK(!pthread_cond_wait(&sync_cond, &sync_lock));
    CHECK(held_steps == 0);
    CHECK(large.whole_map_in_flight && large.refs == 2 && gpu.held);
    CHECK(!pthread_mutex_trylock(&ledger));
    pthread_mutex_unlock(&ledger);
    CHECK(!nv_rs_rmapi_os_kernel_cmpxchg_u64(7, 18, 0, 10, 11, &previous));
    CHECK(previous == 10 && sem_value == 11);
    CHECK(duplicate_map(&large, &gpu) == NV_RS_STATUS_BUSY_RETRY);
    if (free_buffer) {
        nv_rs_rmapi_os_free_pages(large.token);
        CHECK(!destroyed && large.refs == 1);
    }
    progress = true;
    pthread_cond_broadcast(&sync_cond);
    CHECK(!pthread_mutex_unlock(&sync_lock));
    CHECK(!pthread_join(thread, NULL));
    CHECK(!large.whole_map_in_flight && !gpu.held);
    CHECK(total_steps == 4 * PAGE_COUNT && held_steps == 0);
    if (free_buffer) {
        CHECK(status == NV_RS_STATUS_INVALID_ARGUMENT && destroyed == 1 &&
              !large.refs && refunded == 1 && discards == 1 && !gpu.refs);
    } else {
        CHECK(!status && mapped && !needs_sync && large.refs == 1 && admissions == 1);
        CHECK(map.encoded[PAGE_COUNT - 1] == (0x20000000U + (PAGE_COUNT / 2 - 1) * PAGE_SIZE + 1));
    }
}
#ifdef JOINED_WIPE
static void publish_prepared(struct nv_rs_rmapi_sysmem_pending *pending) {
    u64 token = 0;
    reset();
    require_publication = true;
    large.refs = 0;
    large.token = 0;
    map.reserved = nv_rs_rmapi_dma_map_pages(PAGE_COUNT);
    map.charge = map.reserved + 2;
    charged_pages = PAGE_COUNT + map.reserved;
    nv_rs_rmapi_alloc_lock_acquire();
    CHECK(!nv_rs_rmapi_alloc_find(map.alloc_token));
    nv_rs_rmapi_alloc_lock_release();
    CHECK(!nv_rs_rmapi_take_prepared_pages(pending, PAGE_COUNT, PAGE_SIZE, false, 0, &token));
    CHECK(token == map.alloc_token && large.token == token && !pending->prepared);
    /* Model charge_map: transfer the existing reservation to the map and charge only the fresh part. */
    record_charge -= map.reserved;
    charged_pages += map.charge - map.reserved;
}
static void publish_and_cancel(void) {
    struct nv_rs_rmapi_sysmem_pending pending = {
        .plan = { .count = PAGE_COUNT, .page = PAGE_SIZE }, .prepared = &large,
    };
    pthread_t thread;
    publish_prepared(&pending);
    pause_map = true;
    CHECK(!pthread_create(&thread, NULL, mapper, NULL));
    CHECK(!pthread_mutex_lock(&sync_lock));
    while (!paused)
        CHECK(!pthread_cond_wait(&sync_cond, &sync_lock));
    CHECK(large.whole_map_in_flight && large.refs == 2);
    nv_rs_rmapi_os_free_pages(large.token);
    CHECK(!destroyed && large.refs == 1);
    progress = true;
    pthread_cond_broadcast(&sync_cond);
    CHECK(!pthread_mutex_unlock(&sync_lock));
    CHECK(!pthread_join(thread, NULL));
    CHECK(status == NV_RS_STATUS_INVALID_ARGUMENT && !large.whole_map_in_flight);
    CHECK(!gpu.refs && !gpu.held && !large.refs && destroyed == 1 && discards == 1);
    CHECK(!charged_pages && returned_extra == 2);
    puts("PASS published preparation, in-flight free, reserved and fresh map refunds");
}

static void give_back_pending(void) {
    struct nv_rs_rmapi_sysmem_pending pending = {
        .plan = { .count = PAGE_COUNT, .page = PAGE_SIZE }, .prepared = &large, .free_key = 23,
    };
    publish_prepared(&pending);
    pending_late = 1;
    mapper(NULL);
    CHECK(status == NV_RS_STATUS_BUSY_RETRY && large.refs == 1);
    CHECK(!large.whole_map_in_flight && !gpu.refs && !gpu.held && discards == 1);
    CHECK(refunded == 1 && returned_extra == 2 && returned_reserved == map.reserved);
    CHECK(charged_pages == PAGE_COUNT + map.reserved && record_charge == charged_pages);
    nv_rs_rmapi_free_pages_deferred(large.token, &pending);
    CHECK(!large.refs && !destroyed && !pending.prepared && pending.release == &large);
    CHECK(large.deferred_charge == charged_pages && charged_pages == PAGE_COUNT + map.reserved);
    CHECK(nv_rs_rmapi_sysmem_inflight == &pending && pending.key == pending.free_key && !wakes);
    nv_rs_rmapi_finish_sysmem(&pending);
    CHECK(!pending.release && !nv_rs_rmapi_sysmem_inflight && wakes == 1);
    CHECK(destroyed == 1 && !charged_pages && returned_reserved == map.reserved);
    puts("PASS late map refund, pending give-back, and one reserved credit");
}
#endif
int main(void) {
#ifdef JOINED_WIPE
    publish_and_cancel();
    give_back_pending();
#endif
    interleave(false);
    interleave(true);
    reset();
    reject_admission = true;
    mapper(NULL);
    CHECK(status == NV_RS_STATUS_NOT_SUPPORTED && !large.whole_map_in_flight &&
          large.refs == 1 && refunded == 1 && discards == 1 && !gpu.refs);
    reset();
    fail_map = true;
    mapper(NULL);
    CHECK(!status && !mapped && !large.whole_map_in_flight && !gpu.held &&
          large.refs == 1 && total_steps == 2 * PAGE_COUNT && held_steps == 0);
    fail_map = false;
    mapper(NULL);
    CHECK(!status && mapped && !large.whole_map_in_flight);
    reset();
    bounce_map = true;
    mapper(NULL);
    CHECK(!status && mapped && needs_sync && discards == 1 && held_steps == 4 * PAGE_COUNT);
    /* One page is asked for, the whole buffer is mapped: the late check sees the whole. */
    reset();
    first_wanted = 5;
    pages_wanted = 1;
    mapper(NULL);
    CHECK(!status && mapped && admissions == 1);
    /* The card goes away, or an unmap of the same pages begins, during the map. */
    for (unsigned int lost = 0; lost < 2; ++lost) {
        reset();
        lose_device = lost;
        pending_late = !lost;
        mapper(NULL);
        CHECK(status == (lost ? NV_RS_STATUS_INVALID_ARGUMENT : NV_RS_STATUS_BUSY_RETRY));
        CHECK(!large.whole_map_in_flight && large.refs == 1 && refunded == 1 && discards == 1 &&
              !gpu.refs && !gpu.held);
    }
    /* A batch lookup whose whole map fails is charged for its page array only,
     * with the switch and without it, and gives the list back once. */
    for (unsigned int on = 0; on < 2; ++on) {
        reset();
        returned_extra = returned_reserved = 0;
        CHECK(batch_charge(&large, &map, on) == nv_rs_rmapi_dma_array_pages(PAGE_COUNT));
        CHECK(returned_extra == 0 &&
              returned_reserved == (on ? nv_rs_rmapi_dma_sg_pages(PAGE_COUNT) : 0));
    }
    reset();
    opt_in = false;
    mapper(NULL);
    CHECK(!status && mapped && !admissions && held_steps == 4 * PAGE_COUNT);
    reset();
    gpu.held = true;
    mapper(NULL);
    CHECK(!status && mapped && gpu.held && held_steps == 4 * PAGE_COUNT);
    puts("PASS semaphore during first map: 262144 modeled steps, 0 under page-list lock");
    puts("PASS same-buffer retry, deferred free, partial failure, re-admission, bounce, switch, device lock");
}
"""

DESTROY_PTR = ("nv_rs_rmapi_alloc_destroy_deferred(ptr, charge, pending);"
               if "nv_rs_rmapi_free_pages_deferred" in SOURCE.read_text()
               else "nv_rs_rmapi_alloc_destroy(ptr, charge);")

MUTATIONS = (
    ("skip the allocation reference", "if (!nv_rs_alloc_reg_retain(token)) {", "if (false) {"),
    ("skip the in-flight mark", "alloc->whole_map_in_flight = true;", "alloc->whole_map_in_flight = false;"),
    ("leave the mark after a failed map", "alloc->whole_map_in_flight = false;",
     "if (*mapped) alloc->whole_map_in_flight = false;"),
    ("free the referenced backing", "if (destroy)\n        "+DESTROY_PTR, "if (ptr)\n        "+DESTROY_PTR),
    ("skip late admission", "rc = nv_rs_rmapi_dma_can_admit_range_budget_locked(alloc, NULL, req_start, req_count,",
     "rc = 0 * nv_rs_rmapi_dma_can_admit_range_budget_locked(alloc, NULL, req_start, req_count,"),
    ("allow speculative CPU sync", "alloc->pages, DMA_ATTR_SKIP_CPU_SYNC);", "alloc->pages, 0);"),
)


def program(source, mutation=None):
    whole = function(source, "nv_rs_rmapi_dma_map_whole")
    free = function(source, "nv_rs_rmapi_os_free_pages")
    cas = function(source, "nv_rs_rmapi_os_kernel_cmpxchg_u64")
    common = [whole, cas]
    if "nv_rs_rmapi_free_pages_deferred" in source:
        common += ["#define JOINED_WIPE 1"]
        for name in ("nv_rs_rmapi_sysmem_plan", "nv_rs_rmapi_sysmem_pending"):
            common.append(re.search(rf"^struct {name} \{{.*?^\}};", source, re.M | re.S).group())
        common += [DEFERRED_STUBS, "static u64 nv_rs_rmapi_dma_map_pages(u64 count);"]
        common.extend(function(source, name) for name in (
            "nv_rs_rmapi_link_sysmem_locked", "nv_rs_rmapi_alloc_destroy_deferred",
            "nv_rs_rmapi_alloc_destroy", "nv_rs_rmapi_free_pages_deferred", "nv_rs_rmapi_finish_sysmem",
            "nv_rs_rmapi_publish_pages", "nv_rs_rmapi_take_prepared_pages",
        ))
    else:
        common.insert(0, "#define nv_rs_rmapi_alloc_destroy nv_rs_rmapi_alloc_destroy_pages")
    common.append(free)
    common.append(function(source, "nv_rs_rmapi_dma_map_free_locked"))
    if "nv_rs_rmapi_try_whole_map_locked" in source:
        common.extend(function(source, name) for name in (
            "nv_rs_rmapi_dma_unmap_whole_discard", "nv_rs_rmapi_whole_map_needs_sync",
            "nv_rs_rmapi_try_whole_map_locked", "nv_rs_rmapi_dma_array_pages",
            "nv_rs_rmapi_dma_sg_pages", "nv_rs_rmapi_dma_map_pages", "nv_rs_rmapi_dma_refund_sg_locked",
        ))
        batch = function(source, "nv_rs_rmapi_os_page_dma_batch")
        charge = batch[batch.index("map_pages = try_unlock ?"):]
        refund = batch[batch.index("        if (!dm->sg_mapped) {"):]
        accounts = (charge[:charge.index(";") + 1] + "\n    dm->charge = dm->reserved = map_pages;\n"
                    + refund[:refund.index("\n        }") + len("\n        }")])
        guards = []
        for name in ("nv_rs_rmapi_os_page_dma", "nv_rs_rmapi_os_page_dma_batch"):
            body = function(source, name)
            guard = body[body.index("        if (alloc->whole_map_in_flight) {"):]
            guards.append(guard[:guard.index("\n        }") + len("\n        }")])
            assert body.index("nv_rs_rmapi_try_whole_map_locked(") < body.index("nv_rs_dma_reg_insert(")
        assert guards[0] == guards[1]
        duplicate = guards[0]
        mapper = "return nv_rs_rmapi_try_whole_map_locked(alloc, dm, first_wanted, pages_wanted, &budget, opt_in, mapped, sync);"
    else:
        duplicate = ""
        mapper = "*mapped = nv_rs_rmapi_dma_map_whole(dm, alloc->pages); return 0;"
        accounts = ""
    code = "\n".join(common)
    if mutation:
        _, old, new = mutation
        assert code.count(old) == 1, old
        code = code.replace(old, new)
    wrappers = """
static u32 duplicate_map(struct nv_rs_rmapi_alloc *alloc, struct device *dev) {
    nv_rs_rmapi_alloc_lock_acquire();
    ++dev->refs;
""" + duplicate + """
    nv_rs_rmapi_alloc_lock_release();
    put_device(dev);
    return 0;
}
static u32 run_map(struct nv_rs_rmapi_alloc *alloc, struct nv_rs_rmapi_dma_map *dm,
                   bool opt_in, bool *mapped, bool *sync) {
    size_t budget = 100;
""" + mapper + """
}
static u64 batch_charge(struct nv_rs_rmapi_alloc *alloc, struct nv_rs_rmapi_dma_map *dm, bool try_unlock) {
    u64 map_pages;
    """ + accounts + """
    return dm->charge;
}
"""
    return PRE + code + wrappers + POST


def run(source, mutation=None):
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "page-map"
        subprocess.run(
            [os.environ.get("CC", "cc"), "-pthread", "-std=c11", "-x", "c", "-", "-o", str(exe)],
            input=program(source, mutation), text=True, timeout=30, check=True,
        )
        return subprocess.run([exe], capture_output=True, text=True, timeout=10)


class TestPageMap(unittest.TestCase):
    def test_map(self):
        result = run(SOURCE.read_text())
        self.assertEqual(result.returncode, 0, result.stderr)
        print(result.stdout.strip())


if __name__ == "__main__":
    if "--mutate" in sys.argv:
        source = SOURCE.read_text()
        joined_mutations = (
            ("omit the reserved-map refund after prepared backing is published",
             "nv_rs_alloc_reg_return_map_charge(alloc_token, reserved, user_pinned);",
             "(void)reserved;"),
            ("omit the fresh-map refund on the same error path",
             "nv_rs_alloc_reg_uncharge_extra((charge - reserved) + index_charge, user_pinned);",
             "(void)index_charge;"),
            ("leave both the pending request and token owning the same prepared pages",
             "pending->prepared = NULL;", "(void)pending;"),
            ("credit the map reservation twice",
             "nv_rs_alloc_reg_return_map_charge(alloc_token, reserved, user_pinned);",
             "nv_rs_alloc_reg_return_map_charge(alloc_token, 2 * reserved, user_pinned);"),
            ("release immediately despite a pending request",
             "if (pending && !user_pinned && !alloc->coherent_cpu && !alloc->kms_pages) {",
             "if (false) {"),
            ("drop the queued charge before finishing the pending request",
             "nv_rs_rmapi_alloc_destroy_pages(alloc, alloc->deferred_charge);",
             "nv_rs_rmapi_alloc_destroy_pages(alloc, 0);"),
        ) if "nv_rs_rmapi_free_pages_deferred" in source else ()
        for mutation in MUTATIONS + joined_mutations:
            result = run(source, mutation)
            assert result.returncode == 1 and "check at" in result.stderr, result
            print(f"caught {mutation[0]} ({result.stderr.strip()})")
    else:
        unittest.main()
