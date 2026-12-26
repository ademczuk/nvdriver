"""Exercise the RM allocator and ioctl handoff with instrumented 4 KiB pages."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("X56_TREE", Path(__file__).resolve().parents[2]))
SOURCE = ROOT / "kernel-open/nvidia/rmapi_node.c"


def definition(source, name):
    return re.search(rf"^\w[^;{{\n]*\b{name}\([^;{{]*\)\n\{{.*?^\}}",
                     source, re.M | re.S).group()


FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef _Atomic uint64_t atomic64_t;

typedef unsigned gfp_t;
#define PAGE_SHIFT 12
#define PAGE_SIZE (1u << PAGE_SHIFT)
#define GFP_KERNEL 0u
#define GFP_KERNEL_ACCOUNT 0u
#define __GFP_ZERO 1u
#define __GFP_NORETRY 2u
#define __GFP_NOWARN 4u
#define MAX_PAGE_ORDER 10u
#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))
#define min_t(type, a, b) ((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define max_t(type, a, b) ((type)(a) > (type)(b) ? (type)(a) : (type)(b))
#define struct_size(object, member, count) (sizeof(*(object)) + (count) * sizeof(*(object)->member))
#define kvmalloc(size, flags) malloc(size)
#define kvfree free
#define NV_RS_STATUS_INVALID_ARGUMENT 0x1f
#define NV_RS_STATUS_NO_MEMORY 0x51
#define NV_RS_STATUS_NOT_SUPPORTED 0x56
#define DUPLICATE 0x19
#define NOT_FOUND 0x57
#define ERESTARTSYS 512
#define HZ 1000
#define jiffies ticks()
#define current 0
#define ATOMIC64_INIT(n) (n)
#define DECLARE_WAIT_QUEUE_HEAD(name) pthread_cond_t name = PTHREAD_COND_INITIALIZER
#define atomic64_read(p) atomic_load(p)
#define atomic64_inc(p) atomic_fetch_add(p, 1)
#define pr_warn_ratelimited(...) ((void)0)

struct task_file { void *private_data; };
struct nv_rs_rmapi_file { u64 owner; struct task_file *control; };
struct page { bool clean, released; u32 kind; struct batch *batch; };
struct batch { unsigned remaining; struct page pages[]; };
struct nv_rs_rmapi_alloc {
    u64 token, count, deferred_charge;
    u32 cache;
    bool writable, contiguous, kernel_uc, kernel_wc;
    bool user_pinned, external_dma, kms_pages;
    u64 atomic_pin_count, sorted_pfns_charge, sorted_pfn_count;
    void *coherent_cpu, *external_dma_addrs, *sorted_pfns;
    struct nv_rs_ext_release_work *external_rel_work;
    struct nv_rs_rmapi_alloc *deferred_next;
    struct page *pages[];
};
enum nv_rs_pool_kind { NV_RS_POOL_NONE, NV_RS_POOL_WB, NV_RS_POOL_PAT };
static pthread_mutex_t nv_rs_rmapi_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t nv_rs_rmapi_alloc_lock = PTHREAD_MUTEX_INITIALIZER;
#define nv_rs_rmapi_alloc_lock_acquire() mutex_lock(&nv_rs_rmapi_alloc_lock)
#define nv_rs_rmapi_alloc_lock_release() mutex_unlock(&nv_rs_rmapi_alloc_lock)
static pthread_mutex_t wait_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t step_wait = PTHREAD_COND_INITIALIZER;
static _Thread_local bool held, signalled, killed, pause_on_first, pause_free;
static _Thread_local unsigned fail_after, calls, signal_every;
static _Thread_local u64 wiped, wiped_locked, freed_locked, allocated;
static _Atomic unsigned long long resident;
static _Atomic bool kill_during_alloc, fail_insert;
static bool blocked, release_block, observed_wait, request_finished;
static u64 reserved, live_charge, ceiling, claim, next_token;
static u64 nv_rs_pool_claims[3], nv_rs_pool_credit[3];
static struct nv_rs_rmapi_alloc *records[8];
static struct page *wb_pool[65536];
static unsigned wb_count;
static struct page *wc_pool[512];
static unsigned wc_count;
static void *nv_rs_rmapi_state;

static unsigned long ticks(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return now.tv_sec * HZ + now.tv_nsec / (1000000000 / HZ);
}

static void mutex_lock(pthread_mutex_t *mu)
{
    assert(!pthread_mutex_lock(mu));
    if (mu == &nv_rs_rmapi_lock) {
        assert(!held);
        held = true;
    }
}

static void mutex_unlock(pthread_mutex_t *mu)
{
    if (mu == &nv_rs_rmapi_lock) {
        assert(held);
        held = false;
    }
    assert(!pthread_mutex_unlock(mu));
}

static int nv_rs_rmapi_lock_acquire_interruptible(void)
{
    if (signalled || killed)
        return -ERESTARTSYS;
    mutex_lock(&nv_rs_rmapi_lock);
    return 0;
}

#define nv_rs_rmapi_lock_acquire() mutex_lock(&nv_rs_rmapi_lock)
#define signal_pending(task) (signalled || killed)
#define fatal_signal_pending(task) (killed)
#define lt_finish() ((void)0)
#define lt_ioctl(...) ((void)0)
#define lt_wipe_begin() (0u)
#define lt_wipe_end(start) ((void)(start))

static void wake_up_all(pthread_cond_t *queue)
{
    mutex_lock(&wait_lock);
    pthread_cond_broadcast(queue);
    mutex_unlock(&wait_lock);
}

#define wait_event_interruptible_timeout(queue, condition, duration) ({ \
    long result_ = (duration); \
    struct timespec until_; \
    clock_gettime(CLOCK_REALTIME, &until_); \
    until_.tv_sec += result_ / HZ + 1; \
    assert(!held); \
    mutex_lock(&wait_lock); \
    observed_wait = true; \
    pthread_cond_broadcast(&step_wait); \
    while (!(condition) && !signalled) { \
        if (pthread_cond_timedwait(&(queue), &wait_lock, &until_) == ETIMEDOUT) { \
            result_ = 0; \
            break; \
        } \
    } \
    mutex_unlock(&wait_lock); \
    signalled ? -ERESTARTSYS : result_; \
})

static void account_wipe(struct page *page)
{
    wiped += PAGE_SIZE;
    if (held)
        wiped_locked += PAGE_SIZE;
    page->clean = true;
}

static struct page *alloc_pages(gfp_t flags, unsigned order)
{
    unsigned count = 1u << order;
    struct batch *batch;

    if (++calls == 1 && pause_on_first) {
        assert(!held);
        mutex_lock(&wait_lock);
        blocked = true;
        pthread_cond_broadcast(&step_wait);
        while (!release_block)
            pthread_cond_wait(&step_wait, &wait_lock);
        mutex_unlock(&wait_lock);
    }
    if (fail_after && calls >= fail_after)
        return NULL;
    batch = calloc(1, sizeof(*batch) + count * sizeof(*batch->pages));
    assert(batch);
    batch->remaining = count;
    allocated += count;
    assert(atomic_fetch_add(&resident, count) + count <= ceiling);
    for (unsigned i = 0; i < count; ++i) {
        batch->pages[i].batch = batch;
        if (flags & __GFP_ZERO)
            account_wipe(&batch->pages[i]);
    }
    if (kill_during_alloc)
        killed = true;
    if (signal_every && calls % signal_every == 0)
        signalled = true;
    return batch->pages;
}

#define alloc_page(flags) alloc_pages(flags, 0)
#define split_page(head, order) ((void)(head), (void)(order))
#define clear_highpage(page) account_wipe(page)

static unsigned get_order(u64 bytes)
{
    unsigned order = 0;
    while ((PAGE_SIZE << order) < bytes)
        ++order;
    return order;
}

static void __free_page(struct page *page)
{
    if (pause_free) {
        assert(!held);
        pause_free = false;
        mutex_lock(&wait_lock);
        blocked = true;
        pthread_cond_broadcast(&step_wait);
        while (!release_block)
            pthread_cond_wait(&step_wait, &wait_lock);
        mutex_unlock(&wait_lock);
    }
    assert(!page->released);
    assert(!page->kind); /* the kernel gets back only pages with the ordinary cache kind */
    page->released = true;
    if (held)
        freed_locked++;
    atomic_fetch_sub(&resident, 1);
    if (!--page->batch->remaining)
        free(page->batch);
}

static void nv_rs_rmapi_free_page_array(struct page **pages, u64 count)
{
    for (u64 i = 0; i < count; ++i)
        __free_page(pages[i]);
}

static pthread_mutex_t nv_rs_sysmem_pool_lock = PTHREAD_MUTEX_INITIALIZER;
static u64 nv_rs_sysmem_pool_len(void) { return wb_count; }
static u32 nv_rs_sysmem_pool_pop_batch(struct page **pages, u32 limit)
{
    u32 count = min_t(u32, wb_count, limit);
    for (u32 i = 0; i < count; ++i)
        pages[i] = wb_pool[--wb_count];
    return count;
}
static bool nv_rs_pat_wc_supported(void) { return true; }
static bool nv_rs_pat_pool_can_reuse(u64 n, u64 claimed) { return wc_count >= n + claimed; }
static u64 nv_rs_pat_pool_pop_pages(struct page **p, u64 n, enum nv_rs_pool_kind kind, u64 *local)
{
    u64 count = 0;
    assert(!*local); /* the cases below ask for more than the pool holds: no claim */
    while (count < n && wc_count)
        p[count++] = wc_pool[--wc_count];
    return count;
}
static u64 nv_rs_rmapi_total_pool_pages(void) { return wb_count + wc_count; }
static u64 nv_rs_alloc_reg_pool_claim(void) { return claim; }
static void nv_rs_alloc_reg_pool_popped(u64 n) { assert(claim >= n); claim -= n; }
static u64 nv_rs_rmapi_total_max_pages(void) { return ceiling; }
static u64 nv_rs_rmapi_memory_max_pages(void) { return ceiling; }
static u64 nv_rs_rmapi_dma_map_pages(u64 n) { return n / 512 + 1; }
static bool nv_rs_alloc_reg_reserve(u64 n, bool user, bool reuse, u64 pool, u64 total, u64 max)
{
    u64 credit = reuse ? n : 0;
    if (live_charge + reserved + pool - claim + n - credit > max)
        return false;
    reserved += n;
    claim += credit;
    return true;
}
static bool nv_rs_alloc_reg_reserve_map(u64 n, bool user, u64 pool, u64 total, u64 max)
{
    return nv_rs_alloc_reg_reserve(n, user, false, pool, total, max);
}
static void nv_rs_alloc_reg_unreserve(u64 n, bool user) { assert(reserved >= n); reserved -= n; }
#define nv_rs_alloc_reg_unreserve_map nv_rs_alloc_reg_unreserve
static bool nv_rs_rmapi_pool_fit_memory_max(u64 n, u64 map, bool reuse) { return false; }
static bool nv_rs_rmapi_pool_fit_fresh(u64 n, bool user) { return false; }
static int change_kind(struct page **p, u64 n, u32 kind)
{
    for (u64 i = 0; i < n; ++i) {
        assert(!p[i]->kind);
        p[i]->kind = kind;
    }
    return 0;
}
static int nv_rs_sysmem_make_wc(struct page **p, u64 n) { return change_kind(p, n, 2); }
static int nv_rs_sysmem_make_uncached(struct page **p, u64 n) { return change_kind(p, n, 1); }
static bool nv_rs_sysmem_may_release(struct page **p, u64 n, bool uc)
{
    for (u64 i = 0; uc && i < n; ++i)
        p[i]->kind = 0;
    return true;
}

static bool nv_rs_alloc_reg_insert(void *pointer, u64 n, u64 charge, u64 map, bool user, u64 *token)
{
    struct nv_rs_rmapi_alloc *alloc = pointer;
    assert(held);
    for (u64 i = 0; i < n; ++i)
        assert(alloc->pages[i]->clean && alloc->pages[i]->kind == alloc->cache);
    if (fail_insert)
        return false;
    assert(reserved >= charge + map);
    for (unsigned i = 0; i < ARRAY_SIZE(records); ++i) {
        if (!records[i]) {
            reserved -= charge + map;
            live_charge += charge + map;
            records[i] = alloc;
            *token = ++next_token;
            return true;
        }
    }
    abort();
}

static bool nv_rs_alloc_reg_mark_freed_and_put(u64 token, void **out, u64 *charge)
{
    for (unsigned i = 0; i < ARRAY_SIZE(records); ++i) {
        if (records[i] && records[i]->token == token) {
            *out = records[i];
            *charge = records[i]->count + nv_rs_rmapi_dma_map_pages(records[i]->count);
            records[i] = NULL;
            return true;
        }
    }
    return false;
}

static void nv_rs_rmapi_alloc_unmap(struct nv_rs_rmapi_alloc *alloc) {}
static void nv_rs_rmapi_alloc_destroy_pages(struct nv_rs_rmapi_alloc *alloc, u64 charge)
{
    nv_rs_sysmem_may_release(alloc->pages, alloc->count, alloc->kernel_uc);
    nv_rs_rmapi_free_page_array(alloc->pages, alloc->count);
    free(alloc);
    mutex_lock(&nv_rs_rmapi_alloc_lock);
    assert(live_charge >= charge);
    live_charge -= charge;
    mutex_unlock(&nv_rs_rmapi_alloc_lock);
}
#ifndef PATCHED
static void nv_rs_rmapi_alloc_destroy(struct nv_rs_rmapi_alloc *alloc, u64 charge)
{
    nv_rs_rmapi_alloc_destroy_pages(alloc, charge);
}
#endif
"""

PATCHED_FIXTURE = r"""
struct nv_rs_ext_release_work { int work; };
static void *nv_rs_ext_release_wq;
static u64 nv_rs_rmapi_total_atomic_pins;
#define queue_work(wq, work) abort()
#define nv_rs_ext_release_work_fn(work) abort()
#define nv_rs_rmapi_release_charge(charge, pinned) abort()
#define nv_rs_rmapi_uncharge_extra(charge, pinned) abort()
static void nv_rs_rmapi_alloc_unmap_dma(struct nv_rs_rmapi_alloc *alloc) { assert(held); }

static u32 nv_rs_layout_u32(const u8 *ptr)
{
    u32 value;
    memcpy(&value, ptr, sizeof(value));
    return value;
}

static u64 published_token;
static _Thread_local u32 planned_cache;
static void nv_rs_rmapi_plan_sysmem(void *node, u64 owner, bool admin, bool control_node,
                                   u32 cmd, u8 *top, size_t size, u8 *params,
                                   size_t len, struct nv_rs_rmapi_sysmem_plan *plan)
{
    assert(held);
    if (owner == 1 && !published_token) {
        memcpy(&plan->count, params, sizeof(plan->count));
        plan->page = PAGE_SIZE;
        plan->cache = planned_cache;
        plan->contiguous = false;
    }
}
"""

CASES = r"""
#ifndef PATCHED
static u64 published_token;
#endif

struct request {
    u64 count, owner, token;
    bool enabled, refuse, pause, mismatch, other_cache, twice;
    u32 cache;
    unsigned oom;
    int result;
    u64 wiped, locked, freed, alloc;
};

static void run_request(struct request *req)
{
    bool enabled = req->enabled;
    int status;
    u32 top[14] = { 1, 2, 3, 0x3e };
    struct nv_rs_rmapi_file context = { .owner = req->owner ? req->owner : 1 };
#ifdef PATCHED
    struct nv_rs_rmapi_sysmem_pending pending = {0};
#endif
    signalled = killed = false;
    pause_on_first = req->pause;
    wiped = wiped_locked = freed_locked = allocated = calls = 0;
    fail_after = req->oom;
    mutex_lock(&nv_rs_rmapi_lock);
#ifdef PATCHED
    if (enabled) {
        planned_cache = req->cache;
        status = nv_rs_rmapi_preflight_sysmem(&pending, &context, false, true, 0x27,
                            (u8 *)top, sizeof(top), (u8 *)&req->count, sizeof(req->count));
        if (status) {
            assert(!held);
            goto out;
        }
        assert(held);
    }
#endif
    if (context.owner != 1 || req->refuse)
        status = NOT_FOUND;
    else if (published_token)
        status = DUPLICATE;
    else {
#ifdef PATCHED
        if (enabled)
            status = nv_rs_rmapi_take_prepared_pages(&pending, req->count + req->mismatch, PAGE_SIZE,
                                                     false, (req->cache + req->other_cache) % 3, &req->token);
        else
#endif
            status = nv_rs_rmapi_os_alloc_pages(req->count, PAGE_SIZE, false, req->cache, &req->token);
        if (!status)
            published_token = req->token;
#ifdef PATCHED
        if (req->twice) {
            u64 second;
            assert(!status);
            /* one preparation serves one allocation: a second one gets nothing, and never the same pages */
            assert(nv_rs_rmapi_take_prepared_pages(&pending, req->count, PAGE_SIZE, false, req->cache, &second)
                   == NV_RS_STATUS_NO_MEMORY);
        }
#endif
    }
    mutex_unlock(&nv_rs_rmapi_lock);
#ifdef PATCHED
out:
    if (enabled)
        nv_rs_rmapi_finish_sysmem(&pending);
#endif
    req->result = status;
    req->wiped = wiped;
    req->locked = wiped_locked;
    req->freed = freed_locked;
    req->alloc = allocated;
}

static void free_request(struct request *req)
{
#ifdef PATCHED
    struct nv_rs_rmapi_sysmem_pending pending = { .free_key = (1ULL << 32) | 3 };
#endif
    freed_locked = 0;
    mutex_lock(&nv_rs_rmapi_lock);
    assert(published_token == req->token);
    published_token = 0;
#ifdef PATCHED
    if (req->enabled)
        nv_rs_rmapi_free_pages_deferred(req->token, &pending);
    else
#endif
        nv_rs_rmapi_os_free_pages(req->token);
    mutex_unlock(&nv_rs_rmapi_lock);
#ifdef PATCHED
    if (req->enabled)
        nv_rs_rmapi_finish_sysmem(&pending);
#endif
    assert(freed_locked == (req->enabled ? 0 : req->count));
    mutex_lock(&nv_rs_rmapi_lock);
    nv_rs_rmapi_os_free_pages(req->token);
    mutex_unlock(&nv_rs_rmapi_lock);
    assert(freed_locked == (req->enabled ? 0 : req->count));
    assert(!reserved && !live_charge && !resident && !claim);
}

static int bytes(void)
{
    int mismatch = 0;
    for (u64 n = 65536; n >= 16384; n /= 4) {
        struct request off = { .count = n };
        struct request on = { .count = n, .enabled = true };
        ceiling = n + nv_rs_rmapi_dma_map_pages(n);
        run_request(&off);
        assert(!off.result && off.alloc == n && off.wiped == n * PAGE_SIZE);
        assert(off.locked == off.wiped);
        free_request(&off);
        run_request(&on);
        assert(!on.result && on.alloc == n && on.wiped == off.wiped);
        printf("%llu MiB: off=%llu on=%llu bytes wiped with node mutex held\n",
               (unsigned long long)(n * PAGE_SIZE >> 20), (unsigned long long)off.locked,
               (unsigned long long)on.locked);
        mismatch |= on.locked != 0;
        if (on.locked)
            on.enabled = false;
        free_request(&on);
    }
    return mismatch;
}

#ifdef PATCHED
static void *thread_request(void *arg)
{
    run_request(arg);
    mutex_lock(&wait_lock);
    request_finished = true;
    pthread_cond_broadcast(&step_wait);
    mutex_unlock(&wait_lock);
    return NULL;
}

static void failures(void)
{
    struct request req = { .count = 2048, .enabled = true };
    ceiling = req.count + nv_rs_rmapi_dma_map_pages(req.count);
    req.owner = 2;
    run_request(&req);
    assert(req.result == NOT_FOUND && !req.alloc && !resident && !reserved);
    req.owner = 1;
    req.refuse = true;
    run_request(&req);
    assert(req.result == NOT_FOUND && req.alloc == req.count && !req.freed && !resident && !reserved);
    req.refuse = false;
    req.mismatch = true;
    run_request(&req);
    assert(req.result == NV_RS_STATUS_NO_MEMORY && req.alloc == req.count && !resident && !reserved);
    req.mismatch = false;
    fail_insert = true;
    run_request(&req);
    assert(req.result == NV_RS_STATUS_NO_MEMORY && req.alloc == req.count && !req.freed);
    assert(!resident && !reserved && !live_charge);
    fail_insert = false;
    req.oom = 3;
    run_request(&req);
    assert(req.result == NV_RS_STATUS_NO_MEMORY && req.alloc == 1024 && !req.freed);
    assert(!resident && !reserved && !live_charge);
    req.oom = 0;
    kill_during_alloc = true;
    run_request(&req);
    assert(req.result == -ERESTARTSYS && req.alloc == 512 && !req.freed);
    assert(!resident && !reserved && !live_charge);
    kill_during_alloc = false;
    ceiling = req.count + nv_rs_rmapi_dma_map_pages(req.count) - 1;
    run_request(&req);
    assert(req.result == NV_RS_STATUS_NO_MEMORY && !req.alloc && !resident && !reserved);
}

/* A program with a timer (a profiler): the handler runs on the way back to user space and
 * clears the signal, then the ioctl starts again. The wipe is longer than the timer. */
static void timer_signals(void)
{
    for (unsigned every = 1; every <= 32; every *= 2) {
        struct request req = { .count = 16384, .enabled = true };
        unsigned turns = 0;
        u64 all = 0;

        ceiling = req.count + nv_rs_rmapi_dma_map_pages(req.count);
        signal_every = every;
        do {
            run_request(&req);
            all += req.wiped;
        } while (req.result == -ERESTARTSYS && ++turns < 20);
        signal_every = 0;
        if (req.result || turns) {
            fprintf(stderr, "signal every %u chunks: result %d after %u restarts, %llu MiB wiped for 64\n",
                    every, req.result, turns, (unsigned long long)(all >> 20));
            exit(3);
        }
        assert(all == req.count * PAGE_SIZE && req.alloc == req.count && !req.locked);
        free_request(&req);
    }
}

static void contenders(void)
{
    struct request first = { .count = 2048, .enabled = true, .pause = true };
    struct request second = { .count = 2048, .enabled = true };
    pthread_t a, b;
    ceiling = first.count + nv_rs_rmapi_dma_map_pages(first.count);
    assert(!pthread_create(&a, NULL, thread_request, &first));
    mutex_lock(&wait_lock);
    while (!blocked)
        pthread_cond_wait(&step_wait, &wait_lock);
    mutex_unlock(&wait_lock);
    assert(!pthread_create(&b, NULL, thread_request, &second));
    mutex_lock(&wait_lock);
    while (!observed_wait && !request_finished)
        pthread_cond_wait(&step_wait, &wait_lock);
    assert(observed_wait);
    release_block = true;
    pthread_cond_broadcast(&step_wait);
    mutex_unlock(&wait_lock);
    assert(!pthread_join(a, NULL) && !pthread_join(b, NULL));
    assert(!first.result && second.result == DUPLICATE && !second.alloc);
    free_request(&first);
    assert(!nv_rs_rmapi_sysmem_inflight);
}

static void *thread_free(void *arg)
{
    struct request *req = arg;
    u32 top[4] = { 1, 2, 3, 0 };
    struct nv_rs_rmapi_sysmem_pending pending = {
        .free_key = nv_rs_rmapi_sysmem_free_key(0x29, (u8 *)top, sizeof(top)),
    };

    mutex_lock(&nv_rs_rmapi_lock);
    published_token = 0;
    nv_rs_rmapi_free_pages_deferred(req->token, &pending);
    nv_rs_rmapi_free_pages_deferred(req->token, &pending);
    mutex_unlock(&nv_rs_rmapi_lock);
    pause_free = true;
    nv_rs_rmapi_finish_sysmem(&pending);
    return NULL;
}

static void reuse_freed_handle(void)
{
    struct request first = { .count = 2048, .enabled = true };
    struct request second = { .count = 2048, .enabled = true };
    pthread_t a, b;

    ceiling = first.count + nv_rs_rmapi_dma_map_pages(first.count);
    blocked = release_block = observed_wait = request_finished = false;
    run_request(&first);
    assert(!first.result);
    assert(!pthread_create(&a, NULL, thread_free, &first));
    mutex_lock(&wait_lock);
    while (!blocked)
        pthread_cond_wait(&step_wait, &wait_lock);
    mutex_unlock(&wait_lock);
    assert(!pthread_create(&b, NULL, thread_request, &second));
    mutex_lock(&wait_lock);
    while (!observed_wait && !request_finished)
        pthread_cond_wait(&step_wait, &wait_lock);
    assert(observed_wait);
    release_block = true;
    pthread_cond_broadcast(&step_wait);
    mutex_unlock(&wait_lock);
    assert(!pthread_join(a, NULL) && !pthread_join(b, NULL));
    assert(!second.result && second.token != first.token);
    free_request(&second);
}

/* A program gets the cache kind it asked for, on fresh pages and on pages of the write-combined pool;
 * a refused, a half prepared and a mismatched request gives every page back as the kernel gave it. */
static void cache_kinds(void)
{
    for (u32 cache = 0; cache < 3; ++cache) {
        for (unsigned way = 0; way < 5; ++way) {
            struct request req = { .count = 2048, .enabled = true, .cache = cache, .refuse = way == 1,
                                   .other_cache = way == 2, .oom = way == 3 ? 3 : 0, .twice = way == 4 };
            unsigned pooled = cache == 2 ? ARRAY_SIZE(wc_pool) : 0;

            ceiling = req.count + pooled + nv_rs_rmapi_dma_map_pages(req.count);
            fail_after = 0; /* left over from the request before */
            for (unsigned n = 0; n < pooled; ++n) {
                wc_pool[wc_count] = alloc_page(__GFP_ZERO);
                wc_pool[wc_count++]->kind = 2;
            }
            run_request(&req);
            assert(!wc_count && !req.locked && !req.freed);
            assert(req.alloc == (way == 3 ? 1024 : req.count - pooled));
            assert(req.result == (way == 1 ? NOT_FOUND : way == 2 || way == 3 ? NV_RS_STATUS_NO_MEMORY : 0));
            if (!req.result)
                free_request(&req);
            assert(!resident && !reserved && !live_charge && !claim);
        }
    }
}

static void pooled(void)
{
    struct request req = { .count = 16384, .enabled = true };
    ceiling = req.count + nv_rs_rmapi_dma_map_pages(req.count);
    for (unsigned n = 0; n < req.count; ++n)
        wb_pool[wb_count++] = alloc_page(0);
    run_request(&req);
    assert(!req.result && !req.alloc && req.wiped == req.count * PAGE_SIZE && !req.locked);
    assert(!wb_count && !claim && !nv_rs_pool_claims[NV_RS_POOL_WB]);
    free_request(&req);
}
#endif

int main(void)
{
    int mismatch = bytes();
#ifdef PATCHED
    failures();
    timer_signals();
    contenders();
    reuse_freed_handle();
    pooled();
    cache_kinds();
    puts("refusal, insert/OOM rollback, kill, timer signals, budget, duplicate and reused handles, WB reuse, cache kinds OK");
#endif
    return mismatch;
}
"""


def allocator_result(source):
    patched = "struct nv_rs_rmapi_sysmem_pending {" in source
    common = ["nv_rs_pool_sync_credit_locked", "nv_rs_pool_claim_release_locked",
              "nv_rs_sysmem_pool_pop_pages", "nv_rs_alloc_zeroed_order",
              "nv_rs_rmapi_unreserve_alloc_parts", "nv_rs_rmapi_unreserve_alloc"]
    parts = [FIXTURE]
    if patched:
        for name in ("nv_rs_rmapi_sysmem_plan", "nv_rs_rmapi_sysmem_pending"):
            parts.append(re.search(rf"^struct {name} \{{.*?^\}};", source, re.M | re.S).group())
        start = source.index("static struct nv_rs_rmapi_sysmem_pending *nv_rs_rmapi_sysmem_inflight;")
        parts.append(source[start:source.index("\n\n", start)])
        parts.append(PATCHED_FIXTURE)
        common += ["nv_rs_rmapi_prepare_pages", "nv_rs_rmapi_publish_pages",
                   "nv_rs_rmapi_discard_prepared_pages"]
    common += ["nv_rs_rmapi_os_alloc_pages"]
    if patched:
        common += ["nv_rs_rmapi_link_sysmem_locked", "nv_rs_rmapi_alloc_destroy_deferred",
                   "nv_rs_rmapi_alloc_destroy",
               "nv_rs_rmapi_take_prepared_pages", "nv_rs_rmapi_finish_sysmem",
                   "nv_rs_rmapi_free_pages_deferred", "nv_rs_rmapi_claim_sysmem",
                   "nv_rs_rmapi_sysmem_free_key", "nv_rs_rmapi_preflight_sysmem"]
    common += ["nv_rs_rmapi_os_free_pages"]
    parts += [definition(source, name) for name in common] + [CASES]
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "wipe"
        cc = [os.environ.get("CC", "cc"), "-std=gnu11", "-pthread", "-Werror"]
        if patched:
            cc += ["-DPATCHED"]
        subprocess.run([*cc, "-x", "c", "-", "-o", binary], input="\n".join(parts),
                       text=True, check=True, timeout=20)
        return subprocess.run([binary], text=True, capture_output=True, timeout=5)

MUTATIONS = (
    ("missing high-order zeroing", "nv_rs_alloc_zeroed_order",
     "alloc_pages(base_gfp | __GFP_ZERO, order)", "alloc_pages(base_gfp, order)"),
    ("missing WB pool wipe", "nv_rs_sysmem_pool_pop_pages",
     "clear_highpage(pages[i]);", "(void)pages[i];"),
    ("preparation under the node mutex", "nv_rs_rmapi_preflight_sysmem",
     "mutex_unlock(&nv_rs_rmapi_lock);\n    pending->status",
     "pending->status"),
    ("publication fails to consume its pages", "nv_rs_rmapi_take_prepared_pages",
     "pending->prepared = NULL;", "(void)pending->prepared;"),
    ("cleanup drops a refused preparation", "nv_rs_rmapi_finish_sysmem",
     "nv_rs_rmapi_discard_prepared_pages(pending->prepared);", "(void)pending->prepared;"),
    ("partial OOM fails to refund the reservation", "nv_rs_rmapi_prepare_pages",
     "kvfree(alloc);\n    nv_rs_rmapi_unreserve_alloc(count, claim_kind, &local_claim);",
     "kvfree(alloc);"),
    ("a kill does not stop fresh allocation", "nv_rs_rmapi_prepare_pages",
     "if (killable && fatal_signal_pending(current))\n                goto partial;",
     "if (false)\n                goto partial;"),
    ("an ordinary signal stops fresh allocation", "nv_rs_rmapi_prepare_pages",
     "if (killable && fatal_signal_pending(current))\n                goto partial;",
     "if (killable && signal_pending(current))\n                goto partial;"),
    ("an ordinary signal throws complete pages away", "nv_rs_rmapi_prepare_pages",
     "if (killable && fatal_signal_pending(current))\n        goto partial;",
     "if (killable && signal_pending(current))\n        goto partial;"),
    ("an ordinary signal drops the prepared request", "nv_rs_rmapi_preflight_sysmem",
     "if (fatal_signal_pending(current))\n        return -ERESTARTSYS;",
     "if (signal_pending(current))\n        return -ERESTARTSYS;"),
    ("ignores a refused DMA-map reservation", "nv_rs_rmapi_prepare_pages",
     "if (ok && !nv_rs_alloc_reg_reserve_map", "if (false && ok && !nv_rs_alloc_reg_reserve_map"),
    ("destroys released pages in the node turn", "nv_rs_rmapi_alloc_destroy_deferred",
     "if (pending && !user_pinned", "if (false && pending && !user_pinned"),
    ("allocation can overtake release of the same handle", "nv_rs_rmapi_alloc_destroy_deferred",
     "if (pending->free_key && !pending->key)", "if (false)"),
    ("accepts a mismatched prepared count", "nv_rs_rmapi_take_prepared_pages",
     "if (count != plan->count || page != plan->page", "if (page != plan->page"),
    ("accepts a mismatched cache kind", "nv_rs_rmapi_take_prepared_pages",
     " || cache != plan->cache)", ")"),
    ("a second allocation of the request is not refused", "nv_rs_rmapi_take_prepared_pages",
     "if (!pending->prepared || !nv_rs", "if (!nv_rs"),
    ("a thrown-away preparation keeps its cache kind", "nv_rs_rmapi_discard_prepared_pages",
     "count, alloc->kernel_uc))", "count, false))"),
    ("a half preparation gives pool pages back write-combined", "nv_rs_rmapi_prepare_pages",
     "    if (pat_pooled > 0 && nv_rs_sysmem_may_release(alloc->pages, pat_pooled, true))\n"
     "        nv_rs_rmapi_free_page_array(alloc->pages, pat_pooled);\n    kvfree(alloc);",
     "    if (pat_pooled > 0)\n"
     "        nv_rs_rmapi_free_page_array(alloc->pages, pat_pooled);\n    kvfree(alloc);"),
    ("answers a kill with the node mutex held", "nv_rs_rmapi_preflight_sysmem",
     "if (fatal_signal_pending(current))\n        return -ERESTARTSYS;",
     "if (fatal_signal_pending(current)) {\n        nv_rs_rmapi_lock_acquire();\n        return -ERESTARTSYS;\n    }"),
)

CLEANUP_MUTATIONS = (
    ("the ioctl finishes twice", "nv_rs_rmapi_ioctl", "            sysmem = NULL;\n", ""),
    ("execute does not get the prepared pages", "nv_rs_rmapi_ioctl",
     "&build_major, sysmem);", "&build_major, NULL);"),
    ("an error of the preflight leaves without finishing", "nv_rs_rmapi_ioctl",
     "out:\n    if (sysmem)\n        nv_rs_rmapi_finish_sysmem(sysmem);\n", "out:\n"),
    ("the close of a file keeps its pages", "nv_rs_rmapi_release",
     "    if (sysmem)\n        nv_rs_rmapi_finish_sysmem(sysmem);\n", ""),
)


class WipeBeforeLock(unittest.TestCase):
    def test_allocator(self):
        result = allocator_result(SOURCE.read_text())
        print(result.stdout, end="")
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_mutations(self):
        source = SOURCE.read_text()
        if "struct nv_rs_rmapi_sysmem_pending {" not in source:
            self.skipTest("mutations apply to the patched allocator")
        for label, name, old, new in MUTATIONS:
            with self.subTest(label=label):
                original = definition(source, name)
                self.assertEqual(original.count(old), 1)
                mutated = original.replace(old, new)
                if label == "preparation under the node mutex":
                    # Release it before the second acquisition, preserving lock balance.
                    mutated = mutated.replace("if (fatal_signal_pending(current))",
                                              "mutex_unlock(&nv_rs_rmapi_lock);\n    if (fatal_signal_pending(current))")
                result = allocator_result(source.replace(original, mutated, 1))
                self.assertNotEqual(result.returncode, 0, label)
                print(f"detected: {label}")

    def cleanup(self, source):
        ioctl = definition(source, "nv_rs_rmapi_ioctl")
        self.assertIn("static bool wipe_before_lock;", source)
        self.assertLess(ioctl.index("nv_rs_rmapi_preflight_sysmem(sysmem"),
                        ioctl.index("result = nv_rs_rmapi_execute("))
        after_execute = ioctl.split("result = nv_rs_rmapi_execute(", 1)[1]
        self.assertRegex(after_execute.split(";", 1)[0], r", sysmem\)$")
        self.assertLess(after_execute.index("mutex_unlock(&nv_rs_rmapi_lock)"),
                        after_execute.index("nv_rs_rmapi_finish_sysmem(sysmem)"))
        self.assertRegex(after_execute.split("\nout:\n", 1)[0],
                         r"nv_rs_rmapi_finish_sysmem\(sysmem\);\s+sysmem = NULL;")
        self.assertIn("nv_rs_rmapi_finish_sysmem(sysmem)", ioctl.split("\nout:\n", 1)[1])
        release = definition(source, "nv_rs_rmapi_release")
        after_close = release.split("nv_rs_rmapi_close(nv_rs_rmapi_state, context->owner, sysmem);", 1)[1]
        self.assertIn("nv_rs_rmapi_finish_sysmem(sysmem)",
                      after_close.split("mutex_unlock(&nv_rs_rmapi_lock)", 1)[1])

    def test_ioctl_cleanup(self):
        source = SOURCE.read_text()
        self.cleanup(source)
        for label, name, old, new in CLEANUP_MUTATIONS:
            original = definition(source, name)
            self.assertEqual(original.count(old), 1, label)
            with self.assertRaises((AssertionError, ValueError, IndexError), msg=label):
                self.cleanup(source.replace(original, original.replace(old, new), 1))
            print(f"detected: {label}")


if __name__ == "__main__":
    unittest.main()
