/* Host boundaries for the extracted driver code. No second budget is maintained:
 * resource counters verify that allocation, mapping, rollback and teardown ran. */
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64, dma_addr_t;
typedef uint32_t u32;
typedef unsigned int gfp_t;
enum dma_data_direction { DMA_BIDIRECTIONAL, DMA_TO_DEVICE };
struct device { bool live, held; unsigned int refs; };
struct page { u64 pfn; };
struct scatterlist { u64 dma, len, padding[2]; };
struct sg_table { struct scatterlist *sgl; unsigned int nents, orig_nents; };
struct list_head { struct list_head *next, *prev; };
struct work_struct { int unused; };

#define COUNT 520U
#define GPU 7U
#define PAGE_SHIFT 12
#define PAGE_SIZE (1U << PAGE_SHIFT)
#define NV_RS_DMA_MAX_SEGMENT_SIZE 0x80000000u
#define NV_RS_DMA_SCAN_BUDGET 262144
#define NV_RS_PAT_MIN_ORDER 4
#define MAX_PAGE_ORDER 10
#define NV_RS_STATUS_INVALID_ARGUMENT 1
#define NV_RS_STATUS_NO_MEMORY 2
#define NV_RS_STATUS_BUSY_RETRY 3
#define NV_RS_STATUS_NOT_SUPPORTED 4
#define DMA_ATTR_SKIP_CPU_SYNC 1
#define GFP_KERNEL 0
#define GFP_KERNEL_ACCOUNT 0
#define __GFP_ZERO 0
#define __GFP_NORETRY 0
#define __GFP_NOWARN 0
#define noinline
#define READ_ONCE(v) (v)
#define pr_debug(...) ((void)0)
#define pr_warn_ratelimited(...) CHECK(false)
#define WARN_ON_ONCE(cond) CHECK(!(cond))
#define BITS_PER_LONG (sizeof(unsigned long) * CHAR_BIT)
#define BITS_TO_LONGS(n) (((n) + BITS_PER_LONG - 1) / BITS_PER_LONG)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define min_t(t, a, b) min((t)(a), (t)(b))
#define struct_size(p, field, n) (sizeof(*(p)) + sizeof(*(p)->field) * (n))

#include "driver_types.h"

extern bool nv_rs_alloc_reg_reserve(u64, bool, bool, u64, u64, u64);
extern bool nv_rs_alloc_reg_reserve_map(u64, bool, u64, u64, u64);
extern void nv_rs_alloc_reg_unreserve(u64, bool);
extern void nv_rs_alloc_reg_unreserve_map(u64, bool);
extern void nv_rs_alloc_reg_pool_popped(u64);
extern u64 nv_rs_alloc_reg_pool_claim(void);
extern u64 nv_rs_alloc_reg_total_pages(void);
extern u64 nv_rs_alloc_reg_reserved_pages(void);
extern bool nv_rs_alloc_reg_charge_extra(u64, bool, u64, u64, u64);
extern void nv_rs_alloc_reg_uncharge_extra(u64, bool);
extern void nv_rs_alloc_reg_release_charge(u64, bool);
extern bool nv_rs_alloc_reg_charge_map(u64, u64, bool, u64, u64, u64, u64 *);
extern u64 nv_rs_alloc_reg_map_fresh_need(u64, u64);
extern void nv_rs_alloc_reg_return_map_charge(u64, u64, bool);
extern bool nv_rs_alloc_reg_insert(void *, u64, u64, u64, bool, u64 *);
extern void *nv_rs_alloc_reg_find(u64);
extern void *nv_rs_alloc_reg_retain(u64);
extern bool nv_rs_alloc_reg_retain_ptr(void *);
extern bool nv_rs_alloc_reg_mark_freed_and_put(u64, void **, u64 *);
extern bool nv_rs_alloc_reg_put_token(u64, void **, u64 *);
extern bool nv_rs_alloc_reg_put_ptr(void *, u64 *);
extern bool record(u64, u64 *);

static void nv_rs_rmapi_alloc_destroy(struct nv_rs_rmapi_alloc *, u64);
static void nv_rs_rmapi_alloc_destroy_pages(struct nv_rs_rmapi_alloc *, u64);
static struct nv_rs_rmapi_alloc *nv_rs_rmapi_alloc_find(u64);
static unsigned long *nv_rs_rmapi_dma_map_alloc_pfn_index(struct nv_rs_rmapi_dma_map *, u64);
static u32 nv_rs_rmapi_os_page_dma(u32, u64, u64, u64 *);

enum fault {
    NONE, PREP_RESERVE, PREP_MAP_RESERVE, PREP_METADATA, PREP_PAGE, PREP_SIGNAL,
    BAD_TOKEN, BAD_PAGE, DEAD_DEVICE, PENDING, PENDING_SCAN, ADMISSION, MAP_BUDGET, MAP_METADATA,
    OPTIONAL_PENDING, OPTIONAL_ADMISSION, SG_ALLOC, DMA_MAP, SHORT_SG, LATE_DEAD,
    LATE_PENDING, LATE_SCAN, LATE_ADMISSION, BOUNCE, BOUNCE_ADMISSION, REQUIRED_ADMISSION,
    INDEX_BUDGET, INDEX_METADATA, INSERT, FALLBACK_PENDING, FALLBACK_ADMISSION, FALLBACK_DMA,
    COMPETE, OWNER_FREE, CLOSE_FILE, SECOND_FILE, REUSE, BATCH_DMA_PREFIX,
};

static const char *test_name;
static enum fault fault;
static u64 limit, sentinel, sentinel_token, token, initial_reservation;
static unsigned char anchor;
static bool ledger_held, backing_live, unlocked_dma_map, wipe_before_lock, batch;
static struct nv_rs_rmapi_alloc *backing;
static struct nv_rs_rmapi_dma_map *private_map, *published;
static struct nv_rs_rmapi_sysmem_pending close_scope;
static struct page pages[COUNT];
static struct device gpu;
static u64 live_pages, sg_active, page_active;
static u64 map_calls, requests, refusals, locked_maps, unlocked_maps, map_frees;
static u64 index_attempts, index_frees, backing_frees, page_maps, sg_attempts, pending_checks;
static u64 admission_checks, late_checks, unmaps, close_calls, owner_frees, compete_calls;
static u64 fail_events;
static u64 nv_rs_rmapi_extra_charge_need;
static bool nv_rs_rmapi_extra_charge_user_pinned;
static struct list_head nv_rs_rmapi_pending_unmap_list;
static bool nv_rs_rmapi_pending_unmap_had_busy;
static u64 nv_rs_rmapi_total_pending_dma_unmaps, nv_rs_rmapi_total_atomic_pins;
static struct nv_rs_rmapi_sysmem_pending *nv_rs_rmapi_sysmem_inflight;
static u64 nv_rs_rmapi_sysmem_epoch, nv_rs_rmapi_sysmem_wait;
static struct workqueue_struct *nv_rs_ext_release_wq;
static int system_memory_pool_retain_mb;
static u64 nv_rs_pool_claims[3], nv_rs_pool_credit[3];

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "ledger: %s line %d: %s (total=%llu)\n", test_name, __LINE__, #expr, \
                (unsigned long long)nv_rs_alloc_reg_total_pages()); \
        exit(1); \
    } \
} while (0)

static void balance(const char *phase, u64 expected)
{
    u64 actual = nv_rs_alloc_reg_total_pages();
    if (actual != expected) {
        fprintf(stderr, "ledger: %s %s expected %llu pages got %llu\n", test_name, phase,
                (unsigned long long)expected, (unsigned long long)actual);
        exit(1);
    }
}

static void record_is(u64 id, u64 pages, u64 reserved, u64 users, bool freed)
{
    u64 fields[4];
    CHECK(record(id, fields));
    if (fields[0] != pages + reserved || fields[1] != reserved ||
        fields[2] != users || fields[3] != freed) {
        fprintf(stderr, "ledger: %s record expected %llu charge/%llu reserved, "
                "got %llu/%llu (users %llu/%llu, freed %d/%llu)\n", test_name,
                (unsigned long long)(pages + reserved), (unsigned long long)reserved,
                (unsigned long long)fields[0], (unsigned long long)fields[1],
                (unsigned long long)users, (unsigned long long)fields[2],
                freed, (unsigned long long)fields[3]);
        exit(1);
    }
}

static void nv_rs_rmapi_alloc_lock_acquire(void) { CHECK(!ledger_held); ledger_held = true; }
static void nv_rs_rmapi_alloc_lock_release(void) { CHECK(ledger_held); ledger_held = false; }

static void list_add(struct list_head *node, struct list_head *head)
{
    CHECK(ledger_held && head->next == head && node->next == node);
    head->next = head->prev = node;
    node->next = node->prev = head;
}
static void list_del_init(struct list_head *node)
{
    CHECK(ledger_held && node->next != node);
    struct list_head *head = node->next;
    head->next = head->prev = head;
    node->next = node->prev = node;
}
#define INIT_LIST_HEAD(head) ((head)->next = (head)->prev = (head))
#define atomic64_inc(p) (++*(p))
#define wake_up_all(p) ((void)(p))
#define queue_work(wq, work) CHECK(false)
static void nv_rs_ext_release_work_fn(struct work_struct *work) { CHECK(false); }
static void nv_rs_rmapi_link_sysmem_locked(struct nv_rs_rmapi_sysmem_pending *pending, u64 key)
{
    CHECK(ledger_held && key && !nv_rs_rmapi_sysmem_inflight);
    nv_rs_rmapi_sysmem_inflight = pending;
    pending->key = key;
}
static void nv_rs_rmapi_pending_unmap_wake(bool kick) { CHECK(!ledger_held && !kick); }

static void *kvmalloc(size_t bytes, gfp_t flags)
{
    if (!ledger_held) {
        CHECK(bytes == struct_size(backing, pages, COUNT) && !backing_live);
        if (fault == PREP_METADATA) {
            ++fail_events;
            return NULL;
        }
        backing_live = true;
        return backing;
    }
    CHECK(!private_map && !published);
    if (fault == MAP_METADATA) {
        ++fail_events;
        return NULL;
    }
    private_map = malloc(bytes);
    CHECK(private_map);
    return private_map;
}

static void *kvcalloc(size_t count, size_t size, gfp_t flags)
{
    CHECK(ledger_held);
    if (fault == INDEX_METADATA) {
        ++fail_events;
        return NULL;
    }
    void *index = calloc(count, size);
    CHECK(index);
    return index;
}

static void kvfree(void *p)
{
    if (!p)
        return;
    if (p == backing) {
        CHECK(backing_live && !live_pages && !published);
        backing_live = false;
        ++backing_frees;
    } else {
        if (p == private_map) {
            CHECK(!sg_active && !page_active);
            private_map = NULL;
            ++map_frees;
        } else {
            ++index_frees;
        }
        free(p);
    }
}

static struct page *alloc_page(gfp_t flags)
{
    CHECK(!ledger_held && backing_live && live_pages < COUNT);
    if (fault == PREP_PAGE && live_pages == 3) {
        ++fail_events;
        return NULL;
    }
    pages[live_pages].pfn = live_pages + 256;
    return &pages[live_pages++];
}

/* Cold WB pool and base-page allocations. Unsupported page/cache kinds fail loudly. */
static struct page *nv_rs_alloc_zeroed_order(unsigned int order, gfp_t flags) { return NULL; }
static unsigned int get_order(u64 bytes) { CHECK(false); return 0; }
static void __free_page(struct page *p) { CHECK(false); }
static bool fatal_signal_pending(void *task)
{
    if (fault == PREP_SIGNAL && live_pages == 3) {
        ++fail_events;
        return true;
    }
    return false;
}
static void *current;
static u64 nv_rs_rmapi_total_pool_pages(void) { return 0; }
static u64 nv_rs_rmapi_total_max_pages(void) { return limit; }
static u64 nv_rs_rmapi_memory_max_pages(void) { return limit; }
static u64 nv_rs_sysmem_pool_len(void) { return 0; }
static bool nv_rs_pat_wc_supported(void) { return false; }
static bool nv_rs_pat_pool_can_reuse(u64 count, u64 claimed) { CHECK(false); return false; }
static u64 nv_rs_sysmem_pool_pop_pages(struct page **p, u64 n, enum nv_rs_pool_kind k, u64 *c)
{ CHECK(false); return 0; }
#define nv_rs_pat_pool_pop_pages nv_rs_sysmem_pool_pop_pages
static bool nv_rs_rmapi_pool_fit_memory_max(u64 count, u64 map, bool reuse) { return false; }
static bool nv_rs_rmapi_pool_fit_fresh(u64 count, bool pinned) { return false; }
static int nv_rs_sysmem_make_wc(struct page **p, u64 n) { CHECK(false); return -1; }
#define nv_rs_sysmem_make_uncached nv_rs_sysmem_make_wc
static bool nv_rs_sysmem_may_release(struct page **p, u64 n, bool uc)
{ CHECK(!uc && !sg_active && !page_active); return true; }
static void nv_rs_rmapi_free_page_array(struct page **p, u64 n)
{
    CHECK(n == live_pages && p == backing->pages);
    for (u64 i = 0; i < n; ++i)
        CHECK(p[i] == &pages[i]);
    live_pages -= n;
}
static bool nv_rs_pat_pool_enabled(void) { CHECK(false); return false; }
static u64 nv_rs_pat_pool_push_pages(struct page **p, u64 n) { CHECK(false); return n; }
static void nv_rs_sysmem_pool_push_pages(struct page **p, u64 n, int retain) { CHECK(false); }
static void dma_free_coherent(struct device *d, size_t n, void *p, dma_addr_t dma) { CHECK(false); }
static void put_page(struct page *p) { CHECK(false); }
static void unpin_user_pages_dirty_lock(struct page **p, u64 n, bool writable) { CHECK(false); }
static void nv_rs_rmapi_put_sources(struct nv_rs_rmapi_alloc **a, u64 n) { CHECK(false); }
static void nv_rs_rmapi_shared_release(int extent) { CHECK(false); }
static void vunmap(void *p) { CHECK(false); }

static struct device *nv_rs_rmapi_gpu_device_get(u32 id)
{
    CHECK(id == GPU);
    ++gpu.refs;
    return &gpu;
}
static void nv_rs_rmapi_gpu_ensure_default_dma(u32 id) { CHECK(id == GPU); }
static bool nv_rs_rmapi_gpu_device_live(u32 id, struct device *d) { return id == GPU && d->live; }
static bool dev_is_pci(struct device *d) { return true; }
static bool dev_is_dma_coherent(struct device *d) { return true; }
static bool device_trylock(struct device *d)
{
    CHECK(!d->held);
    d->held = true;
    return true;
}
static void device_unlock(struct device *d) { CHECK(d->held); d->held = false; }
static void put_device(struct device *d) { CHECK(d->refs); --d->refs; }

static struct scatterlist segments[2];
static void during_unlocked_map(void);
static int sg_alloc_table_from_pages_segment(struct sg_table *sgt, struct page **p,
                                             unsigned int count, unsigned long off,
                                             unsigned long bytes, unsigned int max, int flags)
{
    CHECK(p == backing->pages && count == COUNT && bytes == COUNT * PAGE_SIZE && !off);
    CHECK(backing_live && live_pages == COUNT && !sg_active);
    ++sg_attempts;
    if (fault == SG_ALLOC) {
        ++fail_events;
        return -1;
    }
    sgt->sgl = segments;
    sgt->nents = sgt->orig_nents = 2;
    return 0;
}
static int dma_map_sgtable(struct device *d, struct sg_table *sgt,
                           enum dma_data_direction dir, unsigned long attrs)
{
    CHECK(d == &gpu && d->refs && sgt->sgl && !sg_active);
    ++map_calls;
    if (ledger_held) {
        CHECK(!attrs);
        ++locked_maps;
    } else {
        CHECK(d->held && attrs == DMA_ATTR_SKIP_CPU_SYNC && backing->whole_map_in_flight);
        ++unlocked_maps;
        during_unlocked_map();
    }
    if (fault == DMA_MAP) {
        ++fail_events;
        return -1;
    }
    sg_active = 1;
    segments[0] = (struct scatterlist){ .dma = 0x100000, .len = COUNT / 2 * PAGE_SIZE };
    segments[1] = (struct scatterlist){ .dma = 0x900000, .len = COUNT / 2 * PAGE_SIZE };
    if (fault == SHORT_SG) {
        ++fail_events;
        segments[1].len -= PAGE_SIZE;
    }
    if (fault == LATE_DEAD) {
        ++fail_events;
        d->live = false;
    }
    return 0;
}
#define for_each_sgtable_dma_sg(table, sg, i) \
    for ((i) = 0; (i) < (table)->nents && ((sg) = &(table)->sgl[i]); ++(i))
#define sg_dma_len(sg) ((sg)->len)
#define sg_dma_address(sg) ((sg)->dma)
static void sg_free_table(struct sg_table *sgt)
{ CHECK(sgt->sgl && !sg_active); sgt->sgl = NULL; }
static void dma_unmap_sgtable(struct device *d, struct sg_table *sgt,
                              enum dma_data_direction dir, unsigned long attrs)
{
    CHECK(sgt->sgl && sg_active == 1 && live_pages == COUNT);
    sg_active = 0;
    ++unmaps;
}
static dma_addr_t page_to_phys(struct page *p) { return p->pfn << PAGE_SHIFT; }
static dma_addr_t dma_map_page(struct device *d, struct page *p, u64 off, u64 bytes,
                               enum dma_data_direction dir)
{
    CHECK(ledger_held && d == &gpu && !off && live_pages == COUNT);
    ++page_maps;
    if (fault == FALLBACK_DMA || (fault == BATCH_DMA_PREFIX && page_maps == 2)) {
        ++fail_events;
        return 0;
    }
    ++page_active;
    return page_to_phys(p);
}
static bool dma_mapping_error(struct device *d, dma_addr_t addr) { return addr == 0; }
static void dma_unmap_page_attrs(struct device *d, dma_addr_t addr, u64 size,
                                  enum dma_data_direction dir, unsigned long attrs)
{
    CHECK(page_active && live_pages == COUNT);
    --page_active;
    ++unmaps;
}
static bool nv_rs_dma_addr_needs_sync(struct device *d, dma_addr_t a, struct page *p, u64 off)
{ return false; }
static void nv_rs_dma_check_needs_sync(void *dm, void *ctx)
{
    ((struct nv_rs_dma_check_ctx *)ctx)->needs_sync =
        fault == BOUNCE || fault == BOUNCE_ADMISSION || fault == REQUIRED_ADMISSION;
}

static int nv_rs_rmapi_has_pending_dma_unmap_locked(struct nv_rs_rmapi_alloc *a, u64 start, u64 n)
{
    CHECK(ledger_held && a == backing);
    ++pending_checks;
    if (fault >= FALLBACK_PENDING && fault <= FALLBACK_DMA && n == COUNT)
        return 1; /* Force the optional whole map to fall back. */
    if (fault == PENDING || fault == PENDING_SCAN ||
        (fault == OPTIONAL_PENDING && n == COUNT) ||
        (fault == FALLBACK_PENDING && pending_checks == 3)) {
        ++fail_events;
        return fault == PENDING_SCAN ? -1 : 1;
    }
    return 0;
}
static int nv_rs_rmapi_has_pending_dma_unmap_budget_locked(struct nv_rs_rmapi_alloc *a,
                                                           u64 start, u64 n, size_t *budget)
{
    CHECK(ledger_held && a == backing && *budget);
    if (batch && fault == BATCH_DMA_PREFIX && n == COUNT)
        return 1;
    if (unlocked_maps)
        ++late_checks;
    if (unlocked_maps && (fault == LATE_PENDING || fault == LATE_SCAN)) {
        ++fail_events;
        return fault == LATE_SCAN ? -1 : 1;
    }
    return 0;
}
static u32 nv_rs_rmapi_dma_can_admit_range_locked(struct nv_rs_rmapi_alloc *a,
    struct nv_rs_rmapi_dma_map *dm, u64 start, u64 n, bool sync)
{
    CHECK(ledger_held && a == backing);
    ++admission_checks;
    if (fault == ADMISSION || (fault == OPTIONAL_ADMISSION && n == COUNT) ||
        (fault == FALLBACK_ADMISSION && dm) ||
        ((fault == BOUNCE_ADMISSION || fault == REQUIRED_ADMISSION) && sync)) {
        ++fail_events;
        return NV_RS_STATUS_NOT_SUPPORTED;
    }
    return 0;
}
static u32 nv_rs_rmapi_dma_can_admit_range_budget_locked(struct nv_rs_rmapi_alloc *a,
    struct nv_rs_rmapi_dma_map *dm, u64 start, u64 n, bool sync, size_t *budget)
{
    CHECK(ledger_held && a == backing && *budget);
    if (unlocked_maps && fault == LATE_ADMISSION) {
        ++fail_events;
        return NV_RS_STATUS_NOT_SUPPORTED;
    }
    return 0;
}
static bool nv_rs_rmapi_extra_charge_try_reclaim(u32 rc, int *attempt, u64 map,
                                                  bool pinned, u64 extra, bool extra_pinned)
{ return false; }
static u32 nv_rs_rmapi_dma_mark_needs_sync_range_locked(struct nv_rs_rmapi_alloc *a,
    u32 id, struct nv_rs_rmapi_dma_map *dm, u64 start, u64 n) { CHECK(false); return 0; }
static void nv_rs_rmapi_dma_map_note_page_mapped(struct nv_rs_rmapi_dma_map *dm,
                                                 struct nv_rs_rmapi_alloc *a, u64 page)
{ CHECK(ledger_held && dm->encoded[page]); ++dm->mapped_pages_count; }

/* One DMA registry slot. Both the reservation and its PFN index are charged by
 * the extracted driver functions. The index is attached here to force both
 * successful release and post-index insertion failure with a nonzero charge. */
static struct nv_rs_rmapi_dma_map *nv_rs_dma_reg_find(struct nv_rs_rmapi_alloc *a, u32 id,
                                                      struct device *d)
{
    CHECK(ledger_held && a == backing && id == GPU && d == &gpu);
    return published;
}
static u32 nv_rs_dma_reg_insert(struct nv_rs_rmapi_alloc *a, u32 id, struct device *d,
                               struct nv_rs_rmapi_dma_map *dm, bool sync)
{
    CHECK(!nv_rs_dma_reg_find(a, id, d) && dm == private_map);
    ++index_attempts;
    u64 old_limit = limit;
    if (fault == INDEX_BUDGET) {
        ++fail_events;
        limit = nv_rs_alloc_reg_total_pages();
    }
    dm->mapped_pfn_bits = nv_rs_rmapi_dma_map_alloc_pfn_index(dm, COUNT);
    limit = old_limit;
    if (!dm->mapped_pfn_bits)
        return NV_RS_STATUS_NO_MEMORY;
    if (fault == INSERT) {
        ++fail_events;
        return NV_RS_STATUS_NO_MEMORY;
    }
    published = dm;
    return 0;
}
static struct nv_rs_rmapi_dma_map *nv_rs_dma_reg_pop_for_alloc(struct nv_rs_rmapi_alloc *a)
{
    CHECK(ledger_held && a == backing);
    struct nv_rs_rmapi_dma_map *dm = published;
    published = NULL;
    return dm;
}
static void nv_rs_dma_reg_remove(struct nv_rs_rmapi_alloc *a, u32 id, struct device *d)
{ CHECK(nv_rs_dma_reg_find(a, id, d)); (void)nv_rs_dma_reg_pop_for_alloc(a); }

/* The batch path uses the same no-peer DMA policy boundary as scalar. */
struct nv_rs_dma_peer_set { int unused; };
static void nv_rs_dma_peer_set_init(struct nv_rs_dma_peer_set *set) { CHECK(ledger_held); }
static void nv_rs_dma_peer_set_destroy(struct nv_rs_dma_peer_set *set) { CHECK(ledger_held); }
static u32 nv_rs_rmapi_dma_can_admit_range_peers_locked(struct nv_rs_rmapi_alloc *a,
    struct nv_rs_rmapi_dma_map *dm, u64 start, u64 n, bool sync,
    struct nv_rs_dma_peer_set *set, size_t *budget)
{ return nv_rs_rmapi_dma_can_admit_range_budget_locked(a, dm, start, n, sync, budget); }
static u32 nv_rs_rmapi_dma_mark_needs_sync_range_peers_locked(struct nv_rs_rmapi_alloc *a,
    u32 id, struct nv_rs_rmapi_dma_map *dm, u64 start, u64 n,
    struct nv_rs_dma_peer_set *set, size_t *budget)
{ return nv_rs_rmapi_dma_mark_needs_sync_range_locked(a, id, dm, start, n); }
static void nv_rs_dma_reg_clear_needs_sync(struct nv_rs_rmapi_alloc *a, u32 id, struct device *d)
{ CHECK(false); }
static bool test_bit(unsigned long bit, const unsigned long *bits)
{ return bits[bit / BITS_PER_LONG] & (1UL << (bit % BITS_PER_LONG)); }
static void __set_bit(unsigned long bit, unsigned long *bits)
{ bits[bit / BITS_PER_LONG] |= 1UL << (bit % BITS_PER_LONG); }

#include "driver_map.h"

static u32 lookup(u64 id, u64 page)
{
    u64 address[2] = {UINT64_MAX, UINT64_MAX};
    ++requests;
    u32 status = batch ? nv_rs_rmapi_os_page_dma_batch(GPU, id, page, 2, address) :
                         nv_rs_rmapi_os_page_dma(GPU, id, page, address);
    if (status) {
        ++refusals;
        if (fault == BATCH_DMA_PREFIX)
            CHECK(address[0] != UINT64_MAX && address[1] == UINT64_MAX);
        else
            CHECK(address[0] == UINT64_MAX && address[1] == UINT64_MAX);
    } else {
        CHECK(address[0] != UINT64_MAX && address[0] != 0);
        if (batch)
            CHECK(address[1] == address[0] + PAGE_SIZE);
    }
    return status;
}

static void free_owner(struct nv_rs_rmapi_sysmem_pending *pending)
{
    ++owner_frees;
    if (pending)
        nv_rs_rmapi_free_pages_deferred(token, pending);
    else
        nv_rs_rmapi_os_free_pages(token);
}

static struct nv_rs_rmapi_alloc *open_file(void)
{
    nv_rs_rmapi_alloc_lock_acquire();
    struct nv_rs_rmapi_alloc *alloc = nv_rs_alloc_reg_retain(token);
    CHECK(alloc == backing);
    nv_rs_rmapi_alloc_lock_release();
    return alloc;
}

static void close_file(struct nv_rs_rmapi_alloc *file, struct nv_rs_rmapi_sysmem_pending *pending)
{
    CHECK(file == backing && !ledger_held);
    ++close_calls;
    if (pending)
        nv_rs_rmapi_alloc_put_deferred(file, pending);
    else
        nv_rs_rmapi_alloc_put(file);
}

static void during_unlocked_map(void)
{
    u64 map_charge = nv_rs_rmapi_dma_map_pages(COUNT);
    CHECK(!ledger_held && backing_live && !published);
    record_is(token, COUNT, 0, (fault == CLOSE_FILE || fault == SECOND_FILE) + 2, false);
    balance("unlocked first map", sentinel + COUNT + map_charge);
    if (fault == COMPETE) {
        ++compete_calls;
        CHECK(lookup(token, 0) == NV_RS_STATUS_BUSY_RETRY);
        CHECK(map_calls == 1 && requests == 2 && gpu.refs == 1);
    }
    if (fault == OWNER_FREE || fault == CLOSE_FILE || fault == SECOND_FILE) {
        struct nv_rs_rmapi_sysmem_pending *pending = wipe_before_lock ? &close_scope : NULL;
        free_owner(pending);
        if (fault == CLOSE_FILE) {
            /* The closing program held both the owner and one file-map ref.
             * The only remaining ref at return is the first mapper's. */
            close_file(backing, pending);
        }
        if (pending)
            nv_rs_rmapi_finish_sysmem(pending);
        CHECK(!backing_frees && !map_frees && live_pages == COUNT && !close_scope.release);
        record_is(token, COUNT, 0, fault == SECOND_FILE ? 2 : 1, true);
        balance("owner/file closed while mapper holds a reference", sentinel + COUNT + map_charge);
    }
}

static void allocate(bool contiguous, bool partial, u32 expected)
{
    struct nv_rs_rmapi_sysmem_pending pending = {
        .plan = { .count = COUNT, .page = PAGE_SIZE, .contiguous = contiguous },
    };
    u64 map_charge = nv_rs_rmapi_dma_map_pages(COUNT);
    token = 0;
    initial_reservation = partial ? 1 : map_charge;
    if (!wipe_before_lock && !partial) {
        CHECK(nv_rs_rmapi_os_alloc_pages(COUNT, PAGE_SIZE, contiguous, 0, &token) == expected);
    } else {
        pending.status = nv_rs_rmapi_prepare_pages(COUNT, PAGE_SIZE, contiguous, 0,
                                                   wipe_before_lock, &pending.prepared);
        if (!pending.status) {
            CHECK(pending.prepared == backing && !backing->token);
            CHECK(nv_rs_alloc_reg_reserved_pages() == COUNT + map_charge);
            balance("prepared allocation, before publication", sentinel);
        }
        if (partial) {
            /* Model a first lookup with a partially reserved record. Normal
             * prepare reserves the full map. Use the real ledger to reduce it
             * before insertion, so the first map must pay both kinds of charge. */
            CHECK(!pending.status && !expected);
            nv_rs_rmapi_alloc_lock_acquire();
            nv_rs_alloc_reg_unreserve_map(map_charge - initial_reservation, false);
            CHECK(nv_rs_alloc_reg_insert(backing, COUNT, COUNT, initial_reservation, false, &token));
            backing->token = token;
            pending.prepared = NULL;
            nv_rs_rmapi_alloc_lock_release();
        } else {
            CHECK(nv_rs_rmapi_take_prepared_pages(&pending, COUNT, PAGE_SIZE, contiguous, 0, &token)
                  == expected);
        }
        nv_rs_rmapi_finish_sysmem(&pending);
    }
    CHECK(nv_rs_alloc_reg_reserved_pages() == 0 && !nv_rs_alloc_reg_pool_claim());
    CHECK(!!token == !expected && backing_live == !expected);
    if (!expected) {
        balance("before first lookup", sentinel + COUNT + initial_reservation);
        record_is(token, COUNT, initial_reservation, 1, false);
    }
}

enum { WIPE = 1, UNLOCK = 2, BOTH = WIPE | UNLOCK, BATCH = 4 };
struct scenario {
    const char *name;
    enum fault fault;
    u32 status;
    unsigned int flags, sg, maps, page, index, putbacks;
    bool partial;
};

#define INVALID NV_RS_STATUS_INVALID_ARGUMENT
#define OOM NV_RS_STATUS_NO_MEMORY
#define BUSY NV_RS_STATUS_BUSY_RETRY
#define CONFLICT NV_RS_STATUS_NOT_SUPPORTED
static const struct scenario scenarios[] = {
    /* name, fault, status, switches, SG attempts, DMA calls, page calls, index attempts, map frees */
    { "backing-budget", PREP_RESERVE, OOM, WIPE },
    { "reservation-budget", PREP_MAP_RESERVE, OOM, WIPE },
    { "backing-metadata", PREP_METADATA, OOM, WIPE },
    { "partial-page-allocation", PREP_PAGE, OOM, 0 },
    { "process-dies-in-prepare", PREP_SIGNAL, OOM, WIPE },
    { "bad-token", BAD_TOKEN, INVALID, BOTH },
    { "bad-page", BAD_PAGE, INVALID, BOTH },
    { "dead-device-at-lookup", DEAD_DEVICE, INVALID, BOTH },
    { "pre-map-pending", PENDING, BUSY, BOTH },
    { "pre-map-pending-scan", PENDING_SCAN, OOM, BOTH },
    { "pre-map-admission", ADMISSION, CONFLICT, BOTH },
    { "fresh-map-budget", MAP_BUDGET, OOM, BOTH, .partial = true },
    { "map-metadata", MAP_METADATA, OOM, BOTH, .partial = true },
    { "optional-whole-pending", OPTIONAL_PENDING, 0, BOTH, 0, 0, 1, 1, 1 },
    { "optional-whole-admission", OPTIONAL_ADMISSION, 0, BOTH, 0, 0, 1, 1, 1 },
    { "scatterlist-allocation", SG_ALLOC, 0, BOTH, 1, 0, 1, 1, 1 },
    { "scatterlist-dma", DMA_MAP, 0, BOTH, 1, 1, 1, 1, 1 },
    { "short-scatterlist", SHORT_SG, 0, BOTH, 1, 1, 1, 1, 1 },
    { "late-device-loss", LATE_DEAD, INVALID, BOTH, 1, 1, 0, 0, 1 },
    { "late-pending", LATE_PENDING, BUSY, BOTH, 1, 1, 0, 0, 1 },
    { "late-pending-scan", LATE_SCAN, OOM, BOTH, 1, 1, 0, 0, 1 },
    { "late-admission", LATE_ADMISSION, CONFLICT, BOTH, 1, 1, 0, 0, 1 },
    { "bounce-with-fresh-charge", BOUNCE, 0, BOTH, 2, 2, 0, 1, 1, true },
    { "bounce-to-per-page", BOUNCE_ADMISSION, 0, BOTH, 2, 2, 1, 1, 1, true },
    { "required-bounce-refused", REQUIRED_ADMISSION, CONFLICT, BOTH, 2, 2, 0, 0, 1 },
    { "index-budget", INDEX_BUDGET, OOM, BOTH, 1, 1, 0, 1, 1 },
    { "index-metadata", INDEX_METADATA, OOM, BOTH, 1, 1, 0, 1, 1 },
    { "publish-refusal-after-index", INSERT, OOM, BOTH, 1, 1, 0, 1, 1 },
    { "per-page-pending", FALLBACK_PENDING, BUSY, BOTH, 0, 0, 0, 1, 1 },
    { "per-page-admission", FALLBACK_ADMISSION, CONFLICT, BOTH, 0, 0, 0, 1, 1 },
    { "per-page-dma", FALLBACK_DMA, OOM, BOTH, 0, 0, 1, 1, 1 },
    { "competing-first-map", COMPETE, 0, BOTH, 1, 1, 0, 1, 1 },
    { "owner-frees-in-map", OWNER_FREE, INVALID, BOTH, 1, 1, 0, 0, 1 },
    { "program-closes-in-map", CLOSE_FILE, INVALID, UNLOCK, 1, 1, 0, 0, 1 },
    { "second-file-survives", SECOND_FILE, INVALID, BOTH, 1, 1, 0, 0, 1 },
    { "address-and-slot-reused", REUSE, 0, BOTH, 1, 1, 0, 1, 1, true },
    { "both-switches", NONE, 0, BOTH, 1, 1, 0, 1, 1 },
    { "wipe-only", NONE, 0, WIPE, 1, 1, 0, 1, 1 },
    { "dma-only", NONE, 0, UNLOCK, 1, 1, 0, 1, 1 },
    { "neither-switch", NONE, 0, 0, 1, 1, 0, 1, 1 },
    { "batch-scatterlist-off", NONE, 0, BATCH, 1, 1, 0, 1, 1 },
    { "batch-SG-fallback-off", SG_ALLOC, 0, BATCH, 1, 0, 2, 1, 1 },
    { "batch-SG-fallback-on", SG_ALLOC, 0, BATCH | BOTH, 1, 0, 2, 1, 1 },
    { "batch-cancel-while-unlocked", OWNER_FREE, INVALID, BATCH | BOTH, 1, 1, 0, 0, 1 },
    { "batch-refused-with-mapped-prefix", BATCH_DMA_PREFIX, OOM, BATCH | BOTH, 0, 0, 2, 1, 1 },
};

static void check_published(bool fallback)
{
    u64 map_charge = nv_rs_rmapi_dma_map_pages(COUNT);
    u64 sg_charge = fallback || (batch && !unlocked_dma_map) ? nv_rs_rmapi_dma_sg_pages(COUNT) : 0;
    u64 idle = min(initial_reservation, sg_charge);
    u64 index = nv_rs_rmapi_pfn_array_pages(COUNT);
    CHECK(published && published->sg_mapped == !fallback);
    CHECK(published->needs_sync == (fault == BOUNCE));
    if (published->charge != map_charge - sg_charge) {
        fprintf(stderr, "ledger: %s map charge expected %llu pages got %llu\n", test_name,
                (unsigned long long)(map_charge - sg_charge),
                (unsigned long long)published->charge);
        exit(1);
    }
    CHECK(published->reserved == initial_reservation - idle);
    CHECK(published->mapped_pfn_charge == index);
    record_is(token, COUNT, idle, 1, false);
    balance("published map and index", sentinel + COUNT + idle + map_charge - sg_charge + index);
}

static void reuse_address(void)
{
    /* Hold an unpublished refund after unmapping and detaching. The next
     * allocation takes exactly the same host address and the same ledger slot
     * before the detached record's real free_unmapped returns its old charge. */
    u64 old_token = token;
    void *old_address = backing;
    struct nv_rs_rmapi_dma_map *old_map = published;
    u64 held = nv_rs_rmapi_dma_map_pages(COUNT) + nv_rs_rmapi_pfn_array_pages(COUNT);
    nv_rs_rmapi_alloc_lock_acquire();
    CHECK(nv_rs_dma_reg_pop_for_alloc(backing) == old_map);
    nv_rs_rmapi_dma_map_unmap_hw(old_map, DMA_ATTR_SKIP_CPU_SYNC);
    nv_rs_rmapi_alloc_lock_release();
    free_owner(NULL);
    balance("detached map before address reuse", sentinel + held);
    CHECK(!record(old_token, (u64[4]){0}) && !backing_live);

    /* allocate() expects a known unrelated balance. The detached charges
     * remain in the real ledger while the new record is prepared/published. */
    sentinel += held;
    allocate(false, false, 0);
    sentinel -= held;
    CHECK(old_address == backing && token != old_token && (u32)token == (u32)old_token);
    nv_rs_rmapi_dma_map_free_unmapped(old_map);
    record_is(token, COUNT, initial_reservation, 1, false);
    balance("stale refund", sentinel + COUNT + initial_reservation);
    free_owner(NULL);
}

static void run_case(const struct scenario *s)
{
    test_name = s->name;
    fault = s->fault;
    wipe_before_lock = s->flags & WIPE;
    unlocked_dma_map = s->flags & UNLOCK;
    batch = s->flags & BATCH;
    limit = 100000;
    gpu = (struct device){ .live = fault != DEAD_DEVICE };
    close_scope = (struct nv_rs_rmapi_sysmem_pending){0};
    INIT_LIST_HEAD(&nv_rs_rmapi_pending_unmap_list);
    map_calls = requests = refusals = locked_maps = unlocked_maps = map_frees = 0;
    index_attempts = index_frees = backing_frees = page_maps = sg_attempts = pending_checks = 0;
    admission_checks = late_checks = unmaps = close_calls = owner_frees = compete_calls = 0;
    fail_events = 0;

    u64 before = nv_rs_alloc_reg_total_pages();
    CHECK(before == sentinel);
    bool preparation_fault = fault >= PREP_RESERVE && fault <= PREP_SIGNAL;
    if (fault == PREP_RESERVE)
        limit = sentinel + COUNT - 1;
    if (fault == PREP_MAP_RESERVE)
        limit = sentinel + COUNT;
    allocate(false, s->partial, preparation_fault ? s->status : 0);
    if (preparation_fault) {
        ++refusals;
        CHECK(!token && !requests &&
              backing_frees == (fault == PREP_PAGE || fault == PREP_SIGNAL));
        CHECK(fail_events == (fault >= PREP_METADATA));
        goto done;
    }
    if (fault == REQUIRED_ADMISSION)
        backing->contiguous = true; /* Keep the same pages and require the whole DMA span. */
    if (fault == MAP_BUDGET)
        limit = sentinel + COUNT + initial_reservation;
    if (fault == CLOSE_FILE || fault == SECOND_FILE)
        CHECK(open_file() == backing);

    CHECK(lookup(fault == BAD_TOKEN ? token + (1ULL << 32) : token,
                 fault == BAD_PAGE ? COUNT : 0) == s->status);
    CHECK(requests == (fault == COMPETE ? 2 : 1));
    CHECK(refusals == (s->status != 0 || fault == COMPETE));
    CHECK(sg_attempts == s->sg && map_calls == s->maps && page_maps == s->page &&
          index_attempts == s->index);
    CHECK(unlocked_maps == (unlocked_dma_map && s->maps ? 1 : 0));
    CHECK(locked_maps + unlocked_maps == map_calls);
    if (!s->status) {
        check_published(page_maps != 0);
        if (fault == REUSE)
            reuse_address();
        else
            free_owner(NULL);
    } else {
        CHECK(!published && !private_map && !gpu.refs && !sg_active && !page_active);
        if (fault == OWNER_FREE || fault == CLOSE_FILE) {
            CHECK(!backing_live && !record(token, (u64[4]){0}));
            CHECK(owner_frees == 1 && close_calls == (fault == CLOSE_FILE));
        } else if (fault == SECOND_FILE) {
            record_is(token, COUNT, initial_reservation, 1, true);
            balance("second file still holds the record", sentinel + COUNT + initial_reservation);
            close_file(backing, &close_scope);
            CHECK(close_scope.release == backing && backing_live && !record(token, (u64[4]){0}));
            balance("deferred destroy still charged", sentinel + COUNT + initial_reservation);
            nv_rs_rmapi_finish_sysmem(&close_scope);
            CHECK(close_calls == 1 && owner_frees == 1);
        } else {
            record_is(token, COUNT, initial_reservation, 1, false);
            balance("refused first lookup", before + COUNT + initial_reservation);
            free_owner(NULL);
        }
    }
    CHECK(map_frees == s->putbacks && owner_frees == (fault == REUSE ? 2 : 1));
    CHECK(backing_frees == owner_frees && compete_calls == (fault == COMPETE));
    CHECK(index_frees == (s->index && fault != INDEX_BUDGET && fault != INDEX_METADATA));
    CHECK((!s->maps && !s->page) || unmaps || fault == DMA_MAP || fault == FALLBACK_DMA);

done:
    CHECK(!ledger_held && !gpu.held && !gpu.refs && !live_pages && !backing_live &&
          !private_map && !published && !close_scope.release && !nv_rs_rmapi_total_pending_dma_unmaps);
    record_is(sentinel_token, 41, 11, 1, false);
    balance("after give-back", before);
    printf("%s wipe=%d unlock=%d before=%llu after=%llu request=%llu map=%llu/%llu "
           "refusal=%llu give-back=%llu/%llu/%llu\n",
           s->name, wipe_before_lock, unlocked_dma_map, (unsigned long long)before,
           (unsigned long long)nv_rs_alloc_reg_total_pages(), (unsigned long long)requests,
           (unsigned long long)map_calls, (unsigned long long)page_maps, (unsigned long long)refusals,
           (unsigned long long)backing_frees, (unsigned long long)map_frees,
           (unsigned long long)index_frees);
}

int main(int argc, char **argv)
{
    test_name = "sentinel setup";
    backing = malloc(struct_size(backing, pages, COUNT));
    CHECK(backing);
    /* A live unrelated record exposes over-refunds even if the driver ledger
     * saturates subtraction at zero. Its own reservation must never move. */
    nv_rs_rmapi_alloc_lock_acquire();
    CHECK(nv_rs_alloc_reg_reserve(41, false, false, 0, 100000, 100000));
    CHECK(nv_rs_alloc_reg_reserve_map(11, false, 0, 100000, 100000));
    CHECK(nv_rs_alloc_reg_insert(&anchor, 41, 41, 11, false, &sentinel_token));
    nv_rs_rmapi_alloc_lock_release();
    sentinel = 52;
    bool ran = false;
    for (size_t i = 0; i < ARRAY_SIZE(scenarios); ++i) {
        if (argc == 1 || strcmp(argv[1], scenarios[i].name) == 0) {
            run_case(&scenarios[i]);
            ran = true;
        }
    }
    CHECK(ran);
    free(backing);
}
