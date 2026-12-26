use super::*;
use core::cell::Cell;
use nv_rs_core::le::idx::{put_u32, put_u64, u32 as word};
use nv_rs_core::rmapi::{
    channel::{
        self, ContextBuffer, Engine, GrObject, Instance, KernelIds, Phase, RamfcPolicy,
        CONTEXT_BUFFERS, RUNQUEUES,
    },
    gpu::ScrubWait,
    memory::{self, NoOs, VideoRegion, CLASS_SYSTEM, CLASS_VIDEO, PAGE_2M, PARAMS},
    server::RESOURCE_HANDLE_BASE,
    status,
};

#[test]
fn scrub_fast_nonstall_policy() {
    use nv_rs_core::rmapi::escape::{RM_ALLOC, RM_FREE};
    let invalidate = FastNonstallSyncGuard::needs_invalidation;

    let mut top = [0; 48];
    for class in [CLASS_VIDEO, CLASS_SYSTEM, 0x140] {
        put_u32(&mut top, 12, class);
        for len in 0..=48 {
            let packet = &top[..len];
            assert!(invalidate(RM_ALLOC, packet, false));
            assert_eq!(invalidate(RM_ALLOC, packet, true), len < 16 || class != CLASS_VIDEO);
            assert!(invalidate(RM_FREE, packet, false));
        }
    }
}

const OWNER: u64 = 123;
const CLIENT: u32 = 0xcafe_0001;
const DEVICE: u32 = 0xcafe_0002;
const WAIT_NS: u64 = 2_000_000_000;

thread_local! {
    static PAUSES: Cell<u32> = const { Cell::new(0) };
    static TIMEOUT: Cell<Option<(u32, u32)>> = const { Cell::new(None) };
    static CONTENTION: Cell<bool> = const { Cell::new(false) };
}

unsafe extern "C" {
    fn fixture_clock_set(now: u64);
}

struct Clock;
impl Clock {
    fn start() -> Self {
        unsafe { fixture_clock_set(1) };
        PAUSES.set(0);
        TIMEOUT.set(None);
        CONTENTION.set(false);
        Self
    }
}
impl Drop for Clock {
    fn drop(&mut self) {
        unsafe { fixture_clock_set(0) };
    }
}

fn advance(ns: u64) {
    unsafe { fixture_clock_set(crate::ga10x_gsp::now_ns() + ns) };
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_rmapi_scrub_pause(us: u32) -> bool {
    assert_eq!(us, 25 << PAUSES.get().min(3));
    PAUSES.set(PAUSES.get() + 1);
    handoff();
    advance(u64::from(us) * 1000);
    !matches!(HANDOFF.get(), Some((_, _, Action::Killed)))
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_rmapi_scrub_timeout(gpu: u32, seq: u32) {
    assert_eq!(TIMEOUT.replace(Some((gpu, seq))), None);
}

#[unsafe(no_mangle)]
extern "C" fn nv_rs_test_rmapi_contended() -> bool {
    CONTENTION.get()
}

#[derive(Default)]
struct ScrubEngine {
    done: Cell<u32>,
    inside: u32,
    inject: bool,
    stopped: bool,
    zeros: u32,
    rearmed: bool,
    submitted: Option<(u64, u64, u32)>,
}

impl Engine for ScrubEngine {
    // The host fixture replaces only the scrub operations and has no FIFO.
    fn has_engine(&self) -> bool {
        false
    }
    fn present(&self, _: u32) -> bool {
        false
    }
    fn kernel_ids(&mut self, _: u32) -> KernelIds {
        KernelIds {
            channel_blocks: 0,
            groups: 0,
            channels: 0,
        }
    }
    fn engine_runlist(&mut self, _: u32, _: u32) -> Option<u32> {
        None
    }
    fn ramfc_policy(&mut self, _: u32) -> RamfcPolicy {
        RamfcPolicy {
            flag_3f9: false,
            engine_mode_84c: None,
            subdevice: 0,
        }
    }
    fn timestamp(&mut self, _: u32) -> [u32; 2] {
        [0, 0]
    }
    fn dummy_page(&mut self, _: u32) -> Option<u64> {
        None
    }
    fn method_buffers_alloc(&mut self, _: u32, _: u32) -> Result<[u64; RUNQUEUES], NvStatus> {
        Err(status::NOT_SUPPORTED)
    }
    fn method_buffers_free(&mut self, _: u32, _: u32) {}
    fn instance_alloc(&mut self, _: u32, _: u32) -> Result<Instance, NvStatus> {
        Err(status::NOT_SUPPORTED)
    }
    fn instance_free(&mut self, _: u32, _: u32, _: Instance) {}
    fn instance_begin(&mut self, _: u32, _: Instance, _: Phase) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn instance_end(&mut self, _: u32, _: Instance, _: Phase) {}
    fn instance_flush(&mut self, _: u32, _: Instance) {}
    fn instance_write64(&mut self, _: u32, _: Instance, _: u32, _: u64) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn instance_zero(&mut self, _: u32, _: Instance, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn instance_write(&mut self, _: u32, _: Instance, _: &[(u32, u32)]) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn instance_modify(&mut self, _: u32, _: Instance, _: u32, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn userd_clear(&mut self, _: u32, _: u64, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn bind(&mut self, _: u32, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn enable(&mut self, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn disable(&mut self, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn channel_idle(&mut self, _: u32, _: u32) {}
    fn unbind(&mut self, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn channel_status(&mut self, _: u32, _: u32) -> u32 {
        0
    }
    fn bus_flush(&mut self, _: u32) {}
    fn runlist_flush(&mut self, _: u32) {}
    fn runlist_begin(&mut self, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn runlist_group(&mut self, _: u32, _: [u32; 4]) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn runlist_channel(&mut self, _: u32, _: [u32; 4]) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn runlist_submit(&mut self, _: u32, _: u32) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn timeslice_fields(&mut self, _: u32, _: u64) -> Result<(u8, u8), NvStatus> {
        Err(status::NOT_SUPPORTED)
    }
    fn set_timeslice(&mut self, _: u32, _: Option<u32>, _: u32, _: u64) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn preempt_group(&mut self, _: u32, _: u32, _: bool, _: Option<u32>) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn gr_object_alloc(&mut self, _: u32, _: &GrObject) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn gr_object_free(&mut self, _: u32, _: &GrObject) {}
    fn gr_context_buffers(
        &mut self,
        _: u32,
        _: u32,
        _: &mut [ContextBuffer; CONTEXT_BUFFERS],
    ) -> Result<usize, NvStatus> {
        Err(status::NOT_SUPPORTED)
    }

    fn video_scrub_channel(&mut self, gpu: u32) -> u64 {
        crate::gsp_route::scrub_channel(gpu)
    }
    fn video_scrub_active(&mut self, _: u32) -> bool {
        true
    }
    fn video_scrub_take_fault(&mut self, gpu: u32) -> Option<bool> {
        mem::take(&mut self.stopped).then(|| {
            ring::set_active(gpu, false);
            true
        })
    }
    fn video_scrub_sync_zero(&mut self, _: u32, _: u64, _: u64) -> NvStatus {
        self.zeros += 1;
        status::OK
    }
    fn video_scrub_rearm(&mut self, gpu: u32) -> bool {
        self.rearmed = true;
        ring::set_active(gpu, true);
        true
    }
    fn video_scrub_sample(&mut self, gpu: u32) -> Option<u32> {
        if self.inject {
            self.inject = false;
            let sample = crate::gsp_route::scrub_sample(gpu);
            self.stopped = true;
            return sample;
        }
        Some(self.done.get())
    }
    fn video_scrub_submit(&mut self, _: u32, base: u64, len: u64) -> bool {
        self.submitted = Some((base, len, self.done.get() + 1));
        true
    }
    fn video_scrub_chunks(&mut self, _: u32) -> usize {
        usize::from(self.submitted.is_some())
    }
    fn video_scrub_chunk(&mut self, _: u32, _: usize) -> (u64, u64, u32) {
        self.submitted.unwrap()
    }
    fn video_scrub_wait(&mut self, _: u32, seq: u32) -> NvStatus {
        self.inside += 1;
        self.done.set(seq);
        status::OK
    }
}

fn packet(client: u32, parent: u32, handle: u32, class: u32, param: bool) -> [u8; 48] {
    let mut top = [0; 48];
    for (i, w) in [client, parent, handle, class, u32::from(param)]
        .into_iter()
        .enumerate()
    {
        put_u32(&mut top, 4 * i, w);
    }
    top
}

fn alloc(node: *mut Node, engine: &mut ScrubEngine, top: &mut [u8], params: &mut [u8]) -> u32 {
    let value = unsafe {
        (*node).execute_full(
            &mut NoOs,
            engine,
            &Call {
                caller: Caller {
                    owner: OWNER,
                    pid: 0,
                    admin: false,
                    gpu_access: 1,
                    pinned: false,
                },
                escape: 0x2b,
                control_node: true,
            },
            top,
            params,
            &mut [],
            &mut UserWrites::default(),
        )
    };
    assert_eq!(value, 0);
    word(top, 40)
}

fn add_client(node: *mut Node, engine: &mut ScrubEngine, client: u32, device: u32) {
    assert_eq!(
        alloc(
            node,
            engine,
            &mut packet(client, 0, client, 0x41, false),
            &mut []
        ),
        0
    );
    let mut params = [0; 56];
    put_u32(&mut params, 4, client);
    params[48] = 2;
    assert_eq!(
        alloc(
            node,
            engine,
            &mut packet(client, client, device, 0x80, true),
            &mut params
        ),
        0
    );
}

fn boot() -> (TestRmapiNode, u32, ScrubEngine) {
    let node = test_rmapi_node();
    let gpu = RmapiGpu {
        domain: 1,
        bus: 0,
        slot: 0,
        function: 0,
        reserved: 0,
        vendor: 0x10de,
        device: 0x2204,
        irq: 0,
        bar0: 0x1000_0000,
        bar0_size: 0x0100_0000,
        bar1: 0x2000_0000,
        bar1_size: 0x1000_0000,
        bar2: 0,
        bar2_size: 0,
        subsystem_vendor: 0x10de,
        subsystem: 0x2204,
        revision: 0xa1,
        boot0: 0x1720_00a1,
        pci_class: 0x0300_00,
    };
    assert_eq!(unsafe { nv_rs_rmapi_gpu_add(node.node, &gpu) }, 0);
    let gpu = unsafe {
        (*node.node).gpu_open(0).unwrap();
        let node = &mut *node.node;
        let gpu = node.gpus.gpu_id_of_minor(0).unwrap();
        let region = VideoRegion {
            base: 0,
            last: PAGE_2M - 1,
        };
        node.gpus.facts_mut(gpu).unwrap().video = Some(region);
        assert!(node.classes.memory.arm_scrub(gpu));
        assert!(channel::zero_client_heap(
            &mut node.classes.memory,
            gpu,
            region,
            &mut |base, len, note| note(base, len, 8)
        ));
        gpu
    };
    let mut engine = ScrubEngine::default();
    add_client(node.node, &mut engine, CLIENT, DEVICE);
    (node, gpu, engine)
}

fn video(size: u64, physicality: u32) -> [u8; PARAMS] {
    let mut params = [0; PARAMS];
    put_u32(&mut params, 0, CLIENT);
    put_u32(&mut params, 24, (physicality << 27) | (3 << 23));
    put_u64(&mut params, 64, size);
    params
}

fn request(
    node: *mut Node,
    enabled: bool,
    top: &mut [u8],
    engine: &Cell<ScrubEngine>,
    params: &mut [u8],
    wait: impl FnMut(u32, u32, u64, &dyn Fn() -> bool) -> bool,
) -> u32 {
    let result = unsafe {
        execute_with_scrub_wait(
            node,
            enabled,
            top,
            |top| {
                let mut ce = engine.take();
                let st = alloc(node, &mut ce, top, params);
                engine.set(ce);
                st as i32
            },
            wait,
        )
    };
    assert_eq!(word(top, 40), result as u32);
    result as u32
}

#[test]
fn switch_selects_the_locked_or_deferred_allocator() {
    let _lock = lock_test_engine_pool();
    for enabled in [false, true] {
        let (node, gpu, engine) = boot();
        let engine = Cell::new(engine);
        let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
        let mut params = video(PAGE_2M, 2);
        let mut calls = 0;
        assert_eq!(
            request(
                node.node,
                enabled,
                &mut top,
                &engine,
                &mut params,
                |g, seq, _, live| {
                    assert_eq!((g, seq, live()), (gpu, 8, true));
                    assert!(unsafe { (*node.node).classes.scrub_wait == ScrubWait::Inside });
                    assert!(unsafe {
                        (*node.node)
                            .server
                            .object(CLIENT, RESOURCE_HANDLE_BASE)
                            .is_none()
                    });
                    calls += 1;
                    let ce = engine.take();
                    ce.done.set(seq);
                    engine.set(ce);
                    true
                }
            ),
            0
        );
        assert_eq!(calls, u32::from(enabled));
        assert_eq!(engine.take().inside, u32::from(!enabled));
        assert_eq!(word(&top, 8), RESOURCE_HANDLE_BASE);
    }
}

#[test]
fn large_scatter_probe_leaves_no_pages_or_reply_to_reuse() {
    let _lock = lock_test_engine_pool();
    let (node, gpu, engine) = boot();
    let engine = Cell::new(engine);
    let table = unsafe {
        let node = &mut *node.node;
        node.gpus
            .facts_mut(gpu)
            .unwrap()
            .video
            .as_mut()
            .unwrap()
            .last = 3 * PAGE_2M - 1;
        &mut node.classes.memory
    };
    table
        .insert(memory::Object {
            client: 1,
            handle: 2,
            gpu,
            size: PAGE_2M,
            backing: memory::Backing::Video {
                offset: PAGE_2M,
                bytes: PAGE_2M,
                page: PAGE_2M,
                pte_kind: 0,
                scatter_id: 0,
            },
            p2p: 0,
            device_read_only: false,
            duped: false,
        })
        .unwrap();

    let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
    let mut params = video(2 * PAGE_2M, 3);
    let saved = params;
    let original_top = top;
    let mut calls = 0;
    let run = |top: &mut [u8]| {
        assert_eq!(params, saved);
        assert_eq!(top, original_top);
        let mut ce = engine.take();
        alloc(node.node, &mut ce, top, &mut params);
        engine.set(ce);
        0
    };
    let result = unsafe {
        execute_with_scrub_wait(node.node, true, &mut top, run, |_, seq, _, _| {
            calls += 1;
            assert!((*node.node)
                .classes
                .memory
                .find(CLIENT, RESOURCE_HANDLE_BASE)
                .is_none());
            let mut ce = engine.take();
            ce.done.set(seq);
            // Allocate an unrelated root while the waiter holds only value state.
            let st = alloc(
                node.node,
                &mut ce,
                &mut packet(CLIENT + 8, 0, CLIENT + 8, 0x41, false),
                &mut [],
            );
            assert_eq!(st, 0);
            engine.set(ce);
            true
        })
    };
    assert_eq!((result, word(&top, 40), calls), (0, 0, 1));
    let table = unsafe { &(*node.node).classes.memory };
    let object = table.find(CLIENT, word(&top, 8)).unwrap();
    // Head slot 1 is reusable because the speculative scatter chain was freed.
    assert!(matches!(
        object.backing,
        memory::Backing::Video {
            page: PAGE_2M,
            scatter_id: 1,
            ..
        }
    ));
    let mut ranges = std::vec::Vec::new();
    table
        .visit_video_range(&object, 0, 2 * PAGE_2M, |_, base, len| {
            ranges.push((base, len));
            Ok(())
        })
        .unwrap();
    assert_eq!(ranges, [(0, PAGE_2M), (2 * PAGE_2M, PAGE_2M)]);
}

#[test]
fn concurrent_handle_advance_is_never_rewound() {
    let _lock = lock_test_engine_pool();
    let (node, _, engine) = boot();
    let engine = Cell::new(engine);
    let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
    let mut params = video(PAGE_2M, 2);
    assert_eq!(
        request(
            node.node,
            true,
            &mut top,
            &engine,
            &mut params,
            |_, seq, _, _| {
                let mut other = 0;
                unsafe {
                    (*node.node)
                        .server
                        .alloc_internal_resource(CLIENT, DEVICE, &mut other, 0x3e)
                }
                .unwrap();
                assert_eq!(other, RESOURCE_HANDLE_BASE + 1);
                let ce = engine.take();
                ce.done.set(seq);
                engine.set(ce);
                true
            }
        ),
        0
    );
    assert_eq!(word(&top, 8), RESOURCE_HANDLE_BASE + 2);
}

#[test]
fn destroyed_and_recreated_client_never_inherits_a_wait() {
    let _lock = lock_test_engine_pool();
    let (node, _, engine) = boot();
    let engine = Cell::new(engine);
    let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
    let mut params = video(PAGE_2M, 2);
    assert_eq!(
        request(
            node.node,
            true,
            &mut top,
            &engine,
            &mut params,
            |_, seq, _, live| {
                let mut ce = engine.take();
                unsafe { (*node.node).close_with(&mut NoOs, OWNER) };
                assert!(!live());
                add_client(node.node, &mut ce, CLIENT, DEVICE);
                assert!(!live());
                ce.done.set(seq);
                engine.set(ce);
                true
            }
        ),
        status::INSUFFICIENT_RESOURCES.0
    );
    assert_eq!(word(&top, 8), RESOURCE_HANDLE_BASE);
    assert_eq!(
        unsafe { (*node.node).server.handle_cursor(CLIENT) },
        Some(0)
    );
    assert!(unsafe {
        (*node.node)
            .server
            .object(CLIENT, RESOURCE_HANDLE_BASE)
            .is_none()
    });
}

#[test]
fn timeout_keeps_the_failed_reply_and_handle() {
    let _lock = lock_test_engine_pool();
    let (node, gpu, engine) = boot();
    let engine = Cell::new(engine);
    let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
    let mut params = video(PAGE_2M, 2);
    let _clock = Clock::start();
    assert_eq!(
        request(
            node.node,
            true,
            &mut top,
            &engine,
            &mut params,
            |g, seq, _, live| {
                wait_for_video_scrub(g, seq, live, || {
                    advance(100_000);
                    Some(false)
                })
            }
        ),
        status::INSUFFICIENT_RESOURCES.0
    );
    assert_eq!(TIMEOUT.get(), Some((gpu, 8)));
    assert!(crate::ga10x_gsp::now_ns() >= WAIT_NS);
    assert!(crate::ga10x_gsp::now_ns() <= WAIT_NS + 1_000_000);
    assert!(PAUSES.get() > 0);
    assert_eq!(word(&top, 8), RESOURCE_HANDLE_BASE);
    assert_eq!(
        unsafe { (*node.node).server.handle_cursor(CLIENT) },
        Some(1)
    );
}

#[test]
fn check_once_before_sleep() {
    let _clock = Clock::start();
    assert!(wait_for_video_scrub(1, 3, &|| true, || Some(true)));
    assert_eq!(PAUSES.get(), 0);
    let mut_start = crate::ga10x_gsp::now_ns();
    assert!(wait_for_video_scrub(1, 3, &|| true, || {
        advance(2_000);
        Some(crate::ga10x_gsp::now_ns() - mut_start >= 20_000)
    }));
    assert_eq!(PAUSES.get(), 1);
}

#[test]
fn after_two_seconds_the_next_attempt_stays_locked() {
    let _lock = lock_test_engine_pool();
    let (node, gpu, mut engine) = boot();
    let (other, other_device, other_memory) = (CLIENT + 16, DEVICE + 16, DEVICE + 17);
    add_client(node.node, &mut engine, other, other_device);
    let engine = Cell::new(engine);
    let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
    let mut params = video(PAGE_2M, 2);
    let _clock = Clock::start();
    let mut waits = 0;
    assert_eq!(
        request(
            node.node,
            true,
            &mut top,
            &engine,
            &mut params,
            |g, seq, _, _| {
                waits += 1;
                assert_eq!((waits, g, seq), (1, gpu, 8));
                advance(WAIT_NS);
                let mut ce = engine.take();
                ce.done.set(seq);
                let mut other_top = packet(other, other_device, other_memory, CLASS_VIDEO, true);
                let mut other_params = video(PAGE_2M, 2);
                assert_eq!(
                    alloc(node.node, &mut ce, &mut other_top, &mut other_params),
                    0
                );
                let mut free = [0; 16];
                put_u32(&mut free, 0, other);
                put_u32(&mut free, 4, other_device);
                put_u32(&mut free, 8, other_memory);
                assert_eq!(
                    unsafe {
                        (*node.node).execute_full(
                            &mut NoOs,
                            &mut ce,
                            &Call {
                                caller: Caller {
                                    owner: OWNER,
                                    pid: 0,
                                    admin: false,
                                    gpu_access: 1,
                                    pinned: false,
                                },
                                escape: 0x29,
                                control_node: true,
                            },
                            &mut free,
                            &mut [],
                            &mut [],
                            &mut UserWrites::default(),
                        )
                    },
                    0
                );
                assert_eq!(word(&free, 12), 0);
                assert_eq!(ce.submitted, Some((0, PAGE_2M, seq + 1)));
                engine.set(ce);
                true
            }
        ),
        0
    );
    let ce = engine.take();
    assert_eq!((waits, ce.inside, ce.done.get()), (1, 1, 9));
}

#[test]
fn sysmem_preflight_is_inert_for_replayed_video() {
    let _lock = lock_test_engine_pool();
    let (node, _, _engine) = boot();
    let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
    let mut params = video(PAGE_2M, 2);
    let orig = (top, params);
    let mut plan = SysmemPlan::default();
    unsafe {
        nv_rs_rmapi_plan_sysmem(
            node.node,
            OWNER,
            false,
            true,
            0x2b,
            top.as_mut_ptr(),
            top.len(),
            params.as_mut_ptr(),
            params.len(),
            &mut plan,
        );
    }
    assert_eq!(plan.count, 0);
    assert_eq!((top, params), orig);
    // A real SYSTEM request bypasses the deferred allocator even with the switch on.
    put_u32(&mut top, 12, CLASS_SYSTEM);
    let mut runs = 0;
    unsafe {
        execute_with_scrub_wait(
            node.node,
            true,
            &mut top,
            |_| {
                runs += 1;
                assert!((*node.node).classes.scrub_wait == ScrubWait::Inside);
                0
            },
            |_, _, _, _| panic!("SYSTEM must never defer"),
        );
    }
    assert_eq!(runs, 1);
}

use crate::ga10x_scrub::unlocked_wait_tests as ring;

unsafe extern "C" {
    fn fixture_clock_step(ns: u64);
    fn fixture_set_suspend_dma_revoked(revoked: bool);
}

#[derive(Clone, Copy, PartialEq)]
enum Action {
    Complete,
    Gone,
    Stall,
    ClientGone,
    Killed,
    Locked,
    Ready,
    Refused,
    Free,
}

thread_local! {
    static DEPTH: Cell<u32> = const { Cell::new(0) };
    static HANDOFF: Cell<Option<(*mut Node, u32, Action)>> = const { Cell::new(None) };
    static BAD_DEPTH: Cell<bool> = const { Cell::new(false) };
}

fn handoff() {
    if let Some((node, gpu, action)) = HANDOFF.get() {
        BAD_DEPTH.set(BAD_DEPTH.get() || DEPTH.replace(0) != 1);
        match action {
            Action::Complete | Action::Killed => ring::complete(gpu),
            Action::Gone => unsafe { fixture_set_suspend_dma_revoked(true) },
            Action::ClientGone => unsafe {
                (*node).close_with(&mut NoOs, OWNER);
            },
            _ => {}
        }
        BAD_DEPTH.set(BAD_DEPTH.get() || DEPTH.replace(1) != 0);
    }
}

fn bridge(node: *mut Node, gpu: u32, action: Action) -> u32 {
    let enabled = action != Action::Locked;
    let escape = if action == Action::Free { 0x29 } else { 0x2b };
    let mut top = packet(
        CLIENT,
        DEVICE,
        if action == Action::Free {
            DEVICE + 2
        } else {
            DEVICE + 1
        },
        CLASS_VIDEO,
        true,
    );
    let mut params = video(
        if action == Action::Refused {
            PAGE_2M * 2
        } else {
            PAGE_2M
        },
        2,
    );
    let mut writes = [const { mem::MaybeUninit::<RmapiWrite>::uninit() }; 3];
    let _clock = Clock::start();
    DEPTH.set(1);
    BAD_DEPTH.set(false);
    HANDOFF.set(Some((node, gpu, action)));
    unsafe { fixture_clock_step(10_000) };
    let rc = unsafe {
        nv_rs_rmapi_execute(
            node,
            OWNER,
            OWNER,
            false,
            true,
            1,
            escape,
            top.as_mut_ptr(),
            if action == Action::Free {
                16
            } else {
                top.len()
            },
            params.as_mut_ptr(),
            if action == Action::Free {
                0
            } else {
                params.len()
            },
            ptr::null_mut(),
            0,
            writes.as_mut_ptr().cast(),
            &mut 0,
            ptr::null_mut(),
            enabled,
            &mut 0,
            ptr::null_mut(),
        )
    };
    unsafe {
        fixture_clock_step(0);
        fixture_set_suspend_dma_revoked(false);
        assert!((*node).classes.scrub_wait == ScrubWait::Inside);
    }
    HANDOFF.set(None);
    assert_eq!(DEPTH.replace(0), 1);
    assert!(!BAD_DEPTH.get());
    assert_eq!(
        PAUSES.get() > 0,
        !matches!(
            action,
            Action::Locked | Action::Ready | Action::Refused | Action::Free
        )
    );
    assert_eq!(TIMEOUT.get(), (action == Action::Stall).then_some((gpu, 8)));
    assert_eq!(rc, 0);
    word(&top, if action == Action::Free { 12 } else { 40 })
}

#[test]
fn scrub_bridge() {
    let _lock = lock_test_engine_pool();
    for action in [
        Action::Complete,
        Action::Gone,
        Action::Stall,
        Action::Killed,
        Action::ClientGone,
    ] {
        let (node, gpu, _) = boot();

        ring::with_ring(gpu, || {
            let st = bridge(node.node, gpu, action);
            assert_eq!(
                st,
                if action == Action::Complete {
                    0
                } else {
                    status::INSUFFICIENT_RESOURCES.0
                }
            );
        });
    }
}

#[test]
fn scrub_bridge_locked() {
    let _lock = lock_test_engine_pool();
    let (node, gpu, _) = boot();
    ring::with_ring(gpu, || {
        assert_ne!(bridge(node.node, gpu, Action::Refused), 0);
        assert_eq!(
            bridge(node.node, gpu, Action::Locked),
            status::INSUFFICIENT_RESOURCES.0
        );
        ring::complete(gpu);
        assert_eq!(bridge(node.node, gpu, Action::Ready), 0);
        let _ = bridge(node.node, gpu, Action::Free);
        let _ = bridge(node.node, gpu, Action::Locked);
    });
}

#[test]
fn scrub_turns() {
    let _clock = Clock::start();
    let checks = Cell::new(0);
    assert!(!wait_for_video_scrub(1, 8, &|| true, || {
        checks.set(checks.get() + 1);
        assert!(checks.get() <= 10004);
        Some(false)
    }));
    assert_eq!(PAUSES.get(), 10003);
    assert_eq!(checks.get(), 10004);
    eprintln!(
        "two seconds: {} acquisitions including entry, {} checks",
        PAUSES.get() + 1,
        checks.get()
    );
}

#[test]
fn scrub_bridge_no_retry_when_absent() {
    let _clock = Clock::start();
    assert!(!wait_for_video_scrub(1, 8, &|| true, || None));
    assert_eq!(PAUSES.get(), 0);
    assert_eq!(TIMEOUT.get(), None);
}

#[test]
fn scrub_fault_after_sample() {
    let _lock = lock_test_engine_pool();
    for held in [false, true] {
        let (node, gpu, mut ce) = boot();
        ring::with_ring(gpu, || {
            if held {
                assert!(unsafe {
                    (*node.node).classes.memory.mark_scrubbing(gpu, PAGE_2M, channel::RECOVERY_ZERO_BYTES, 9)
                });
            }
            ce.inject = true;
            let mut top = packet(CLIENT, DEVICE, 0, CLASS_VIDEO, true);
            unsafe { (*node.node).classes.scrub_wait = ScrubWait::Outside };
            assert_ne!(alloc(node.node, &mut ce, &mut top, &mut video(PAGE_2M, 2)), 0);
            let wait = unsafe { mem::take(&mut (*node.node).classes.scrub_wait) };
            let ScrubWait::Owed { gpu, seq, channel } = wait else { panic!("missing fence") };
            assert_eq!((seq, channel), (8, 7));
            let early = ce.zeros;
            // Another allocation settles the fault before the first poll.
            let mut other = packet(CLIENT, DEVICE, DEVICE + 3, CLASS_VIDEO, true);
            let _ = alloc(node.node, &mut ce, &mut other, &mut video(PAGE_2M, 2));
            assert_eq!(ce.rearmed, !held);
            assert_eq!(crate::gsp_route::scrub_wait_over(gpu, seq, channel)(), Some(true));
            assert_eq!(early, 0, "settled before handoff, held={held}");
        });
    }
}
