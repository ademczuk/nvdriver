//! GA10x kernel-side memory for a GPU run by GSP-RM 580.178.04.
//!
//! With GSP-RM, NVIDIA's kernel side keeps client video memory, page tables and CPU mappings; GSP-RM keeps the
//! engines. This is that memory side (NVIDIA: `gpu_gspclient.c`, `kern_bus_gm107.c`, `kern_gmmu_tu102.c`; nouveau
//! `r535_bar_bar1_init`, `r535_mmu_vaspace_new`):
//!  - facts from `GET_GSP_STATIC_INFO`: the FB regions, GSP-RM's BAR1 / BAR2 root page directories, its internal
//!    client / device / subdevice, the GPU UUID, the engines exposed;
//!  - video memory reached through the BAR0 window (`NV_PBUS_BAR0_WINDOW` 0x1700, 1 MiB at BAR0 0x700000;
//!    `kbusSetBAR0WindowVidOffset_GM107` is still the GA102 path);
//!  - an allocator for kernel-side objects carved from the client heap (page tables, instance blocks, context
//!    buffers): 4 KiB pages, first fit in a bitmap, returned with their objects;
//!  - the BAR1 window: video memory 1:1 under GSP-RM's BAR1 root, 2 MiB pages (MMU format version 2: PDE =
//!    address >> 4 | aperture << 1, a 2 MiB PTE in the low half of a 16-byte PDE0 entry = address >> 4 | valid);
//!  - Hopper and later (`v3`): the window register moved (`NV_XAL_EP_BAR0_WINDOW`, `kbusSetBAR0WindowVidOffset_GH100`)
//!    and the tables are MMU format version 3, with one more directory level above (PDE4, `kgmmuFmtInitLevels_GH10X`);
//!  - TLB invalidates through `NV_VIRTUAL_FUNCTION_PRIV_MMU_INVALIDATE` (`kgmmuCommitTlbInvalidate_TU102`);
//!  - VA spaces whose page tables the kernel side owns, with GSP-RM's server-reserved range.
//!
//! Callers hold the RM API node's lock, or are the boot before the GPU is published.
use core::ffi::c_void;

use crate::ga10x_gsp::{Bytes, Regs, EINVAL, EIO, ENOMEM, ENOSPC, ETIMEDOUT};
use nv_rs_core::gpu::ga10x_gsp::{self as fw, VfTlbInvalidate};
use nv_rs_core::uvm::mmu_v3;

unsafe extern "C" {
    fn nv_rs_pci_context_wc_flush();
    fn nv_rs_ga10x_bar0_fill32(pci: *mut c_void, offset: u64, value: u32, count: u32) -> i32;
    fn nv_rs_ga10x_bar0_write_vram_ptes(
        pci: *mut c_void,
        offset: u64,
        phys_start: u64,
        step_bytes: u64,
        flags: u64,
        count: u32,
    ) -> i32;
    fn nv_rs_ga10x_bar0_write_sysmem_ptes(
        pci: *mut c_void,
        offset: u64,
        dmas: *const u64,
        flags: u64,
        count: u32,
    ) -> i32;
    fn nv_rs_pci_bar1_map(pci: *mut c_void, offset: u64, bytes: u64) -> i32;
    fn nv_rs_pci_bar1_unmap(pci: *mut c_void);
    fn nv_rs_pci_bar1_read32(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_bar1_write32(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_pci_bar1_zero(pci: *mut c_void, offset: u64, bytes: u64) -> i32;
    fn nv_rs_pci_bar1_wc_map(pci: *mut c_void, offset: u64, bytes: u64) -> i32;
    fn nv_rs_pci_bar1_wc_unmap(pci: *mut c_void);
    fn nv_rs_pci_bar1_wc_read64(pci: *mut c_void, rel_off: u64, value: *mut u64) -> i32;
    fn nv_rs_pci_pte_write_runs() -> bool;
    fn nv_rs_pci_pte_large_vram() -> bool;
    fn nv_rs_pci_bar1_wc_write64(pci: *mut c_void, rel_off: u64, value: u64, last: bool) -> i32;
    fn nv_rs_pci_bar1_wc_write_words(
        pci: *mut c_void,
        rel_off: u64,
        words: *const u32,
        count: u32,
    ) -> i32;
    fn nv_rs_pci_bar1_wc_fill32(pci: *mut c_void, rel_off: u64, value: u32, count: u32) -> i32;
    fn nv_rs_pci_bar1_wc_write_vram_ptes(
        pci: *mut c_void,
        rel_off: u64,
        phys_start: u64,
        step_bytes: u64,
        flags: u64,
        count: u32,
    ) -> i32;
    fn nv_rs_pci_bar1_wc_write_sysmem_ptes(
        pci: *mut c_void,
        rel_off: u64,
        dmas: *const u64,
        flags: u64,
        count: u32,
    ) -> i32;
}

const PBUS_BAR0_WINDOW: u32 = 0x1700;
/// The same window from Hopper on; video memory only, so without a target field.
const XAL_EP_BAR0_WINDOW: u32 = 0x10_fd40;
const PRAMIN: u32 = 0x70_0000;
/// The page of `NV_VIRTUAL_FUNCTION_DOORBELL` (0x30090). Reached as coherent system memory of kind SMSKED_MESSAGE.
const VF_DOORBELL_PAGE: u64 = 0x3_0000;
const BAR1_DOORBELL_BYTES: u64 = 0x1_0000;

/// Queried boot footprints passed to [`Ga10xMem::init`] to size and place the internal VRAM pool.
pub(crate) struct PoolFootprint {
    pub gr_global_bytes: u64,
    pub gr_global_max_align: u64,
    pub gr_ctx_bytes: u64,
    pub has_display: bool,
}
/// `SPLIT_VAS_SERVER_RM_MANAGED_VA_START` / `_SIZE`: GSP-RM's range in a kernel-managed VA space.
pub(crate) const SPLIT_VAS_START: u64 = 0x1_0000_0000;
pub(crate) const SPLIT_VAS_SIZE: u64 = 0x2000_0000;

/// MMU v2 PDE to video memory: address 53:8 = pa >> 12 (pa >> 4), aperture 2:1 = 1.
pub(crate) const fn pde_vid(pa: u64) -> u64 {
    (pa >> 4) | 0x2
}

/// MMU v2 sparse PDE (PD3/PD2/PD1) and PD0 `DUAL_PDE` low qword (`kgmmuFmtFamiliesInit_GM200`
/// 0x290490..0x290624): `APERTURE = INVALID (0)`, `VOL = TRUE (1 << 3)`.
pub(crate) const SPARSE_PDE: u64 = 0x8;

/// MMU v2 sparse PTE (`make_sparse_pte_pascal` / `NV_MMU_VER2_PTE`): `VALID = FALSE (0)`,
/// `VOL = TRUE (1 << 3)`. Reads return 0 and writes are silently dropped without MMU fault.
pub(crate) const SPARSE_PTE: u64 = 0x8;

/// The memory side of one GA10x GPU. Valid all-zero.
pub(crate) struct Ga10xMem {
    pub regs: Regs,
    /// Hopper and later: MMU format version 3 (`MmuFormat::Ver3`).
    pub v3: bool,
    /// GB20x range-map policy; earlier MMU v3 GPUs retain their existing encoding.
    pub gb20x: bool,
    /// Per-chip sysmembar flush transport (stock 580.178.04 `kbusSendSysmembarSingle`).
    pub flush_mode: fw::SysmembarFlush,
    pub info: fw::StaticInfo,
    pub bar1_phys: u64,
    pub bar1_size: u64,
    /// User video memory nvdriver's allocator hands out: `[client_base, client_last]`.
    pub client_base: u64,
    pub client_last: u64,
    /// Effective `vram_limit_mb` / `vram_limit_mb_map` ceiling in bytes (0 = uncapped).
    pub vram_limit_bytes: u64,
    pub int_floor: u64,
    pub int_top: u64,
    /// The user register access map GSP-RM reports, which the stock CPU-RM's reserved heap includes
    /// (`Ga10xGpu::user_register_access_map`); 0 before the query or when GSP-RM reports none.
    pub access_map: u64,
    pub pma_extra_context: u64,
    /// The GPU's display is not fused off, so the stock CPU-RM has a KernelDisplay and its reserved memory holds
    /// display instance memory (`fb_heap_gmc::cpu_rm_reserved`).
    pub has_display: bool,
    map: *mut u64,
    pub int_used: u64,
    pub int_peak: u64,
    int_pages: usize,
    /// VRAM [0, bar1_mapped) is at BAR1 [0, bar1_mapped).
    pub bar1_mapped: u64,
    /// True when `[int_floor, int_top)` is write-combining mapped through BAR1 (`nv_rs_pci_bar1_wc_*`).
    pt_wc: bool,
    large_leaf_noted: bool,
    large_split_noted: bool,
    large_split_warned: bool,
    // A blocked walker settles this before it can create another restore obligation.
    large_restore: Option<fw::V3LeafRestore>,
    /// Where the doorbell page is in BAR1 (MMU format version 3), 0 = nowhere.
    pub bar1_doorbell: u64,
    /// A TU10x / TU11x, GA100, Ada or GB20x GPU: its engines are exposed by NVIDIA's rule (`gsp_split_turing`), not by the
    /// RTX 3090's answers.
    pub ce_class_db: bool,
    /// SEC2 is an exposed engine: the static 580 class database of the board has a SEC2 class (AD106M [O]), set
    /// in `class_list_580_boot`. False on Turing, GB20x and the 615/GMC path (no evidence there).
    pub sec2_class: bool,
    /// Turing: `NV2080_CTRL_CE_UPDATE_CLASS_DB_PARAMS.stubbedCeMask` (bit i: COPYi has no physical engine), with
    /// the copy engines GSP-RM gave no runlist added.
    pub ce_stubbed: u32,
    /// Direct-mapped CPU-side cache of `(root, va >> 29, pd0_pa)` avoiding 3 BAR1 WC reads
    /// (`PD3 -> PD2 -> PD1`) on repeated maps/unmaps in the same 512 MiB region.
    pd0_cache: [(u64, u64, u64); 64],
    /// Which `init` of any GPU this allocator is (never 0): a table it handed out goes back only to it.
    pub generation: u32,
}

/// The last [`Ga10xMem::generation`] handed out.
static GENERATION: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// [`Ga10xMem::pt_window`]: the kernel-side area through the BAR1 write-combined window, written without the
/// allocator. Valid until that allocator's [`Ga10xMem::fini`] unmaps it; a UVM page tree drops its copy before then,
/// under the UVM lock it writes under (`uvm_node::nv_rs_uvm_vid_area_lost`).
#[derive(Clone, Copy)]
pub(crate) struct PtWindow {
    pci: *mut c_void,
    floor: u64,
    top: u64,
}

impl PtWindow {
    /// One 8-byte entry at FB address `fb`; false: not written (`fb` unaligned or outside the area, or the write
    /// failed).
    pub fn wr64(&self, fb: u64, v: u64) -> bool {
        (fb & 7) == 0
            && fb >= self.floor
            && fb.checked_add(8).is_some_and(|end| end <= self.top)
            && unsafe { nv_rs_pci_bar1_wc_write64(self.pci, fb - self.floor, v, true) } == 0
    }

    /// One 8-byte entry at FB address `fb`, through the same BAR1 window as [`Self::wr64`]. `None`: `fb` is
    /// unaligned or outside the area, or the read failed. A failed read is not a zero entry.
    pub fn rd64(&self, fb: u64) -> Option<u64> {
        if (fb & 7) != 0 || fb < self.floor || !fb.checked_add(8).is_some_and(|end| end <= self.top) {
            return None;
        }
        let mut v = 0u64;
        if unsafe { nv_rs_pci_bar1_wc_read64(self.pci, fb - self.floor, &mut v) } == 0 {
            Some(v)
        } else {
            None
        }
    }
}

impl Ga10xMem {
    pub fn needs_leaf_restore(&self, root: u64) -> bool {
        self.large_restore.as_ref().is_some_and(|r| r.root == root)
    }

    pub fn forget_leaf_restore(&mut self, root: u64) {
        if self.needs_leaf_restore(root) {
            self.large_restore = None;
        }
    }

    /// The stock CPU-RM's `HEAP_SIZE` (CUDA's total memory); 0 when no modeled region table is available.
    pub fn pma_total(&self) -> u64 {
        let reserved = nv_rs_core::gpu::fb_heap_gmc::cpu_rm_reserved(self.has_display, self.v3);
        self.info
            .pma
            .total(self.access_map, reserved, self.pma_extra_context)
    }

    #[inline(never)]
    pub fn init(
        &mut self,
        pci: *mut c_void,
        info: fw::StaticInfo,
        bar1_phys: u64,
        bar1_size: u64,
        v3: bool,
        pool: &PoolFootprint,
    ) -> Result<(), i32> {
        self.regs = Regs(pci);
        self.v3 = v3;
        self.large_leaf_noted = false;
        self.large_split_noted = false;
        self.large_split_warned = false;
        self.large_restore = None;
        self.has_display = pool.has_display;
        self.info = info;
        self.bar1_phys = bar1_phys;
        self.bar1_size = bar1_size;
        let (bar1_usable, bar1_pt_bytes) =
            fw::bar1_usable_and_pt_bytes(bar1_size, info.fb_length, v3).unwrap_or((0, 0));
        let limit_mb = crate::adapter_start::effective_vram_limit_mb(pci);
        let Some(plan) = fw::plan_internal_vram_split(fw::InternalVramSpec {
            heap_base: info.heap_base,
            heap_limit: info.heap_limit,
            bar1_usable,
            vram_limit_mb: limit_mb,
            gr_global_bytes: pool.gr_global_bytes,
            gr_global_max_align: pool.gr_global_max_align,
            gr_ctx_bytes: pool.gr_ctx_bytes,
            bar1_pt_bytes,
            has_display: pool.has_display,
        }) else {
            crate::ga10x_gsp::error(
                pci,
                b"FB region too small for heap split (base, limit, console bytes, VRAM limit MiB)\0",
                info.heap_base, info.heap_limit, info.console_mem_size, u64::from(limit_mb),
            );
            return Err(ENOSPC);
        };
        self.int_pages = (plan.internal_bytes >> 12) as usize;
        self.int_floor = plan.int_floor;
        self.int_top = plan.int_top;
        self.client_base = plan.client_base;
        self.client_last = plan.client_last;
        self.vram_limit_bytes =
            nv_rs_core::mmu::vram::effective_vram_limit_bytes(info.fb_length, limit_mb);
        let p = crate::ga10x_gsp::alloc_zeroed(self.int_pages / 8).cast::<u64>();
        if p.is_null() {
            return Err(ENOMEM);
        }
        self.map = p;
        self.generation = GENERATION.fetch_add(1, core::sync::atomic::Ordering::Relaxed).wrapping_add(1).max(1);
        Ok(())
    }

    pub fn fini(&mut self) {
        for entry in &mut self.pd0_cache {
            *entry = core::hint::black_box((0, 0, 0));
        }
        if self.pt_wc {
            unsafe { nv_rs_pci_bar1_wc_unmap(self.regs.0) };
            self.pt_wc = false;
        }
        if !self.map.is_null() {
            crate::ga10x_gsp::note(
                self.regs.0,
                b"kernel-side video memory: peak, in use at teardown, reserved\0",
                self.int_peak,
                self.int_used,
                (self.int_pages as u64) << 12,
                0,
            );
            crate::ga10x_gsp::free(self.map.cast());
            self.map = core::ptr::null_mut();
        }
    }

    /// The kernel-side area of a test: 64 pages from `floor` for each word of `map`, in the memory of `fixture_vram`.
    #[cfg(test)]
    pub(crate) fn test_set_pool(&mut self, floor: u64, map: &mut [u64]) {
        self.map = map.as_mut_ptr();
        self.int_pages = map.len() * 64;
        self.int_floor = floor;
        self.int_top = floor + ((self.int_pages as u64) << 12);
        self.pt_wc = true;
    }

    #[inline(always)]
    fn pt_wc_off(&self, fb: u64, bytes: u64) -> Option<u64> {
        if self.pt_wc
            && fb >= self.int_floor
            && fb.checked_add(bytes).is_some_and(|end| end <= self.int_top)
        {
            Some(fb - self.int_floor)
        } else {
            None
        }
    }

    // ---- video memory through the BAR0 window ----

    /// Points the 1 MiB window at `fb` (64 KiB steps), propagating BAR0 access errors; returns the BAR0 offset of `fb`.
    fn try_window(&self, fb: u64) -> Result<u32, i32> {
        let want = (fb >> 16) as u32; // TARGET (25:24) 0: video memory
        let reg = if self.v3 {
            XAL_EP_BAR0_WINDOW
        } else {
            PBUS_BAR0_WINDOW
        };
        if self.regs.try_rd(reg)? != want {
            self.regs.try_wr(reg, want)?;
            let _ = self.regs.try_rd(reg)?;
        }
        Ok(PRAMIN + (fb & 0xffff) as u32)
    }

    /// Points the 1 MiB window at `fb` (64 KiB steps); returns the BAR0 offset of `fb`.
    fn window(&self, fb: u64) -> u32 {
        self.try_window(fb)
            .unwrap_or(PRAMIN + (fb & 0xffff) as u32)
    }

    pub fn rd32(&self, fb: u64) -> u32 {
        let a = self.window(fb);
        self.regs.rd(a)
    }

    pub fn try_rd32(&self, fb: u64) -> Result<u32, i32> {
        let a = self.try_window(fb)?;
        self.regs.try_rd(a)
    }

    pub fn wr32(&self, fb: u64, v: u32) {
        let a = self.window(fb);
        self.regs.wr(a, v);
    }

    pub fn try_wr32(&self, fb: u64, v: u32) -> Result<(), i32> {
        let a = self.try_window(fb)?;
        self.regs.try_wr(a, v)
    }

    /// Writes `words` sequentially within a single 64 KiB BAR0 window (or via BAR1 WC when in kernel pool).
    pub fn wr32_words(&self, fb: u64, words: &[u32]) {
        if words.is_empty() {
            return;
        }
        if let Some(rel) = self.pt_wc_off(fb, (words.len() as u64) * 4) {
            if unsafe {
                nv_rs_pci_bar1_wc_write_words(self.regs.0, rel, words.as_ptr(), words.len() as u32)
            } == 0
            {
                return;
            }
        }
        let a = self.window(fb);
        for (i, &w) in words.iter().enumerate() {
            self.regs.wr(a + (i as u32) * 4, w);
        }
    }

    /// Drains any posted BAR1 WC page-table writes (matching `kbusFlushSingle_GV100` BAR1 readback).
    pub fn drain_bar1_wc(&self) {
        if self.pt_wc {
            let mut dummy = 0u64;
            let _ = unsafe { nv_rs_pci_bar1_wc_read64(self.regs.0, 0, &mut dummy) };
        }
    }

    /// Drains any posted BAR1 WC page-table writes and pulses the direct-MMIO sysmembar flush
    /// (`NV_XAL_EP_ZB_UFLUSH_FB_FLUSH` `0x10f800`/`0x10f804` for [`fw::SysmembarFlush::XalUflush`]
    /// or `NV_UFLUSH_FB_FLUSH` `0x70000` for [`fw::SysmembarFlush::LegacyUflush`]). Chips that
    /// require GSP control `0x2080_0a70` ([`fw::SysmembarFlush::GspControl`], GH100/GB100/GB102)
    /// must call [`crate::ga10x::Ga10x::fb_flush`] and fail closed here with `EOPNOTSUPP`.
    pub fn fb_flush(&self) -> Result<(), i32> {
        self.drain_bar1_wc();
        let ok = match self.flush_mode {
            fw::SysmembarFlush::XalUflush => {
                let start = self.regs.rd(fw::XAL_UFLUSH_FB_FLUSH);
                fw::xal_fb_flush_wait(
                    start,
                    || self.regs.rd(fw::XAL_UFLUSH_FB_FLUSH_COMPLETED),
                    crate::ga10x_gsp::now_ns,
                    || crate::ga10x_gsp::busy_us(1),
                )
            }
            fw::SysmembarFlush::LegacyUflush => {
                self.regs.wr(fw::UFLUSH_FB_FLUSH, 1);
                fw::fb_flush_wait(
                    || self.regs.rd(fw::UFLUSH_FB_FLUSH),
                    crate::ga10x_gsp::now_ns,
                    || crate::ga10x_gsp::busy_us(1),
                )
            }
            fw::SysmembarFlush::GspControl => return Err(-95), // -EOPNOTSUPP
        };
        if ok { Ok(()) } else { Err(ETIMEDOUT) }
    }

    pub fn rd64(&self, fb: u64) -> u64 {
        if (fb & 7) == 0 {
            if let Some(rel) = self.pt_wc_off(fb, 8) {
                let mut v = 0u64;
                if unsafe { nv_rs_pci_bar1_wc_read64(self.regs.0, rel, &mut v) } == 0 {
                    return v;
                }
            }
        }
        let a = self.window(fb);
        u64::from(self.regs.rd(a)) | u64::from(self.regs.rd(a + 4)) << 32
    }

    /// The BAR1 write-combined window over `[int_floor, int_top)`; `None`: the area has none.
    pub fn pt_window(&self) -> Option<PtWindow> {
        self.pt_wc.then_some(PtWindow {
            pci: self.regs.0,
            floor: self.int_floor,
            top: self.int_top,
        })
    }

    pub fn wr64(&self, fb: u64, v: u64) {
        if self.pt_window().is_some_and(|w| w.wr64(fb, v)) {
            return;
        }
        let a = self.window(fb);
        self.regs.wr(a, v as u32);
        self.regs.wr(a + 4, (v >> 32) as u32);
    }

    /// `bytes` (4-byte multiple) of `v` from `fb`.
    #[inline(never)]
    pub fn fill(&self, mut fb: u64, v: u32, mut bytes: u64) -> Result<(), i32> {
        if (fb & 3) != 0 || (bytes & 3) != 0 {
            return Err(EINVAL);
        }
        let end = fb.checked_add(bytes).ok_or(EINVAL)?;
        if bytes > 0 && ((end - 1) >> 16) > 0x00ff_ffff {
            return Err(EINVAL);
        }
        if bytes > 0 && bytes <= u64::from(u32::MAX) * 4 {
            if let Some(rel) = self.pt_wc_off(fb, bytes) {
                if unsafe { nv_rs_pci_bar1_wc_fill32(self.regs.0, rel, v, (bytes / 4) as u32) } == 0
                {
                    return Ok(());
                }
            }
        }
        while bytes > 0 {
            let a = self.window(fb);
            let n = bytes.min(0x10_0000 - (fb & 0xffff));
            let rc =
                unsafe { nv_rs_ga10x_bar0_fill32(self.regs.0, u64::from(a), v, (n / 4) as u32) };
            if rc != 0 {
                return Err(rc);
            }
            fb += n;
            bytes -= n;
        }
        Ok(())
    }

    #[inline(never)]
    fn write_vram_ptes(
        &self,
        pt: u64,
        start_idx: u64,
        phys_start: u64,
        step_bytes: u64,
        flags: u64,
        count: u64,
    ) -> Result<(), i32> {
        if count == 0 {
            return Ok(());
        }
        let dst = pt + start_idx * 8;
        if let Some(rel) = self.pt_wc_off(dst, count * 8) {
            let rc = unsafe {
                nv_rs_pci_bar1_wc_write_vram_ptes(
                    self.regs.0,
                    rel,
                    phys_start,
                    step_bytes,
                    flags,
                    count as u32,
                )
            };
            if rc == 0 {
                return Ok(());
            }
        }
        let pt_bar0 = self.window(pt);
        let a = u64::from(pt_bar0 + (start_idx as u32) * 8);
        let rc = unsafe {
            nv_rs_ga10x_bar0_write_vram_ptes(
                self.regs.0,
                a,
                phys_start,
                step_bytes,
                flags,
                count as u32,
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }

    #[inline(never)]
    fn write_sysmem_ptes(
        &self,
        pt: u64,
        start_idx: u64,
        dmas: &[u64],
        flags: u64,
    ) -> Result<(), i32> {
        let count = dmas.len() as u64;
        if count == 0 {
            return Ok(());
        }
        let dst = pt + start_idx * 8;
        if let Some(rel) = self.pt_wc_off(dst, count * 8) {
            let rc = unsafe {
                nv_rs_pci_bar1_wc_write_sysmem_ptes(
                    self.regs.0,
                    rel,
                    dmas.as_ptr(),
                    flags,
                    count as u32,
                )
            };
            if rc == 0 {
                return Ok(());
            }
        }
        let pt_bar0 = self.window(pt);
        let a = u64::from(pt_bar0 + (start_idx as u32) * 8);
        let rc = unsafe {
            nv_rs_ga10x_bar0_write_sysmem_ptes(self.regs.0, a, dmas.as_ptr(), flags, count as u32)
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }

    #[inline(never)]
    fn zero_ptes(&self, pt: u64, start_idx: u64, count: u64) {
        if count == 0 {
            return;
        }
        let dst = pt + start_idx * 8;
        if let Some(rel) = self.pt_wc_off(dst, count * 8) {
            if unsafe { nv_rs_pci_bar1_wc_fill32(self.regs.0, rel, 0, (count as u32) * 2) } == 0 {
                return;
            }
        }
        let pt_bar0 = self.window(pt);
        let a = pt_bar0 + (start_idx as u32) * 8;
        let _ =
            unsafe { nv_rs_ga10x_bar0_fill32(self.regs.0, u64::from(a), 0, (count as u32) * 2) };
    }

    // ---- kernel-side video memory: 4 KiB pages, first fit ----

    fn bit(&self, i: usize) -> bool {
        unsafe { *self.map.add(i / 64) >> (i % 64) & 1 != 0 }
    }

    fn set_bits(&mut self, start: usize, n: usize, on: bool) {
        for i in start..start + n {
            let w = unsafe { &mut *self.map.add(i / 64) };
            if on {
                *w |= 1 << (i % 64);
            } else {
                *w &= !(1 << (i % 64));
            }
        }
    }

    /// `size` bytes at an address aligned to `align` (a power of two), zeroed; `None` when the area is full.
    #[inline(never)]
    pub fn alloc(&mut self, size: u64, align: u64) -> Option<u64> {
        self.alloc_inner(size, align, false)
    }

    fn free_bytes(&self) -> u64 {
        self.int_top - self.int_floor - self.int_used
    }

    /// Keep a sixteenth of the pool, capped at 32 MiB, for page tables.
    fn context_fits(&self, size: u64) -> bool {
        let reserve = ((self.int_top - self.int_floor) / 16).min(32 << 20);
        size.checked_next_multiple_of(0x1000)
            .and_then(|bytes| self.free_bytes().checked_sub(bytes))
            .is_some_and(|left| left >= reserve)
    }

    /// Admit non-table backing before allocating it.
    pub fn admit_context(&self, size: u64) -> bool {
        if self.context_fits(size) {
            return true;
        }
        self.note_alloc_failure(size, size <= self.free_bytes());
        false
    }

    #[inline(never)]
    pub fn alloc_context(&mut self, size: u64) -> Option<u64> {
        if !self.admit_context(size) {
            return None;
        }
        self.alloc(size, 0x1000)
    }

    /// Like [`Self::alloc`], but places the allocation as high as possible in `[int_floor, int_top)`
    /// so permanent 4 KiB BAR1 identity tables do not occupy `int_floor + 0` and push a
    /// large-alignment GR global buffer (such as GB205's 50 MiB Attribute CB) to the next alignment
    /// boundary.
    #[inline(never)]
    fn alloc_top(&mut self, size: u64, align: u64) -> Option<u64> {
        self.alloc_inner(size, align, true)
    }

    #[inline(never)]
    fn alloc_inner(&mut self, size: u64, align: u64, top_down: bool) -> Option<u64> {
        if self.map.is_null() || size == 0 {
            return None;
        }
        let n = (size.checked_next_multiple_of(0x1000)? >> 12) as usize;
        let step = (align.max(0x1000).next_power_of_two() >> 12) as usize;
        // the first page index whose address is aligned
        let floor_page = (self.int_floor >> 12) as usize;
        let r = (step - floor_page % step) % step;
        let found = if !top_down {
            let mut i = r;
            let mut res = None;
            while i + n <= self.int_pages {
                if step == 1 && (i & 63) == 0 && i + 64 <= self.int_pages {
                    let w = unsafe { *self.map.add(i / 64) };
                    if w == u64::MAX {
                        i += 64;
                        continue;
                    }
                }
                match (i..i + n).find(|&k| self.bit(k)) {
                    None => {
                        res = Some(i);
                        break;
                    }
                    Some(used) => {
                        // the first aligned index past the used page
                        let next = used + 1;
                        i = next + (r + step - next % step) % step;
                    }
                }
            }
            res
        } else if n <= self.int_pages && self.int_pages - n >= r {
            let max_start = self.int_pages - n;
            let mut i = max_start - (max_start - r) % step;
            let mut res = None;
            loop {
                match (i..i + n).rev().find(|&k| self.bit(k)) {
                    None => {
                        res = Some(i);
                        break;
                    }
                    Some(used) => {
                        if used < n {
                            break;
                        }
                        let cand = used - n;
                        if cand < r {
                            break;
                        }
                        i = cand - (cand - r) % step;
                    }
                }
            }
            res
        } else {
            None
        };
        if let Some(i) = found {
            self.set_bits(i, n, true);
            self.int_used += (n as u64) << 12;
            self.int_peak = self.int_peak.max(self.int_used);
            let pa = self.int_floor + ((i as u64) << 12);
            if self.fill(pa, 0, (n as u64) << 12).is_err() {
                self.free(pa, size);
                return None;
            }
            return Some(pa);
        }
        self.note_alloc_failure(size, false);
        None
    }

    /// Counts a refusal. Refused contexts come in crowds and cost a new program its start, a refused page table is
    /// rare and costs a running one a mapping: with one count for both, the first kind takes the second one's line.
    fn next_failure(reserved: bool) -> u32 {
        use core::sync::atomic::{AtomicU32, Ordering};
        static FAILURES: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
        FAILURES[usize::from(reserved)]
            .fetch_add(1, Ordering::Relaxed)
            .wrapping_add(1)
    }

    fn note_alloc_failure(&self, size: u64, reserved: bool) {
        if nv_rs_core::uvm::mmu_v2::rate_limited_note(Self::next_failure(reserved)) {
            crate::ga10x_gsp::error(
                self.regs.0,
                if reserved {
                    b"kernel-side video memory reserve (wanted bytes, free bytes)\0"
                } else {
                    b"kernel-side video memory full (wanted bytes, free bytes)\0"
                },
                size,
                self.free_bytes(),
                0,
                0,
            );
        }
    }

    /// Returns pages to the area; a range outside it or with free pages in it is refused (logged).
    #[inline(never)]
    pub fn free(&mut self, pa: u64, size: u64) {
        if pa == 0 || size == 0 || self.map.is_null() {
            return;
        }
        let end = pa
            .checked_add(size)
            .and_then(|end| end.checked_next_multiple_of(0x1000));
        let Some(end) =
            end.filter(|&end| pa >= self.int_floor && pa & 0xfff == 0 && end <= self.int_top)
        else {
            crate::ga10x_gsp::error(
                self.regs.0,
                b"kernel-side free outside the area (pa, size)\0",
                pa,
                size,
                0,
                0,
            );
            return;
        };
        let size = end - pa;
        let start = ((pa - self.int_floor) >> 12) as usize;
        let n = (size >> 12) as usize;
        if (start..start + n).any(|k| !self.bit(k)) {
            crate::ga10x_gsp::error(
                self.regs.0,
                b"kernel-side free of pages not allocated (pa, size)\0",
                pa,
                size,
                0,
                0,
            );
            return;
        }
        self.set_bits(start, n, false);
        self.int_used -= size;
    }

    // ---- TLB ----

    fn invalidate_wait(&self) -> Result<(), i32> {
        if crate::ga10x_gsp::poll_busy(200_000, || {
            self.regs.rd(fw::VF_MMU_INVALIDATE) & (1 << 31) == 0
        }) {
            Ok(())
        } else {
            Err(ETIMEDOUT)
        }
    }

    /// TLB invalidate of `pdb` (0 = every PDB).
    #[inline(never)]
    pub fn tlb_invalidate(&self, pdb: u64) -> Result<(), i32> {
        let command = if pdb == 0 {
            VfTlbInvalidate::AllPdbs
        } else {
            VfTlbInvalidate::VideoPdb(pdb)
        };
        command.issue(
            || self.invalidate_wait(),
            |reg, value| self.regs.wr(reg, value),
        )
    }

    // ---- page-table entries ----

    /// A directory entry to a table in video memory.
    fn pde(&self, pa: u64) -> u64 {
        if self.v3 {
            mmu_v3::make_single_pde(Some((pa, true)), false)
        } else {
            pde_vid(pa)
        }
    }

    /// The table a directory entry points to; `None` for a PTE or an entry without one.
    pub fn pde_target(&self, e: u64) -> Option<u64> {
        if self.v3 {
            mmu_v3::pde_child(e)
        } else if e & 1 != 0 || (e >> 1) & 3 == 0 {
            None
        } else {
            Some(((e >> 8) & ((1 << 46) - 1)) << 12)
        }
    }

    fn pte(&self, pa: u64, sys: bool, kind: u8, priv_only: bool, read_only: bool) -> u64 {
        if self.v3 {
            return mmu_v3::make_rm_pte(pa, sys, kind, priv_only, read_only);
        }
        // valid, aperture 0 video / 2 coherent system (+ VOL), PRIVILEGE (5), READ_ONLY (6), address 53:8, kind 63:56
        (pa >> 4)
            | 1
            | if sys { (2 << 1) | (1 << 3) } else { 0 }
            | if priv_only { 1 << 5 } else { 0 }
            | if read_only { 1 << 6 } else { 0 }
            | (u64::from(kind) << 56)
    }

    /// `va`'s entry in each directory from the root down, as byte offsets: the last one is the small-page half of its
    /// PD0 entry. Version 2: PD3 (4 x 8 B, VA 48:47), PD2 (512 x 8 B, 46:38), PD1 (37:29), PD0 (256 x 16 B, 28:21).
    /// Version 3: PD4 (2 x 8 B, VA 56) above, and PD3 is a full table (55:47).
    fn dirs(&self, va: u64) -> ([u64; 5], usize) {
        let [_, _, pd2, pd1, pd0] = fw::v3_dirs(va);
        if self.v3 {
            (fw::v3_dirs(va), 5)
        } else {
            ([((va >> 47) & 3) * 8, pd2, pd1, pd0, 0], 4)
        }
    }

    // ---- BAR1 ----

    /// Maps video memory 1:1 into BAR1 under GSP-RM's BAR1 root (2 MiB pages), then checks a word both ways. The
    /// extent is published (`bar1_mapped`) only once the invalidate and the check succeeded; on any failure the
    /// tables go back.
    ///
    /// The window can be shorter than video memory and shorter than one PD0 covers (`fw::bar1_identity_extent`). The
    /// last PD0 is then filled only as far as BAR1 goes; its other PTEs stay invalid (`alloc` zeroes the page).
    #[inline(never)]
    pub fn bar1_identity(&mut self, chip: nv_rs_core::gpu::chip_arch::BootId) -> Result<(), i32> {
        let kind = fw::Bar1Invalidate::from_boot(chip);
        // The last 2 MiB go to the doorbell in version 3 (`kfifoConstructUsermodeMemdescs_GH100`): `vram` is what is left.
        let doorbell_bytes = if self.v3 { fw::BAR1_DOORBELL_SLOT } else { 0 };
        let Some((len, n_pd0, vram)) =
            fw::bar1_identity_extent(self.bar1_size, self.info.fb_length)
                .and_then(|(len, n)| Some((len, n, len.checked_sub(doorbell_bytes)?)))
                .filter(|e| e.2 != 0)
        else {
            crate::ga10x_gsp::error(
                self.regs.0,
                b"BAR1 window: no usable extent (BAR1 bytes, video memory bytes)\0",
                self.bar1_size,
                self.info.fb_length,
                0,
                0,
            );
            return Err(EINVAL);
        };
        let root = self.info.bar1_pde;
        let old = self.rd64(root);
        if !kind.root_entry_readable(old) {
            crate::ga10x_gsp::error(
                self.regs.0,
                b"BAR1 root: unreadable entry (root, entry)\0",
                root,
                old,
                0,
                0,
            );
            return Err(EIO);
        }
        // the directories between the root and PD0, a page each: PD1, PD2 and, in version 3, PD3.
        // Place them at the top of the internal pool so `int_floor + 0` stays free for aligned GR globals.
        let uppers: u64 = if self.v3 { 3 } else { 2 };
        let Some(pd1) = self.alloc_top(uppers << 12, 0x1000) else {
            return Err(ENOMEM);
        };
        let Some(pd0) = self.alloc_top((n_pd0 as u64) << 12, 0x1000) else {
            self.free(pd1, uppers << 12);
            return Err(ENOMEM);
        };
        let mut va = 0u64;
        while va < len {
            let pte = self.pte(va, false, 0, false, false);
            self.wr64(pd0 + (va >> 21) * 16, pte);
            va += 2 << 20;
        }
        for i in 0..n_pd0 as u64 {
            self.wr64(pd1 + 8 * i, self.pde(pd0 + (i << 12)));
        }
        for i in 1..uppers {
            self.wr64(pd1 + (i << 12), self.pde(pd1 + ((i - 1) << 12)));
        }
        let mut small = None;
        if self.v3 {
            let Some(pt) = self.alloc_top(0x1000, 0x1000) else {
                self.free(pd0, (n_pd0 as u64) << 12);
                self.free(pd1, uppers << 12);
                return Err(ENOMEM);
            };
            for i in 0..BAR1_DOORBELL_BYTES >> 12 {
                let reg = VF_DOORBELL_PAGE + (i << 12);
                self.wr64(
                    pt + 8 * i,
                    self.pte(
                        reg,
                        true,
                        mmu_v3::PTE_KIND_SMSKED_MESSAGE as u8,
                        false,
                        false,
                    ),
                );
            }
            let [big, small_pde] = mmu_v3::make_dual_pde(None, Some((pt, true)), false);
            self.wr64(pd0 + (vram >> 21) * 16, big);
            self.wr64(pd0 + (vram >> 21) * 16 + 8, small_pde);
            small = Some(pt);
        }
        let entry = self.pde(pd1 + ((uppers - 1) << 12));
        let r = kind.replace_bar1_root(self, root, old, entry, self.info.fb_length, || {
            self.bar1_check(vram)
        });
        if let Err((e, rollback)) = r {
            // without the invalidate the GPU may still walk these tables: then they stay allocated
            if rollback.is_ok() {
                self.free(pd0, (n_pd0 as u64) << 12);
                self.free(pd1, uppers << 12);
                if let Some(pt) = small {
                    self.free(pt, 0x1000);
                }
            }
            crate::ga10x_gsp::error(
                self.regs.0,
                b"BAR1 window: setup failed (error, rollback error)\0",
                e as u64,
                rollback.err().unwrap_or(0) as u64,
                0,
                0,
            );
            return Err(e);
        }
        self.bar1_mapped = vram;
        self.bar1_doorbell = if self.v3 { vram } else { 0 };
        if self.int_top <= vram {
            let wc_rc = unsafe {
                nv_rs_pci_bar1_wc_map(self.regs.0, self.int_floor, self.int_top - self.int_floor)
            };
            if wc_rc == 0 {
                self.pt_wc = true;
            }
            crate::ga10x_gsp::note(
                self.regs.0,
                b"BAR1 PT pool WC map (floor, bytes, rc)\0",
                self.int_floor,
                self.int_top - self.int_floor,
                wc_rc as u64,
                0,
            );
        }
        crate::ga10x_gsp::note(
            self.regs.0,
            b"BAR1 window: VRAM 1:1 (bytes, PD1, PD0, root)\0",
            len,
            pd1,
            pd0,
            root,
        );
        Ok(())
    }

    /// Zeroes newly allocated video memory (4-byte aligned, typically 4 KiB granular): it may hold
    /// what another process left there, and programs rely on it being zero. Uses the fast 1:1 BAR1
    /// window for the prefix below `bar1_mapped` and falls back to the verified BAR0/PRAMIN window
    /// for any tail at or above `bar1_mapped`, failing closed if any byte cannot be zeroed.
    #[inline(never)]
    pub fn zero(&self, phys: u64, bytes: u64) -> Result<(), i32> {
        fw::zero_vram_range(
            phys,
            bytes,
            self.bar1_mapped,
            EINVAL,
            |at, len| unsafe { nv_rs_pci_bar1_zero(self.regs.0, at, len) } == 0,
            |at, len| self.fill(at, 0, len),
        )
    }

    /// A word written through the BAR0 window reads back through BAR1, and the other way round.
    #[inline(never)]
    fn bar1_check(&self, mapped_len: u64) -> Result<(), i32> {
        let va = fw::bar1_probe_va(self.client_base, self.client_last, mapped_len).ok_or(EINVAL)?;
        let pci = self.regs.0;
        if unsafe { nv_rs_pci_bar1_map(pci, va, 0x1000) } != 0 {
            return Err(EIO);
        }
        self.wr32(va, 0x6a10_2b1a);
        let (mut got, mut flush) = (0u32, 0u32);
        unsafe {
            nv_rs_pci_bar1_read32(pci, 0, &mut got);
            nv_rs_pci_bar1_write32(pci, 4, 0x51de_0ba1);
            nv_rs_pci_bar1_read32(pci, 4, &mut flush);
            nv_rs_pci_bar1_unmap(pci);
        }
        let back = self.rd32(va + 4);
        self.wr32(va, 0);
        self.wr32(va + 4, 0);
        crate::ga10x_gsp::note(
            pci,
            b"BAR1 check: window->BAR1, BAR1->window (want 6a102b1a, 51de0ba1)\0",
            u64::from(got),
            u64::from(back),
            0,
            0,
        );
        if got == 0x6a10_2b1a && back == 0x51de_0ba1 {
            Ok(())
        } else {
            Err(EIO)
        }
    }

    // ---- VA spaces the kernel side manages ----

    /// The page directories of a new kernel-managed VA space down to the PD0 that covers GSP-RM's reserved range,
    /// and `NV90F1_CTRL_VASPACE_COPY_SERVER_RESERVED_PDES_PARAMS` (0xb8 bytes) for them: levels PD3 0x20 bytes
    /// (shift 47), PD2 / PD1 / PD0 0x1000 bytes (38 / 29 / 21), video memory, 2 MiB pages, as NVIDIA's kernel side
    /// sent them on this card. Version 3: PD4 0x10 bytes (shift 56) above, and PD3 0x1000 bytes. Returns the root.
    #[inline(never)]
    pub fn vas_server_pdes(&mut self, params: &mut [u8]) -> Result<u64, i32> {
        const SHIFT: [u32; 5] = [56, 47, 38, 29, 21];
        let (shift, root_size) = if self.v3 {
            (&SHIFT[..], 0x10)
        } else {
            (&SHIFT[1..], 0x20)
        };
        let n = shift.len();
        let mut pd = [0u64; 5];
        let va = SPLIT_VAS_START;
        if params.len() < 0xb8 {
            return Err(EINVAL);
        }
        for i in 0..n {
            match self.alloc(0x1000, 0x1000) {
                Some(p) => pd[i] = p,
                None => {
                    for &p in pd[..i].iter() {
                        self.free(p, 0x1000);
                    }
                    return Err(ENOMEM);
                }
            }
        }
        // each directory down to PD1 -> the next one (PD0's entries are GSP-RM's)
        let (dirs, _) = self.dirs(va);
        for i in 0..n - 1 {
            self.wr64(pd[i] + dirs[i], self.pde(pd[i + 1]));
        }
        fw::zero(&mut params[..0xb8]);
        let w = |p: &mut [u8], o: usize, v: u64| fw::wr64(p, o, v).map_err(|_| EINVAL);
        w(params, 0x08, 0x20_0000)?;
        w(params, 0x10, va)?;
        w(params, 0x18, va + SPLIT_VAS_SIZE - 1)?;
        fw::wr32(params, 0x20, n as u32).map_err(|_| EINVAL)?;
        for i in 0..n {
            let l = 0x28 + 24 * i;
            w(params, l, pd[i])?;
            w(params, l + 8, if i == 0 { root_size } else { 0x1000 })?;
            fw::wr32(params, l + 16, 1).map_err(|_| EINVAL)?;
            fw::wr32(params, l + 20, shift[i]).map_err(|_| EINVAL)?;
        }
        Ok(pd[0])
    }

    #[inline(never)]
    fn fill_ptes(&self, pt: u64, start_idx: u64, count: u64, val: u64) {
        if count == 0 {
            return;
        }
        if val == 0 {
            self.zero_ptes(pt, start_idx, count);
        } else {
            let _ = self.write_vram_ptes(pt, start_idx, 0, 0, val, count);
        }
    }

    #[inline(never)]
    fn fill_sparse_table(&self, table: u64, is_pd0: bool) {
        if is_pd0 {
            // PD0 holds 256 × 16-byte DUAL_PDE entries; sparse pattern is (low = 0x8, high = 0x0)
            // (`kgmmuFmtFamiliesInit_GM200` 0x2905be..0x290624). `table` is zeroed by `alloc`.
            for i in 0..256u64 {
                self.wr64(table + i * 16, SPARSE_PDE);
            }
        } else {
            self.fill_ptes(table, 0, 512, SPARSE_PDE);
        }
    }

    /// The child table an MMU v2 directory entry points to, made (zeroed, or initialized to
    /// sparse entries when splitting a `SPARSE_PDE`) from the kernel-side area when absent.
    #[inline(never)]
    fn pde_child(&mut self, table: u64, off: u64, child_is_pd0: bool) -> Option<u64> {
        let e = self.rd64(table + off);
        if (e >> 1) & 3 != 0 {
            return Some(((e >> 8) & ((1 << 46) - 1)) << 12);
        }
        let child = self.alloc(0x1000, 0x1000)?;
        if e == SPARSE_PDE {
            self.fill_sparse_table(child, child_is_pd0);
        }
        self.wr64(table + off, pde_vid(child));
        Some(child)
    }

    /// Maps one 4 KiB page at `va` in the kernel-managed space with root `root` (PD3): PD3 (4 x 8 B, VA 48:47), PD2
    /// (512 x 8 B, 46:38), PD1 (512 x 8 B, 37:29), PD0 (256 x 16 B, 28:21; the small-page table in the upper 8
    /// bytes), PT (512 x 8 B, 20:12). `sys`: coherent system memory. `kind`: `NV_MMU_VER2_PTE_KIND` (bits 63:56).
    #[inline(never)]
    pub fn map4k(&mut self, root: u64, va: u64, pa: u64, sys: bool) -> Result<(), i32> {
        self.map4k_kind(root, va, pa, sys, 0)
    }

    /// Walks PD3 -> PD2 -> PD1 for `va`, creating missing directories (splitting sparse PDEs).
    #[inline(never)]
    fn ensure_pd1(&mut self, root: u64, va: u64) -> Result<u64, i32> {
        let pd2 = self
            .pde_child(root, ((va >> 47) & 3) * 8, false)
            .ok_or(ENOMEM)?;
        self.pde_child(pd2, ((va >> 38) & 0x1ff) * 8, false)
            .ok_or(ENOMEM)
    }

    #[inline(always)]
    fn pd0_slot(root: u64, key: u64) -> usize {
        (((root >> 12).wrapping_mul(0x9e37_79b9)) ^ key) as usize & 63
    }

    /// Invalidates all cached PD0 entries belonging to VA space `root` (called on VAS teardown).
    pub fn invalidate_pd0_cache_root(&mut self, root: u64) {
        for entry in &mut self.pd0_cache {
            if entry.0 == root {
                *entry = core::hint::black_box((0, 0, 0));
            }
        }
    }

    /// Invalidates the cached PD0 entry covering `(root, va)` (called when a PD1 slot is cleared).
    pub fn invalidate_pd0_cache_va(&mut self, root: u64, va: u64) {
        let key = va >> 29;
        let slot = Self::pd0_slot(root, key);
        if self.pd0_cache[slot].0 == root && self.pd0_cache[slot].1 == key {
            self.pd0_cache[slot] = core::hint::black_box((0, 0, 0));
        }
    }

    /// Walks PD3 -> PD2 -> PD1 -> PD0 for `va`, creating missing directories, and returns PD0 PA.
    #[inline(never)]
    fn ensure_pd0(&mut self, root: u64, va: u64) -> Result<u64, i32> {
        let key = va >> 29;
        let slot = Self::pd0_slot(root, key);
        let (c_root, c_key, c_pd0) = self.pd0_cache[slot];
        if c_pd0 != 0 && c_root == root && c_key == key {
            return Ok(c_pd0);
        }
        let pd1 = self.ensure_pd1(root, va)?;
        let pd0 = self
            .pde_child(pd1, ((va >> 29) & 0x1ff) * 8, true)
            .ok_or(ENOMEM)?;
        self.pd0_cache[slot] = (root, key, pd0);
        Ok(pd0)
    }

    /// Walks PD3 -> PD2 -> PD1 for `va` without allocating; returns `None` if absent.
    #[inline(never)]
    fn find_pd1(&self, root: u64, va: u64) -> Option<u64> {
        let walk = |table: u64, off: u64| -> Option<u64> {
            let e = self.rd64(table + off);
            if (e >> 1) & 3 != 0 {
                Some(((e >> 8) & ((1 << 46) - 1)) << 12)
            } else {
                None
            }
        };
        let pd2 = walk(root, ((va >> 47) & 3) * 8)?;
        walk(pd2, ((va >> 38) & 0x1ff) * 8)
    }

    /// Walks PD3 -> PD2 -> PD1 -> PD0 for `va` without allocating; returns `None` if absent.
    #[inline(never)]
    fn find_pd0(&self, root: u64, va: u64) -> Option<u64> {
        let key = va >> 29;
        let slot = Self::pd0_slot(root, key);
        let (c_root, c_key, c_pd0) = self.pd0_cache[slot];
        if c_pd0 != 0 && c_root == root && c_key == key {
            return Some(c_pd0);
        }
        let pd1 = self.find_pd1(root, va)?;
        let e = self.rd64(pd1 + ((va >> 29) & 0x1ff) * 8);
        if (e >> 1) & 3 != 0 {
            Some(((e >> 8) & ((1 << 46) - 1)) << 12)
        } else {
            None
        }
    }

    /// Demotes an active 2 MiB PD0 leaf PTE at `pd0 + slot_off` into a 4 KiB Small-PT at `pd0 + slot_off + 8`.
    #[inline(never)]
    fn demote_2m_to_4k(&mut self, pd0: u64, slot_off: u64) -> Result<u64, i32> {
        let low = self.rd64(pd0 + slot_off);
        let small_pt = self.pde_child(pd0, slot_off + 8, false).ok_or(ENOMEM)?;
        if (low & 1) != 0 {
            let base_pa = ((low >> 8) & ((1 << 46) - 1)) << 12;
            let flags = low & !0x003f_ffff_ffff_ff00u64;
            self.write_vram_ptes(small_pt, 0, base_pa, 0x1000, flags, 512)?;
            self.wr64(pd0 + slot_off, 0);
        }
        Ok(small_pt)
    }

    /// Demotes an active 2 MiB PD0 leaf PTE at `pd0 + slot_off` into a 64 KiB Big-PT at `pd0 + slot_off`.
    #[inline(never)]
    fn demote_2m_to_64k(&mut self, pd0: u64, slot_off: u64) -> Result<u64, i32> {
        let low = self.rd64(pd0 + slot_off);
        let big_pt = self.alloc(0x1000, 0x1000).ok_or(ENOMEM)?;
        if (low & 1) != 0 {
            let base_pa = ((low >> 8) & ((1 << 46) - 1)) << 12;
            let flags = low & !0x003f_ffff_ffff_ff00u64;
            if let Err(e) = self.write_vram_ptes(big_pt, 0, base_pa, 0x1_0000, flags, 32) {
                self.free(big_pt, 0x1000);
                return Err(e);
            }
        }
        self.wr64(pd0 + slot_off, pde_vid(big_pt));
        Ok(big_pt)
    }

    /// Demotes one valid 64 KiB Big-PT entry (`big_idx` in `0..32`) into 16 × 4 KiB Small-PT entries.
    #[inline(never)]
    fn demote_64k_to_4k(&self, big_pt: u64, small_pt: u64, big_idx: u64) -> Result<(), i32> {
        let entry = self.rd64(big_pt + big_idx * 8);
        if (entry & 1) != 0 {
            let base_pa = ((entry >> 8) & ((1 << 46) - 1)) << 12;
            let flags = entry & !0x003f_ffff_ffff_ff00u64;
            self.write_vram_ptes(small_pt, big_idx * 16, base_pa, 0x1000, flags, 16)?;
            self.wr64(big_pt + big_idx * 8, 0);
        }
        Ok(())
    }

    /// Ensures the Small-PT for `cur_va` exists and has no overlapping 2 MiB / 64 KiB entries
    /// (including sparse entries) in `[pt_idx .. pt_idx + chunk)`.
    #[inline(never)]
    fn prepare_small_pt_with_pd0(
        &mut self,
        pd0: u64,
        cur_va: u64,
        pt_idx: u64,
        chunk: u64,
    ) -> Result<u64, i32> {
        let slot_off = ((cur_va >> 21) & 0xff) * 16;
        let low = self.rd64(pd0 + slot_off);
        if (low & 1) != 0 {
            return self.demote_2m_to_4k(pd0, slot_off);
        }
        if low == SPARSE_PDE {
            let small_pt = self.pde_child(pd0, slot_off + 8, false).ok_or(ENOMEM)?;
            self.fill_ptes(small_pt, 0, 512, SPARSE_PTE);
            self.wr64(pd0 + slot_off, 0);
            return Ok(small_pt);
        }
        let small_pt = self.pde_child(pd0, slot_off + 8, false).ok_or(ENOMEM)?;
        if (low >> 1) & 3 != 0 {
            let big_pt = ((low >> 8) & ((1 << 46) - 1)) << 12;
            let b0 = pt_idx >> 4;
            let b1 = (pt_idx + chunk - 1) >> 4;
            for bi in b0..=b1 {
                let entry = self.rd64(big_pt + bi * 8);
                if (entry & 1) != 0 {
                    self.demote_64k_to_4k(big_pt, small_pt, bi)?;
                } else if entry == SPARSE_PTE {
                    self.fill_ptes(small_pt, bi * 16, 16, SPARSE_PTE);
                    self.wr64(big_pt + bi * 8, 0);
                }
            }
        }
        Ok(small_pt)
    }

    #[inline(never)]
    fn prepare_small_pt(
        &mut self,
        root: u64,
        cur_va: u64,
        pt_idx: u64,
        chunk: u64,
    ) -> Result<u64, i32> {
        let pd0 = self.ensure_pd0(root, cur_va)?;
        self.prepare_small_pt_with_pd0(pd0, cur_va, pt_idx, chunk)
    }

    /// The child table a directory entry points to, made (zeroed, from the kernel-side area) when absent.
    #[inline(never)]
    fn pde_child_v3(&mut self, table: u64, off: u64) -> Option<u64> {
        if let Some(child) = self.pde_target(self.rd64(table + off)) {
            return Some(child);
        }
        let child = self.alloc(0x1000, 0x1000)?;
        self.wr64(table + off, self.pde(child));
        Some(child)
    }

    /// Maps one 4 KiB page at `va` in the kernel-managed space with root `root`: the directories of `dirs`, then PT
    /// (512 x 8 B, VA 20:12). `sys`: coherent system memory. `kind`: `NV_MMU_PTE_KIND_*`. `priv_only`, `read_only`:
    /// the privilege and read-only bits (version 3: their `PCF` values).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn map4k_flags(
        &mut self,
        root: u64,
        va: u64,
        pa: u64,
        sys: bool,
        kind: u8,
        priv_only: bool,
        read_only: bool,
    ) -> Result<(), i32> {
        if self.v3 {
            let (dirs, n) = self.dirs(va);
            let mut pt = root;
            for &off in &dirs[..n] {
                pt = self.pde_child_v3(pt, off).ok_or(ENOMEM)?;
            }
            let pte = self.pte(pa, sys, kind, priv_only, read_only);
            self.wr64(pt + ((va >> 12) & 0x1ff) * 8, pte);
        } else {
            let pt_idx = (va >> 12) & 0x1ff;
            let pt = self.prepare_small_pt(root, va, pt_idx, 1)?;
            let pte = self.pte(pa, sys, kind, priv_only, read_only);
            self.wr64(pt + pt_idx * 8, pte);
        }
        Ok(())
    }

    /// Maps one 4 KiB unprivileged read-write page with explicit `NV_MMU_PTE_KIND_*`.
    #[inline(never)]
    pub fn map4k_kind(
        &mut self,
        root: u64,
        va: u64,
        pa: u64,
        sys: bool,
        kind: u8,
    ) -> Result<(), i32> {
        self.map4k_flags(root, va, pa, sys, kind, false, false)
    }

    /// Batched context-buffer mapper: maps `bytes` (4 KiB pages) from `pa` at `va` with explicit
    /// `sys` / `priv_only` / `read_only` flags, caching PD0/PT lookups across 512-entry chunks and
    /// writing MMU v2 PTEs via BAR1 WC burst writes.
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn map4k_range_ctx(
        &mut self,
        root: u64,
        va: u64,
        pa: u64,
        bytes: u64,
        sys: bool,
        priv_only: bool,
        read_only: bool,
    ) -> Result<(), i32> {
        let pages_n = bytes.div_ceil(0x1000);
        if pages_n == 0 || pa == 0 {
            return Ok(());
        }
        let last_off = (pages_n - 1).checked_mul(0x1000).ok_or(EINVAL)?;
        va.checked_add(bytes - 1).ok_or(EINVAL)?;
        va.checked_add(last_off).ok_or(EINVAL)?;
        pa.checked_add(bytes - 1).ok_or(EINVAL)?;
        pa.checked_add(last_off).ok_or(EINVAL)?;
        let flags = if self.v3 {
            0
        } else {
            self.pte(0, sys, 0, priv_only, read_only)
        };
        let mut done = 0u64;
        let mut cached_pd0_key = u64::MAX;
        let mut cached_pd0 = 0u64;
        while done < pages_n {
            let cur_va = va + (done << 12);
            let cur_pa = pa + (done << 12);
            let pt_idx = (cur_va >> 12) & 0x1ff;
            let chunk = (pages_n - done).min(512 - pt_idx);
            if self.v3 {
                let (dirs, n) = self.dirs(cur_va);
                let mut pt = root;
                for &off in &dirs[..n] {
                    pt = self.pde_child_v3(pt, off).ok_or(ENOMEM)?;
                }
                for j in 0..chunk {
                    let pte = self.pte(cur_pa + (j << 12), sys, 0, priv_only, read_only);
                    self.wr64(pt + (pt_idx + j) * 8, pte);
                }
            } else {
                let pd0_key = cur_va >> 29;
                let pd0 = if pd0_key == cached_pd0_key {
                    cached_pd0
                } else {
                    let p = self.ensure_pd0(root, cur_va)?;
                    cached_pd0_key = pd0_key;
                    cached_pd0 = p;
                    p
                };
                let pt = self.prepare_small_pt_with_pd0(pd0, cur_va, pt_idx, chunk)?;
                self.write_vram_ptes(pt, pt_idx, cur_pa, 0x1000, flags, chunk)?;
            }
            done += chunk;
        }
        Ok(())
    }

    /// Maps `pages_n` contiguous 4 KiB VRAM pages starting at `(va, phys_start)` using MMU v2
    /// 2 MiB huge pages (PD0 low leaf PTE) and 64 KiB big pages (PD0 low Big-PT) wherever aligned,
    /// falling back to 4 KiB Small-PT entries for unaligned head/tail regions.
    #[allow(dead_code)]
    #[inline(never)]
    pub fn map4k_range_vram(
        &mut self,
        root: u64,
        va: u64,
        phys_start: u64,
        pages_n: u64,
        kind: u8,
    ) -> Result<(), i32> {
        self.map4k_range_vram_flags(root, va, phys_start, pages_n, kind, false, false)
    }

    /// Variant of [`Self::map4k_range_vram`] programming explicit MMU v2 `read_only` (bit 6)
    /// and `volatile` (bit 3) PTE attributes.
    #[allow(dead_code)]
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn map4k_range_vram_flags(
        &mut self,
        root: u64,
        va: u64,
        phys_start: u64,
        pages_n: u64,
        kind: u8,
        read_only: bool,
        volatile: bool,
    ) -> Result<(), i32> {
        self.map4k_range_vram_flags_tracked(
            root, va, phys_start, pages_n, kind, read_only, volatile, false,
        )
        .map_err(|(e, _)| e)
    }

    /// Like [`Self::map4k_range_vram_flags`], returning `Err((errno, written_pages))` on failure
    /// where `written_pages` is the exact count of 4 KiB-equivalent pages whose PTEs were written
    /// before the error (0 if the first writer call rejected before modifying any PTE).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn map4k_range_vram_flags_tracked(
        &mut self,
        root: u64,
        va: u64,
        phys_start: u64,
        pages_n: u64,
        kind: u8,
        read_only: bool,
        volatile: bool,
        try_large: bool,
    ) -> Result<(), (i32, u64)> {
        if self.v3 {
            if !fw::gb20x_range_attrs_valid(self.gb20x, pages_n, kind, read_only) {
                return Err((EINVAL, 0));
            }
            let gb20x = self.gb20x;
            let entry = |i: u64| {
                let pa = phys_start + (i << 12);
                if gb20x {
                    fw::gb20x_range_pte(pa, false, kind, read_only, volatile)
                } else {
                    fw::v3_range_pte(pa, false, kind, read_only, volatile)
                }
            };
            let result = if try_large && fw::v3_large_vram_range(va, phys_start, pages_n, kind) {
                fw::v3_map_large_vram(self, root, va, pages_n, entry)
            } else {
                fw::v3_replace_4k(self, root, va, pages_n, true, entry)
            };
            return result.map_err(|done| (ENOMEM, done));
        }
        let mut flags = 1u64 | (u64::from(kind) << 56);
        if volatile {
            flags |= 1 << 3;
        }
        if read_only {
            flags |= 1 << 6;
        }
        let mut done = 0u64;
        let mut cached_pd0_key = u64::MAX;
        let mut cached_pd0 = 0u64;
        while done < pages_n {
            let cur_va = va + (done << 12);
            let cur_pa = phys_start + (done << 12);
            let pt_idx = (cur_va >> 12) & 0x1ff;
            let slot_rem = (pages_n - done).min(512 - pt_idx);
            let pd0_key = cur_va >> 29;
            let pd0 = if pd0_key == cached_pd0_key {
                cached_pd0
            } else {
                let p = self.ensure_pd0(root, cur_va).map_err(|e| (e, done))?;
                cached_pd0_key = pd0_key;
                cached_pd0 = p;
                p
            };
            let slot_off = ((cur_va >> 21) & 0xff) * 16;
            let low = self.rd64(pd0 + slot_off);
            let high = self.rd64(pd0 + slot_off + 8);

            // Fast path 1: 2 MiB huge page in PD0 low 8 bytes (0 PT allocs, 1 GPU TLB entry).
            if pt_idx == 0
                && slot_rem == 512
                && (cur_pa & 0x1f_ffff) == 0
                && high == 0
                && (low == 0 || low == SPARSE_PDE || (low & 1) != 0)
            {
                self.wr64(pd0 + slot_off, (cur_pa >> 4) | flags);
                done += 512;
                continue;
            }

            // Fast path 2: 64 KiB big pages in PD0 low Big-PT (32 entries/PD0, 16x fewer TLB entries).
            if (pt_idx & 0xf) == 0 && slot_rem >= 16 && (cur_pa & 0xffff) == 0 {
                let n_big = slot_rem >> 4;
                let big_idx = pt_idx >> 4;
                let big_pt = if (low & 1) != 0 {
                    self.demote_2m_to_64k(pd0, slot_off)
                        .map_err(|e| (e, done))?
                } else if (low >> 1) & 3 != 0 {
                    ((low >> 8) & ((1 << 46) - 1)) << 12
                } else {
                    let p = self.alloc(0x1000, 0x1000).ok_or((ENOMEM, done))?;
                    if low == SPARSE_PDE && high == 0 {
                        self.fill_ptes(p, 0, 32, SPARSE_PTE);
                    }
                    self.wr64(pd0 + slot_off, pde_vid(p));
                    p
                };
                self.write_vram_ptes(big_pt, big_idx, cur_pa, 0x1_0000, flags, n_big)
                    .map_err(|e| (e, done))?;
                if (high >> 1) & 3 != 0 {
                    let small_pt = ((high >> 8) & ((1 << 46) - 1)) << 12;
                    self.zero_ptes(small_pt, pt_idx, n_big * 16);
                }
                done += n_big * 16;
                continue;
            }

            // Path 3: 4 KiB small pages (if VA/PA share 64 KiB alignment phase, align up to next 64 KiB boundary).
            let chunk = if ((cur_va ^ cur_pa) & 0xffff) == 0 && (pt_idx & 0xf) != 0 {
                slot_rem.min(16 - (pt_idx & 0xf))
            } else {
                slot_rem
            };
            let small_pt = self
                .prepare_small_pt_with_pd0(pd0, cur_va, pt_idx, chunk)
                .map_err(|e| (e, done))?;
            self.write_vram_ptes(small_pt, pt_idx, cur_pa, 0x1000, flags, chunk)
                .map_err(|e| (e, done))?;
            done += chunk;
        }
        Ok(())
    }

    /// Maps a slice of 4 KiB coherent system-memory DMA addresses starting at `va` with MMU v2
    /// PTE `kind` (bits 63:56), demoting any overlapping 2 MiB / 64 KiB entries and writing PTEs
    /// via BAR1 WC (or BAR0 fallback).
    #[allow(dead_code)]
    #[inline(never)]
    pub fn map4k_range_sysmem(
        &mut self,
        root: u64,
        va: u64,
        dmas: &[u64],
        kind: u8,
    ) -> Result<(), i32> {
        self.map4k_range_sysmem_flags(root, va, dmas, kind, false, true)
    }

    /// Variant of [`Self::map4k_range_sysmem`] programming explicit MMU v2 `read_only` (bit 6)
    /// and `volatile` (bit 3) PTE attributes.
    #[allow(dead_code)]
    #[inline(never)]
    pub fn map4k_range_sysmem_flags(
        &mut self,
        root: u64,
        va: u64,
        dmas: &[u64],
        kind: u8,
        read_only: bool,
        volatile: bool,
    ) -> Result<(), i32> {
        self.map4k_range_sysmem_flags_tracked(root, va, dmas, kind, read_only, volatile)
            .map_err(|(e, _)| e)
    }

    /// Like [`Self::map4k_range_sysmem_flags`], returning `Err((errno, written_pages))` on failure
    /// where `written_pages` is the exact count of pages whose PTEs were written before the error.
    #[inline(never)]
    pub fn map4k_range_sysmem_flags_tracked(
        &mut self,
        root: u64,
        va: u64,
        dmas: &[u64],
        kind: u8,
        read_only: bool,
        volatile: bool,
    ) -> Result<(), (i32, u64)> {
        if self.v3 {
            return fw::v3_replace_4k(self, root, va, dmas.len() as u64, true, |i| {
                fw::v3_range_pte(dmas[i as usize], true, kind, read_only, volatile)
            })
            .map_err(|done| (ENOMEM, done));
        }
        let mut flags = 1u64 | (2 << 1) | (u64::from(kind) << 56);
        if volatile {
            flags |= 1 << 3;
        }
        if read_only {
            flags |= 1 << 6;
        }
        let total = dmas.len() as u64;
        let mut done = 0u64;
        let mut cached_pd0_key = u64::MAX;
        let mut cached_pd0 = 0u64;
        while done < total {
            let cur_va = va + (done << 12);
            let pt_idx = (cur_va >> 12) & 0x1ff;
            let chunk = (total - done).min(512 - pt_idx);
            let pd0_key = cur_va >> 29;
            let pd0 = if pd0_key == cached_pd0_key {
                cached_pd0
            } else {
                let p = self.ensure_pd0(root, cur_va).map_err(|e| (e, done))?;
                cached_pd0_key = pd0_key;
                cached_pd0 = p;
                p
            };
            let pt = self
                .prepare_small_pt_with_pd0(pd0, cur_va, pt_idx, chunk)
                .map_err(|e| (e, done))?;
            let slice = &dmas[done as usize..(done + chunk) as usize];
            self.write_sysmem_ptes(pt, pt_idx, slice, flags)
                .map_err(|e| (e, done))?;
            done += chunk;
        }
        Ok(())
    }

    /// Marks all unmapped entries in `[va, va + len)` as MMU v2 sparse (`SPARSE_PDE` / `SPARSE_PTE`,
    /// `VOL = 1, VALID = 0`), using 512 MiB PD1 and 2 MiB PD0 sparse entries wherever aligned so
    /// multi-gigabyte Vulkan sparse pools require only a handful of page-table writes.
    #[inline(never)]
    pub fn sparsify_range(&mut self, root: u64, va: u64, len: u64) -> Result<(), i32> {
        let mut cur_va = va & !0xfff;
        let mut rem = len.div_ceil(0x1000).saturating_mul(0x1000);
        if self.v3 {
            return fw::v3_sparsify(self, root, cur_va, rem >> 12).map_err(|_| ENOMEM);
        }
        while rem > 0 {
            // Fast path 1: 512 MiB aligned PD1 sparse entry.
            if (cur_va & 0x1fff_ffff) == 0 && rem >= 0x2000_0000 {
                let pd1 = self.ensure_pd1(root, cur_va)?;
                let idx = (cur_va >> 29) & 0x1ff;
                let e = self.rd64(pd1 + idx * 8);
                if e == 0 {
                    self.wr64(pd1 + idx * 8, SPARSE_PDE);
                    cur_va += 0x2000_0000;
                    rem -= 0x2000_0000;
                    continue;
                } else if e == SPARSE_PDE {
                    cur_va += 0x2000_0000;
                    rem -= 0x2000_0000;
                    continue;
                }
            }

            // Fast path 2: 2 MiB aligned PD0 sparse DUAL_PDE entry.
            let pd0 = self.ensure_pd0(root, cur_va)?;
            let slot_off = ((cur_va >> 21) & 0xff) * 16;
            let low = self.rd64(pd0 + slot_off);
            let high = self.rd64(pd0 + slot_off + 8);
            if (cur_va & 0x1f_ffff) == 0 && rem >= 0x20_0000 {
                if low == 0 && high == 0 {
                    self.wr64(pd0 + slot_off, SPARSE_PDE);
                    cur_va += 0x20_0000;
                    rem -= 0x20_0000;
                    continue;
                } else if low == SPARSE_PDE && high == 0 {
                    cur_va += 0x20_0000;
                    rem -= 0x20_0000;
                    continue;
                }
            }

            let pt_idx = (cur_va >> 12) & 0x1ff;
            let slot_pages = (rem >> 12).min(512 - pt_idx);
            if low == SPARSE_PDE && high == 0 {
                let step = slot_pages << 12;
                cur_va += step;
                rem -= step;
                continue;
            }

            // Fast path 3: 64 KiB aligned Big-PT sparse entries when no Small-PT is present.
            if (pt_idx & 0xf) == 0 && slot_pages >= 16 && high == 0 && (low & 1) == 0 {
                let n_big = slot_pages >> 4;
                let big_idx = pt_idx >> 4;
                let big_pt = if (low >> 1) & 3 != 0 {
                    ((low >> 8) & ((1 << 46) - 1)) << 12
                } else {
                    let p = self.alloc(0x1000, 0x1000).ok_or(ENOMEM)?;
                    self.wr64(pd0 + slot_off, pde_vid(p));
                    p
                };
                for bi in big_idx..big_idx + n_big {
                    if self.rd64(big_pt + bi * 8) == 0 {
                        self.wr64(big_pt + bi * 8, SPARSE_PTE);
                    }
                }
                let step = (n_big * 16) << 12;
                cur_va += step;
                rem -= step;
                continue;
            }

            // Path 4: 4 KiB Small-PT sparse entries (preserve any already-valid PTEs).
            if (low & 1) != 0 {
                let step = slot_pages << 12;
                cur_va += step;
                rem -= step;
                continue;
            }
            let chunk = if (pt_idx & 0xf) != 0 && high == 0 {
                slot_pages.min(16 - (pt_idx & 0xf))
            } else {
                slot_pages
            };
            let small_pt = self.prepare_small_pt(root, cur_va, pt_idx, chunk)?;
            for i in pt_idx..pt_idx + chunk {
                if self.rd64(small_pt + i * 8) == 0 {
                    self.wr64(small_pt + i * 8, SPARSE_PTE);
                }
            }
            let step = chunk << 12;
            cur_va += step;
            rem -= step;
        }
        Ok(())
    }

    /// Clears all sparse and valid entries in `[va, va + len)` back to `0` (`INVALID`) when a
    /// `FLAG_SPARSE` virtual range is freed. Propagates any page-table allocation error when
    /// splitting a partial 512 MiB / 2 MiB / 64 KiB entry so the caller preserves the reservation.
    #[inline(never)]
    pub fn unsparsify_range(&mut self, root: u64, va: u64, len: u64) -> Result<(), i32> {
        let page_off = va & 0xfff;
        let mut cur_va = va & !0xfff;
        let mut rem = page_off
            .saturating_add(len)
            .div_ceil(0x1000)
            .saturating_mul(0x1000);
        if self.v3 {
            return fw::v3_unsparsify(self, root, cur_va, rem >> 12).map_err(|_| ENOMEM);
        }
        while rem > 0 {
            let pd1_rem = 0x2000_0000 - (cur_va & 0x1fff_ffff);
            let Some(pd1) = self.find_pd1(root, cur_va) else {
                let step = rem.min(pd1_rem);
                cur_va += step;
                rem -= step;
                continue;
            };
            let pd1_idx = (cur_va >> 29) & 0x1ff;
            let pd1_e = self.rd64(pd1 + pd1_idx * 8);
            if pd1_e == 0 {
                let step = rem.min(pd1_rem);
                cur_va += step;
                rem -= step;
                continue;
            }
            if pd1_e == SPARSE_PDE {
                if (cur_va & 0x1fff_ffff) == 0 && rem >= 0x2000_0000 {
                    self.wr64(pd1 + pd1_idx * 8, 0);
                    self.invalidate_pd0_cache_va(root, cur_va);
                    cur_va += 0x2000_0000;
                    rem -= 0x2000_0000;
                    continue;
                }
                self.ensure_pd0(root, cur_va)?;
            }
            let slot_rem_bytes = 0x20_0000 - (cur_va & 0x1f_ffff);
            let step = rem.min(slot_rem_bytes);
            if let Some(pd0) = self.find_pd0(root, cur_va) {
                let slot_off = ((cur_va >> 21) & 0xff) * 16;
                let low = self.rd64(pd0 + slot_off);
                let high = self.rd64(pd0 + slot_off + 8);
                if low == SPARSE_PDE && high == 0 {
                    if (cur_va & 0x1f_ffff) == 0 && step == 0x20_0000 {
                        self.wr64(pd0 + slot_off, 0);
                    } else {
                        let small_pt = self.prepare_small_pt(
                            root,
                            cur_va,
                            (cur_va >> 12) & 0x1ff,
                            step >> 12,
                        )?;
                        self.zero_ptes(small_pt, (cur_va >> 12) & 0x1ff, step >> 12);
                    }
                    cur_va += step;
                    rem -= step;
                    continue;
                }
            }
            self.unmap4k_range_opt(root, cur_va, step >> 12, false)?;
            cur_va += step;
            rem -= step;
        }
        Ok(())
    }

    /// Clears `pages_n` 4 KiB-equivalent VA pages starting at `va` across 2 MiB leaf PTEs,
    /// 64 KiB Big-PTs, and 4 KiB Small-PTs (demoting cleanly on partial unmaps). When
    /// `restore_sparse` is true, unmapped entries revert to `SPARSE_PTE` (`0x8`) instead of `0`.
    /// Propagates demotion allocation errors on partial unmaps while keeping whole-leaf clears
    /// allocation-free.
    #[inline(never)]
    pub fn unmap4k_range_opt(
        &mut self,
        root: u64,
        va: u64,
        pages_n: u64,
        restore_sparse: bool,
    ) -> Result<(), i32> {
        if self.v3 {
            let fill = if restore_sparse {
                mmu_v3::make_sparse_pte()
            } else {
                0
            };
            return fw::v3_clear_4k(self, root, va, pages_n, fill).map_err(|_| ENOMEM);
        }
        let fill_val = if restore_sparse { SPARSE_PTE } else { 0 };
        let mut done = 0u64;
        let mut cached_pd0_key = u64::MAX;
        let mut cached_pd0: Option<u64> = None;
        while done < pages_n {
            let cur_va = va + (done << 12);
            let pt_idx = (cur_va >> 12) & 0x1ff;
            let chunk = (pages_n - done).min(512 - pt_idx);
            let pd0_key = cur_va >> 29;
            let pd0_opt = if pd0_key == cached_pd0_key {
                cached_pd0
            } else {
                let p = self.find_pd0(root, cur_va);
                cached_pd0_key = pd0_key;
                cached_pd0 = p;
                p
            };
            if let Some(pd0) = pd0_opt {
                let slot_off = ((cur_va >> 21) & 0xff) * 16;
                let low = self.rd64(pd0 + slot_off);
                let high = self.rd64(pd0 + slot_off + 8);
                if (low & 1) != 0 {
                    if pt_idx == 0 && chunk == 512 {
                        self.wr64(pd0 + slot_off, fill_val);
                    } else {
                        let small_pt = self.demote_2m_to_4k(pd0, slot_off)?;
                        self.fill_ptes(small_pt, pt_idx, chunk, fill_val);
                    }
                } else {
                    let mut created_small = false;
                    if (low >> 1) & 3 != 0 {
                        let big_pt = ((low >> 8) & ((1 << 46) - 1)) << 12;
                        let b0 = pt_idx >> 4;
                        let b1 = (pt_idx + chunk - 1) >> 4;
                        for bi in b0..=b1 {
                            let b_start = bi * 16;
                            let b_end = b_start + 16;
                            let u_start = pt_idx.max(b_start);
                            let u_end = (pt_idx + chunk).min(b_end);
                            if u_start == b_start && u_end == b_end {
                                self.wr64(big_pt + bi * 8, if high == 0 { fill_val } else { 0 });
                            } else {
                                let entry = self.rd64(big_pt + bi * 8);
                                if (entry & 1) != 0 {
                                    let small_pt =
                                        self.pde_child(pd0, slot_off + 8, false).ok_or(ENOMEM)?;
                                    created_small = true;
                                    self.demote_64k_to_4k(big_pt, small_pt, bi)?;
                                    self.fill_ptes(small_pt, u_start, u_end - u_start, fill_val);
                                } else if entry == SPARSE_PTE && !restore_sparse {
                                    let small_pt =
                                        self.pde_child(pd0, slot_off + 8, false).ok_or(ENOMEM)?;
                                    created_small = true;
                                    self.fill_ptes(small_pt, b_start, 16, SPARSE_PTE);
                                    self.wr64(big_pt + bi * 8, 0);
                                    self.zero_ptes(small_pt, u_start, u_end - u_start);
                                }
                            }
                        }
                    }
                    let cur_high = if high != 0 {
                        high
                    } else if created_small {
                        self.rd64(pd0 + slot_off + 8)
                    } else {
                        0
                    };
                    if (cur_high >> 1) & 3 != 0 {
                        let small_pt = ((cur_high >> 8) & ((1 << 46) - 1)) << 12;
                        self.fill_ptes(small_pt, pt_idx, chunk, fill_val);
                    }
                }
            }
            done += chunk;
        }
        Ok(())
    }

    /// Clears `pages_n` 4 KiB-equivalent VA pages starting at `va` to `0` (`INVALID`).
    #[inline(never)]
    pub fn unmap4k_range(&mut self, root: u64, va: u64, pages_n: u64) -> Result<(), i32> {
        self.unmap4k_range_opt(root, va, pages_n, false)
    }

    /// Clears the Small-PT entries installed by `map4k_range_ctx`, without creating or
    /// demoting tables. Reserved context VA ranges contain only 4 KiB mappings.
    #[inline(never)]
    pub fn unmap4k_range_ctx(&mut self, root: u64, va: u64, bytes: u64) {
        let pages = bytes.div_ceil(0x1000);
        let runs = self.v3 && fw::V3Tables::write_runs(self);
        let mut done = 0;
        while done < pages {
            let cur_va = va + (done << 12);
            let start = (cur_va >> 12) & 0x1ff;
            let count = (pages - done).min(512 - start);
            let (dirs, n) = self.dirs(cur_va);
            let pt = dirs[..n]
                .iter()
                .try_fold(root, |table, off| self.pde_target(self.rd64(table + off)));
            if let Some(pt) = pt {
                if self.v3 {
                    for i in 0..count {
                        fw::V3Tables::write_pte(
                            self,
                            pt + (start + i) * 8,
                            0,
                            !runs || i + 1 == count,
                        );
                    }
                } else {
                    self.zero_ptes(pt, start, count);
                }
            }
            done += count;
        }
    }

    /// `va`'s small-page entry in the space `root`, read-only (`fw::walk_4k`).
    #[inline(never)]
    pub fn probe4k(&self, root: u64, va: u64) -> (u32, u64, u64) {
        let (dirs, n) = self.dirs(va);
        let (levels, entry, big) = fw::walk_4k(
            &dirs[..n],
            root,
            va,
            |a| self.rd64(a),
            |e| self.pde_target(e),
        );
        if fw::V3Tables::large_vram(self, root, va)
            && levels == 4
            && entry == 0
            && big & mmu_v3::PTE_VALID_TRUE != 0
        {
            (5, mmu_v3::split_2m_pte(big, (va >> 12) as usize), 0)
        } else {
            (levels, entry, big)
        }
    }

    /// Clears one 4 KiB PTE at `va` in the kernel-managed space `root` if mapped.
    #[allow(dead_code)]
    #[inline(never)]
    pub fn unmap4k(&mut self, root: u64, va: u64) {
        if self.v3 {
            let (dirs, n) = self.dirs(va);
            let mut pt = root;
            for &off in &dirs[..n] {
                let Some(child) = self.pde_target(self.rd64(pt + off)) else {
                    return;
                };
                pt = child;
            }
            self.wr64(pt + ((va >> 12) & 0x1ff) * 8, 0);
        } else {
            let _ = self.unmap4k_range(root, va, 1);
        }
    }

    /// `GspStaticConfigInfo.engineCaps` by `NV2080_ENGINE_TYPE` (on an RTX 3090: GR0 1, COPY0..4 9..0xd, NVDEC0
    /// 0x13, NVENC0 0x1b, SW 0x22, SEC2 0x26, OFA 0x33). On the RTX 3090 NVIDIA's kernel side exposes all but SEC2 and
    /// COPY4 (its GET_ENGINES_V2 and CE_GET_ALL_CAPS answers on that card; CE4 work faults with RC 71 when a client
    /// uses it); with `ce_class_db` the rule is `ExposurePolicy::ClassDatabase` (SEC2 only with `sec2_class`).
    pub fn exposed_engines(&self) -> nv_rs_core::gpu::gsp_split_turing::ExposedEngines {
        use nv_rs_core::gpu::gsp_split_turing::{ExposedEngines, ExposurePolicy};
        let policy = if self.ce_class_db {
            ExposurePolicy::ClassDatabase {
                stubbed_ce_mask: self.ce_stubbed,
                sec2_class: self.sec2_class,
            }
        } else {
            ExposurePolicy::LegacySplit
        };
        ExposedEngines::from_report(&self.info.engine_caps, policy)
    }
}

impl fw::V3Tables for Ga10xMem {
    fn rd64(&self, pa: u64) -> u64 {
        Ga10xMem::rd64(self, pa)
    }
    fn wr64(&mut self, pa: u64, v: u64) {
        Ga10xMem::wr64(self, pa, v)
    }
    fn write_runs(&self) -> bool {
        self.pt_wc && unsafe { nv_rs_pci_pte_write_runs() }
    }
    fn write_pte(&mut self, pa: u64, value: u64, last: bool) {
        if let Some(off) = self.pt_wc_off(pa, 8) {
            // C fences the run on its last store or on device removal.
            if unsafe { nv_rs_pci_bar1_wc_write64(self.regs.0, off, value, last) } == 0 {
                return;
            }
        }
        Ga10xMem::wr64(self, pa, value);
    }
    fn alloc_table(&mut self) -> Option<u64> {
        self.alloc(0x1000, 0x1000)
    }
    fn large_vram(&self, root: u64, va: u64) -> bool {
        self.v3
            && self.gb20x
            && self.pt_wc_off(root, 0x1000).is_some()
            && !(SPLIT_VAS_START..SPLIT_VAS_START + SPLIT_VAS_SIZE).contains(&va)
            && self.flush_mode == fw::SysmembarFlush::XalUflush
            && unsafe { nv_rs_pci_pte_large_vram() }
    }
    fn large_read(&self, pa: u64) -> Option<u64> {
        self.pt_window()?.rd64(pa)
    }
    fn large_write(&mut self, pa: u64, word: u64, last: bool) -> Option<()> {
        let off = self.pt_wc_off(pa, 8)?;
        (unsafe { nv_rs_pci_bar1_wc_write64(self.regs.0, off, word, last) } == 0).then_some(())
    }
    fn flush_tables(&mut self) -> Option<()> {
        self.fb_flush().ok()
    }
    fn leaf_gone(&mut self, root: u64, _va: u64) -> Option<()> {
        self.fb_flush()
            .and_then(|()| self.tlb_invalidate(root))
            .ok()
    }
    fn defer_leaf_restore(&mut self, restore: fw::V3LeafRestore) {
        self.large_restore = Some(restore);
        let _ = self.confirm_leaf_restore();
    }
    fn confirm_leaf_restore(&mut self) -> Option<()> {
        let Some(mut restore) = self.large_restore.take() else {
            return Some(());
        };
        if restore.confirm(self).is_none() {
            self.large_restore = Some(restore);
            return None;
        }
        Some(())
    }
    fn large_leaf_split(&mut self, root: u64, va: u64, published: bool) {
        // One line for the first split (its other pages were unmapped for a moment), one for the first
        // that a refused store or a missing answer of the card ended.
        if published && !self.large_split_noted {
            self.large_split_noted = true;
            crate::ga10x_gsp::note(
                self.regs.0,
                b"MMU v3: split a 2 MiB VRAM PTE (root, VA)\0",
                root,
                va,
                0,
                0,
            );
        } else if !published && !self.large_split_warned {
            self.large_split_warned = true;
            crate::ga10x_gsp::error(
                self.regs.0,
                b"MMU v3 VRAM split: a store, FB flush or TLB invalidate not confirmed, given up (root, VA)\0",
                root,
                va,
                0,
                0,
            );
        }
    }
    fn discard_table(&mut self, pa: u64) {
        self.free(pa, 0x1000);
    }
    fn large_leaf_installed(&mut self, root: u64, va: u64) {
        if !self.large_leaf_noted {
            self.large_leaf_noted = true;
            crate::ga10x_gsp::note(
                self.regs.0,
                b"MMU v3: installed 2 MiB VRAM PTE (root, VA)\0",
                root,
                va,
                0,
                0,
            );
        }
    }
}

/// A heap buffer for one GSP-RM parameter block (kept off the stack).
pub(crate) fn params(len: usize) -> Result<Bytes, i32> {
    Bytes::zeroed(len.max(16))
}

impl fw::Bar1RootIo for Ga10xMem {
    fn read_reg(&self, reg: u32) -> u32 {
        self.regs.rd(reg)
    }

    fn write_reg(&self, reg: u32, value: u32) {
        self.regs.wr(reg, value)
    }

    fn flush_writes(&self) {
        unsafe { nv_rs_pci_context_wc_flush() }
    }

    fn read_fb32(&self, addr: u64) -> u32 {
        self.rd32(addr)
    }

    fn read_root(&self, addr: u64) -> u64 {
        self.rd64(addr)
    }

    fn write_root(&self, addr: u64, entry: u64) {
        self.wr64(addr, entry)
    }

    fn poll_bind(&self, done: impl FnMut() -> bool) -> bool {
        crate::ga10x_gsp::poll_busy(200_000, done)
    }

    fn invalidate_wait(&self) -> Result<(), i32> {
        Ga10xMem::invalidate_wait(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    include!("../../../tests/kernel-unit/x44_context_unmap.rs");

    #[test]
    fn the_last_pages_are_for_page_tables_not_for_new_contexts() {
        const MIB: u64 = 1 << 20;
        let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
        for (area, kept) in [
            (586 * MIB, 32 * MIB),
            (512 * MIB, 32 * MIB),
            (214 * MIB, 13 * MIB + 384 * 1024),
            (208 * MIB, 13 * MIB),
            (32 * MIB, 2 * MIB),
        ] {
            mem.int_floor = 0x7_0000_0000;
            mem.int_top = mem.int_floor + area;
            let context = 0x39_e000;
            mem.int_used = area - kept - context;
            assert!(mem.context_fits(context), "{area:#x}");
            mem.int_used += 0x1000;
            assert!(!mem.context_fits(context), "{area:#x}");
            assert!(!mem.context_fits(u64::MAX));
            mem.int_used = area;
            assert!(!mem.context_fits(0x1000));
        }
        // A pool whose sixteenth is not page-aligned still has to retain whole pages.
        mem.int_top = mem.int_floor + 17 * 0x1000;
        mem.int_used = 15 * 0x1000;
        assert!(!mem.context_fits(1));
    }

    #[test]
    fn the_log_tells_a_kept_back_refusal_from_a_full_pool() {
        unsafe extern "C" {
            fn nv_rs_test_last_error_line(out: *mut u8, len: u32) -> u32;
        }
        let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
        mem.int_floor = 0x7_0000_0000;
        mem.int_top = mem.int_floor + 256 * 0x1000;
        // A kind's lines come at its first four refusals and then at powers of two: ask until one comes.
        let line = |mem: &Ga10xMem| loop {
            assert!(!mem.admit_context(0x1000));
            let mut text = [0u8; 96];
            let n = unsafe { nv_rs_test_last_error_line(text.as_mut_ptr(), 96) } as usize;
            if n != 0 {
                break std::string::String::from_utf8_lossy(&text[..n]).into_owned();
            }
        };
        let _ = unsafe { nv_rs_test_last_error_line([0u8; 96].as_mut_ptr(), 96) };
        mem.int_used = 255 * 0x1000;
        assert!(line(&mem).starts_with("kernel-side video memory reserve"));
        mem.int_used = 256 * 0x1000;
        assert!(line(&mem).starts_with("kernel-side video memory full"));

        let full = Ga10xMem::next_failure(false);
        for _ in 0..100 {
            Ga10xMem::next_failure(true);
        }
        assert_eq!(Ga10xMem::next_failure(false), full + 1);
    }

    #[test]
    fn internal_pool_rejects_a_free_with_a_wrapping_end() {
        let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
        let mut map = [1u64];
        mem.int_floor = 0x10_0000;
        mem.int_top = mem.int_floor + 64 * 0x1000;
        mem.int_pages = 64;
        mem.map = map.as_mut_ptr();
        mem.int_used = 0x1000;
        mem.free(mem.int_floor, u64::MAX - 0x1fff);
        assert_eq!(mem.int_used, 0x1000);
        assert_eq!(map, [1]);
    }

    #[test]
    fn internal_pool_counter_matches_page_model_for_100000_steps() {
        unsafe extern "C" {
            fn fixture_pt_window(base: *mut u64, bytes: u64);
        }
        struct ResetWindow;
        impl Drop for ResetWindow {
            fn drop(&mut self) {
                unsafe { fixture_pt_window(core::ptr::null_mut(), 0) };
            }
        }
        const PAGES: usize = 128;
        const PAGE: u64 = 0x1000;
        const FLOOR: u64 = 0x101 * PAGE;
        let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
        let mut map = [0; PAGES / 64];
        let mut words = std::vec![0u64; PAGES * 512];
        mem.test_set_pool(FLOOR, &mut map);
        mem.regs = Regs(words.as_mut_ptr().cast());
        unsafe { fixture_pt_window(words.as_mut_ptr(), PAGES as u64 * PAGE) };
        let _window = ResetWindow;
        let mut model = [false; PAGES];
        let mut live = std::vec::Vec::<(usize, usize, u64)>::new();
        // An address beyond PRAMIN's limit fails zeroing before any device access.
        mem.int_floor = 1 << 40;
        mem.int_top = mem.int_floor + PAGES as u64 * PAGE;
        assert_eq!(mem.alloc(1, PAGE), None);
        assert_eq!(mem.int_used, 0);
        assert_eq!(map, [0; PAGES / 64]);
        mem.test_set_pool(FLOOR, &mut map);
        let mut peak = PAGE;
        let mut seed = 0x4ea2_927c_e5a1_590bu64;
        let mut random = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed as usize
        };
        let pa = |i| FLOOR + i as u64 * PAGE;
        for step in 0..100_000 {
            match random() % 10 {
                op @ 0..=4 => {
                    let pages = 1 + random() % 16;
                    let size = (pages as u64 - 1) * PAGE + 1 + random() as u64 % PAGE;
                    let align = PAGE << (random() % 5);
                    let top = op == 0;
                    let mut fits = (0..=PAGES - pages).filter(|&i| {
                        pa(i) % align == 0 && model[i..i + pages].iter().all(|&used| !used)
                    });
                    let expected = if top { fits.next_back() } else { fits.next() };
                    let got = if top {
                        mem.alloc_top(size, align)
                    } else {
                        mem.alloc(size, align)
                    };
                    assert_eq!(got, expected.map(pa), "allocation at step {step}");
                    if let Some(i) = expected {
                        model[i..i + pages].fill(true);
                        live.push((i, pages, size));
                    }
                }
                5..=8 if !live.is_empty() => {
                    let (i, pages, size) = live.swap_remove(random() % live.len());
                    mem.free(pa(i), size);
                    model[i..i + pages].fill(false);
                    if random() % 4 == 0 {
                        mem.free(pa(i), size); // double return
                    }
                }
                _ => {
                    let i = random() % PAGES;
                    mem.free(pa(i) + 1, PAGE);
                    mem.free(pa(PAGES), PAGE);
                    if let Some(j) = model.iter().position(|&used| !used) {
                        // A range containing a free page must leave all of its bits alone.
                        let start = j.saturating_sub(1);
                        mem.free(pa(start), (j - start + 1) as u64 * PAGE);
                    }
                }
            }
            let used = model.iter().filter(|&&used| used).count() as u64 * PAGE;
            peak = peak.max(used);
            assert_eq!(mem.int_used, used, "used bytes at step {step}");
            assert_eq!(
                mem.free_bytes(),
                PAGES as u64 * PAGE - used,
                "free bytes at step {step}"
            );
            assert_eq!(mem.int_peak, peak, "peak at step {step}");
            assert!(
                (0..PAGES).all(|i| mem.bit(i) == model[i]),
                "bitmap at step {step}"
            );
        }
        for (i, _, size) in live {
            mem.free(pa(i), size);
        }
        assert_eq!(mem.int_used, 0);
        assert_eq!(map, [0; PAGES / 64]);
    }

    #[test]
    fn gb20x_smsked_read_only_rejection_precedes_any_table_access() {
        // Ga10xMem is valid all-zero. No backing, MMIO or allocator is supplied: a walk/write
        // would hit the harness's existing UNEXPECTED_KERNEL_CALL stubs and fail the test.
        let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
        mem.v3 = true;
        mem.gb20x = true;
        for volatile in [false, true] {
            assert_eq!(
                mem.map4k_range_vram_flags_tracked(
                    0,
                    0,
                    0x8000_0000,
                    1,
                    0xf,
                    true,
                    volatile,
                    false
                ),
                Err((EINVAL, 0))
            );
            assert_eq!(
                mem.map4k_range_vram_flags_tracked(
                    0,
                    0,
                    0x8000_0000,
                    0,
                    0xf,
                    true,
                    volatile,
                    false
                ),
                Ok(())
            );
        }
    }

    /// Runs of page table entries through the window calls, against the same calls with `pte_write_runs=0`: the same
    /// tables, no store left without a fence, and a new table complete and fenced before the entry that points to it.
    #[test]
    fn v3_runs_are_fenced_and_new_tables_are_published_last() {
        unsafe extern "C" {
            fn fixture_pt_window(base: *mut u64, bytes: u64);
            fn fixture_pt_epochs(epochs: *mut u32);
            fn fixture_pt_fences() -> u32;
            fn fixture_pt_open() -> u32;
            fn fixture_pt_runs(on: bool);
        }
        #[derive(Clone, Copy)]
        enum Op {
            Video(u64),
            System(u64),
            Clear { sparse: bool },
            Sparse,
            Free, // the end of a mapped object or of a sparse range: `fw::v3_unsparsify`
        }
        const PAGES: usize = 64;
        const FLOOR: u64 = 0x100000;
        let va = 0x20_0000_0000u64;
        // (operation, first page, pages, fences a call with runs may use, tables it makes)
        let ops = [
            (Op::Video(0x1_0000_0000), 300u64, 900u64, 3 + 2 * 7, 7u64),
            (Op::Video(0x2_0000_0000), 500, 600, 3, 0),
            (Op::System(0x7000_0000), 511, 2, 2, 0),
            (Op::Clear { sparse: false }, 511, 514, 3, 0),
            (Op::Clear { sparse: true }, 1023, 1, 1, 0),
            (Op::Sparse, 2048, 1024, u32::MAX, 0),
            (Op::Video(0x3_0000_0000), 2050, 3, 4, 1),
            (Op::System(0x9000_0000), 3071, 1, 4, 1),
            (Op::Clear { sparse: true }, 2040, 16, 1, 0),
            (Op::Clear { sparse: false }, 0, 4096, 5, 0),
            (Op::Video(0x4_0000_0000), 300, 900, 3, 0),
            (Op::Free, 300, 900, 3, 0),
            (Op::Sparse, 4096, 1024, u32::MAX, 0),
            // a part of a sparse 2 MiB entry: the new table is filled entry by entry, only the clear behind it is a run
            (Op::Free, 4100, 3, 1 + 512 + 2 + 1, 1),
            (Op::Free, 4096, 1024, 1 + 2, 0),
        ];
        let mut tables = [std::vec::Vec::new(), std::vec::Vec::new()];
        for (runs, tables) in [false, true].into_iter().zip(&mut tables) {
            let mut mem = unsafe { core::mem::zeroed::<Ga10xMem>() };
            let mut bits = [0u64; PAGES / 64];
            let mut words = std::vec![0u64; PAGES * 512];
            let mut epochs = std::vec![0u32; PAGES * 512];
            mem.regs = Regs(words.as_mut_ptr().cast());
            mem.int_floor = FLOOR;
            mem.int_top = FLOOR + (PAGES as u64) * 0x1000;
            mem.int_pages = PAGES;
            mem.map = bits.as_mut_ptr();
            mem.v3 = true;
            mem.gb20x = true;
            mem.pt_wc = true;
            unsafe {
                fixture_pt_window(words.as_mut_ptr(), mem.int_top - FLOOR);
                fixture_pt_epochs(epochs.as_mut_ptr());
                fixture_pt_runs(runs);
            }
            let root = mem.alloc(0x1000, 0x1000).unwrap();
            for (step, &(op, first, n, max_fences, new_tables)) in ops.iter().enumerate() {
                let start = va + first * 0x1000;
                epochs.fill(0);
                let (fences, used) = (unsafe { fixture_pt_fences() }, mem.int_used);
                match op {
                    Op::Video(pa) => mem
                        .map4k_range_vram_flags_tracked(root, start, pa, n, 6, false, false, false)
                        .unwrap(),
                    Op::System(pa) => {
                        let dmas: std::vec::Vec<u64> = (0..n).map(|i| pa + i * 0x3000).collect();
                        mem.map4k_range_sysmem_flags_tracked(root, start, &dmas, 0, false, true)
                            .unwrap()
                    }
                    Op::Clear { sparse } => mem.unmap4k_range_opt(root, start, n, sparse).unwrap(),
                    Op::Sparse => mem.sparsify_range(root, start, n * 0x1000).unwrap(),
                    Op::Free => mem.unsparsify_range(root, start, n * 0x1000).unwrap(),
                }
                if matches!(op, Op::Free) {
                    let left = (first..first + n)
                        .filter(|p| mem.probe4k(root, va + p * 0x1000).1 != 0)
                        .count();
                    assert_eq!(left, 0, "step {step}: entries of the freed range");
                }
                tables.push(words.clone());
                assert_eq!(unsafe { fixture_pt_open() }, 0, "step {step}");
                let fences = unsafe { fixture_pt_fences() } - fences;
                if !runs {
                    // Off: every mapped page has a fence of its own, as before the switch existed.
                    let mapped = matches!(op, Op::Video(_) | Op::System(_))
                        || matches!((op, first), (Op::Free, 300));
                    assert!(!mapped || u64::from(fences) >= n);
                    continue;
                }
                assert!(fences <= max_fences, "step {step}: {fences} fences");
                assert_eq!(mem.int_used - used, new_tables * 0x1000, "step {step}");
                if matches!(op, Op::Free) {
                    // Its new table is complete, all sparse, when it is published. The clear comes after that, off and on.
                    continue;
                }
                for page in (first..first + n).step_by(512).chain([first + n - 1]) {
                    let word = |fb: u64| ((fb - FLOOR) / 8) as usize;
                    let (mut table, mut slot) = (Some(root), 0);
                    for off in fw::v3_dirs(va + page * 0x1000) {
                        let Some(dir) = table else { break };
                        slot = word(dir + off);
                        table = nv_rs_core::uvm::mmu_v3::pde_child(words[slot]);
                    }
                    let Some(pt) = table.map(word) else { continue };
                    // A pointer stored in this step: every store to its page table is behind an earlier fence.
                    assert!(
                        epochs[slot] == 0 || epochs[pt..pt + 512].iter().all(|&e| e < epochs[slot]),
                        "step {step}: the page table of page {page} is published too early"
                    );
                }
            }
        }
        for (step, (one_by_one, in_runs)) in tables[0].iter().zip(&tables[1]).enumerate() {
            assert!(one_by_one == in_runs, "step {step}: other tables");
        }
    }

    #[test]
    fn x52_large_vram_writer_probes_splits_and_reclaims() {
        unsafe extern "C" {
            fn fixture_pt_window(base: *mut u64, bytes: u64);
            fn fixture_pt_large(on: bool);
            fn fixture_pt_sync() -> u32;
            fn fixture_pt_fail_read(reads: i32);
            fn fixture_pt_open() -> u32;
            fn fixture_pt_sync_again(tlb_stuck: bool);
            fn fixture_pt_resume();
            fn nv_rs_test_last_error_line(out: *mut u8, len: u32) -> u32;
        }

        let mut words = std::vec![0u64; 64 * 512];
        let mut bits = [0u64; 1];
        let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
        let va = 0x1_8000_0000;
        let pa = 0xa_4000_0000;
        mem.v3 = true;
        mem.gb20x = true;
        mem.flush_mode = fw::SysmembarFlush::XalUflush;
        mem.regs = Regs(words.as_mut_ptr().cast());
        mem.test_set_pool(0x10_0000, &mut bits);
        unsafe {
            fixture_pt_window(words.as_mut_ptr(), (words.len() * 8) as u64);
            fixture_pt_large(true);
        }
        struct Reset;
        impl Drop for Reset {
            fn drop(&mut self) {
                unsafe { fixture_pt_window(core::ptr::null_mut(), 0) };
            }
        }
        let _reset = Reset;
        let root = mem.alloc(0x1000, 0x1000).unwrap();
        mem.map4k_range_vram_flags_tracked(root, va, pa, 1024, 6, true, true, true)
            .unwrap();
        assert_eq!(mem.int_used, 5 * 4096);
        assert!(mem.large_leaf_noted);
        let last = va + 0x1ff000;
        let (depth, entry, _) = mem.probe4k(root, last);
        assert_eq!(depth, 5);
        assert_eq!(entry, (pa + 0x1ff000) | 0x6e9);
        // A BAR1 read fails on the way down: nothing changes, nothing is asked of the card.
        unsafe { fixture_pt_fail_read(5) };
        let lost = mem.unmap4k_range_opt(root, va + 16 * 4096, 16, false);
        unsafe { fixture_pt_fail_read(-1) };
        assert_eq!(lost, Err(ENOMEM));
        assert_eq!(unsafe { fixture_pt_open() }, 0);
        assert_eq!(unsafe { fixture_pt_sync() }, 0);
        assert_eq!(mem.int_used, 5 * 4096);
        assert_eq!(
            mem.probe4k(root, va + 16 * 4096).1,
            (pa + 16 * 4096) | 0x6e9
        );

        // The stand-in aborts unless the split is: table, flush, clear, flush, invalidate, publish.
        mem.unmap4k_range_opt(root, va + 16 * 4096, 16, false)
            .unwrap();
        assert_eq!(unsafe { fixture_pt_sync() }, 9);
        assert!(mem.large_split_noted && !mem.large_split_warned);
        assert_eq!(mem.int_used, 6 * 4096);
        assert_eq!(mem.probe4k(root, last).1, entry);
        assert_eq!(mem.probe4k(root, va + 16 * 4096).1, 0);
        let second = va + 0x20_0000;
        assert_eq!(mem.probe4k(root, second).1, (pa + 0x20_0000) | 0x6e9);

        // The card does not answer the invalidate: the second leaf is stored again, its table goes back,
        // the log says so once, and the next try finds its whole work still to do.
        let _ = unsafe { nv_rs_test_last_error_line([0u8; 128].as_mut_ptr(), 128) };
        unsafe { fixture_pt_sync_again(true) };
        assert_eq!(mem.unmap4k_range_opt(root, second, 16, false), Err(ENOMEM));
        assert_eq!(unsafe { fixture_pt_sync() }, 12);
        assert!(mem.needs_leaf_restore(root));
        assert_eq!(mem.int_used, 6 * 4096);
        assert!(mem.large_split_warned);
        let mut text = [0u8; 128];
        let n = unsafe { nv_rs_test_last_error_line(text.as_mut_ptr(), 128) } as usize;
        assert!(text[..n].starts_with(b"MMU v3 VRAM split: "));
        let leaf = |page: u64| (5, (pa + 0x20_0000 + page * 4096) | 0x6e9, 0);
        for page in [0, 15, 16, 511] {
            assert_eq!(mem.probe4k(root, second + page * 4096), leaf(page));
        }
        unsafe { fixture_pt_resume() };
        mem.unmap4k_range_opt(root, second, 16, false).unwrap();
        assert_eq!(unsafe { fixture_pt_sync() }, 9);
        assert!(!mem.needs_leaf_restore(root));
        assert_eq!(mem.int_used, 7 * 4096);
        for page in [0, 15] {
            assert_eq!(mem.probe4k(root, second + page * 4096), (5, 0, 0));
        }
        for page in [16, 511] {
            assert_eq!(mem.probe4k(root, second + page * 4096), leaf(page));
        }

        // Whole blocks go without a table and leave the flush to the caller.
        unsafe { fixture_pt_sync_again(false) };
        mem.unmap4k_range_opt(root, va, 1024, false).unwrap();
        assert_eq!(unsafe { fixture_pt_sync() }, 0);
        assert_eq!(mem.probe4k(root, last).1, 0);
        assert_eq!(mem.int_used, 7 * 4096);
    }

    /// The module switch and the other gates in front of the leaf writer. Behind a closed one the same
    /// call makes a small table.
    #[test]
    fn x52_large_vram_only_behind_open_gates() {
        unsafe extern "C" {
            fn fixture_pt_window(base: *mut u64, bytes: u64);
            fn fixture_pt_large(on: bool);
        }
        struct Reset;
        impl Drop for Reset {
            fn drop(&mut self) {
                unsafe { fixture_pt_window(core::ptr::null_mut(), 0) };
            }
        }
        let _reset = Reset;
        const BLOCK: u64 = 0x20_0000;
        const END: u64 = SPLIT_VAS_START + SPLIT_VAS_SIZE;
        const HIGH: u64 = 0x1_8000_0000;
        use fw::SysmembarFlush::{LegacyUflush, XalUflush};
        for (switch, gb20x, flush, asked, va, leaf) in [
            (true, true, XalUflush, true, HIGH, true),
            (false, true, XalUflush, true, HIGH, false),
            (true, false, XalUflush, true, HIGH, false),
            (true, true, LegacyUflush, true, HIGH, false),
            (true, true, XalUflush, false, HIGH, false),
            // GSP-RM owns the tables of this window.
            (true, true, XalUflush, true, SPLIT_VAS_START - BLOCK, true),
            (true, true, XalUflush, true, SPLIT_VAS_START, false),
            (true, true, XalUflush, true, END - BLOCK, false),
            (true, true, XalUflush, true, END, true),
        ] {
            let mut words = std::vec![0u64; 64 * 512];
            let mut bits = [0u64; 1];
            let mut mem: Ga10xMem = unsafe { core::mem::zeroed() };
            mem.v3 = true;
            mem.gb20x = gb20x;
            mem.flush_mode = flush;
            mem.regs = Regs(words.as_mut_ptr().cast());
            mem.test_set_pool(0x10_0000, &mut bits);
            unsafe {
                fixture_pt_window(words.as_mut_ptr(), (words.len() * 8) as u64);
                fixture_pt_large(switch);
            }
            let root = mem.alloc(0x1000, 0x1000).unwrap();
            let pa = 0xa_4000_0000;
            mem.map4k_range_vram_flags_tracked(root, va, pa, 512, 6, false, false, asked)
                .unwrap();
            let what = (switch, gb20x, flush as u32, asked, va);
            assert_eq!(mem.large_leaf_noted, leaf, "{what:?}");
            // The root, four directories and, without a leaf, one small table.
            assert_eq!(mem.int_used, if leaf { 5 } else { 6 } * 4096, "{what:?}");
            for page in [0, 1, 511] {
                let pte = mem.probe4k(root, va + page * 4096).1;
                assert_eq!(pte & !0xfff, pa + page * 4096, "{what:?}");
            }
        }
    }

    #[test]
    fn map4k_range_ctx_matches_scalar_v2_and_v3_across_2m_boundary() {
        unsafe extern "C" {
            fn fixture_pt_window(base: *mut u64, bytes: u64);
        }
        // Cross the 2 MiB boundary (pt_idx = 508..512, then 0..6) with a partial tail length.
        let va = 0x0000_7ff8_001f_c000u64;
        let pa = 0x0000_0002_0000_0000u64;
        let bytes = 9u64 * 0x1000 + 0x123;
        let pages_n = bytes.div_ceil(0x1000);

        for (v3, sys_flag, priv_only, read_only) in [
            (false, false, true, false),
            (false, false, true, true),
            (false, true, true, true),
            (false, false, false, false),
            (true, false, true, false),
            (true, false, true, true),
            (true, true, true, true),
            (true, true, false, false),
        ] {
            // Ga10xMem has a valid all-zero state. Back the allocator and WC
            // aperture with live host storage for this thread only.
            let mut mem = unsafe { core::mem::zeroed::<Ga10xMem>() };
            let mut bits = [0u64; 4];
            let mut words = std::vec![0u64; 1 << 17];
            mem.regs = Regs(words.as_mut_ptr().cast());
            mem.int_floor = 0x100000;
            mem.int_top = mem.int_floor + 0x100000;
            mem.int_pages = 256;
            mem.map = bits.as_mut_ptr();
            mem.v3 = v3;
            mem.pt_wc = true;
            unsafe { fixture_pt_window(words.as_mut_ptr(), mem.int_top - mem.int_floor) };
            let root_s = mem.alloc(0x1000, 0x1000).unwrap();
            let root_b = mem.alloc(0x1000, 0x1000).unwrap();

            let mut off = 0u64;
            while off < bytes {
                mem.map4k_flags(
                    root_s,
                    va + off,
                    pa + off,
                    sys_flag,
                    0,
                    priv_only,
                    read_only,
                )
                .unwrap();
                off += 0x1000;
            }
            mem.map4k_range_ctx(root_b, va, pa, bytes, sys_flag, priv_only, read_only)
                .unwrap();

            for i in 0..pages_n {
                let cur_va = va + (i << 12);
                let (ls, ps, _) = mem.probe4k(root_s, cur_va);
                let (lb, pb, _) = mem.probe4k(root_b, cur_va);
                assert_eq!(lb, ls, "v3={v3} page {i} level mismatch");
                assert_eq!(pb, ps, "v3={v3} page {i} PTE mismatch");
            }
            // Cross a 512 MiB PD0 boundary (`cur_va >> 29` changes mid-call) so cached PD0
            // refresh is exercised against scalar `map4k_flags`.
            let va_512m = 0x0000_7ff8_1fff_c000u64;
            let pa_512m = 0x0000_0002_1000_0000u64;
            let bytes_512m = 8u64 * 0x1000;
            assert_ne!(va_512m >> 29, (va_512m + bytes_512m - 1) >> 29);
            for i in 0..8u64 {
                mem.map4k_flags(
                    root_s,
                    va_512m + (i << 12),
                    pa_512m + (i << 12),
                    sys_flag,
                    0,
                    priv_only,
                    read_only,
                )
                .unwrap();
            }
            mem.map4k_range_ctx(
                root_b, va_512m, pa_512m, bytes_512m, sys_flag, priv_only, read_only,
            )
            .unwrap();
            for i in 0..8u64 {
                let cur_va = va_512m + (i << 12);
                let (ls, ps, _) = mem.probe4k(root_s, cur_va);
                let (lb, pb, _) = mem.probe4k(root_b, cur_va);
                assert_eq!(lb, ls, "v3={v3} 512M-crossing page {i} level mismatch");
                assert_eq!(pb, ps, "v3={v3} 512M-crossing page {i} PTE mismatch");
            }
            // Exercise a full 512-entry (2 MiB aligned) burst plus a 5-page partial following
            // chunk and verify adjacent unmapped entries on both sides remain untouched.
            let va_2m = 0x0000_7ff8_4000_0000u64;
            let pa_2m = 0x0000_0002_2000_0000u64;
            let pages_2m = 517u64;
            let bytes_2m = pages_2m * 0x1000;
            for i in 0..pages_2m {
                mem.map4k_flags(
                    root_s,
                    va_2m + (i << 12),
                    pa_2m + (i << 12),
                    sys_flag,
                    0,
                    priv_only,
                    read_only,
                )
                .unwrap();
            }
            mem.map4k_range_ctx(
                root_b, va_2m, pa_2m, bytes_2m, sys_flag, priv_only, read_only,
            )
            .unwrap();
            for i in 0..pages_2m {
                let cur_va = va_2m + (i << 12);
                let (ls, ps, _) = mem.probe4k(root_s, cur_va);
                let (lb, pb, _) = mem.probe4k(root_b, cur_va);
                assert_eq!(lb, ls, "v3={v3} 2M+tail page {i} level mismatch");
                assert_eq!(pb, ps, "v3={v3} 2M+tail page {i} PTE mismatch");
            }
            let (_, before_pte, _) = mem.probe4k(root_b, va_2m - 0x1000);
            let (_, after_pte, _) = mem.probe4k(root_b, va_2m + (pages_2m << 12));
            assert_eq!(before_pte, 0, "v3={v3} entry before 2M burst must stay unmapped");
            assert_eq!(after_pte, 0, "v3={v3} entry after 2M+tail burst must stay unmapped");
            // No-op on zero bytes or zero pa; EINVAL on aligned or unaligned va/pa overflow
            // with zero partial table allocations.
            let used = mem.int_used;
            assert_eq!(
                mem.map4k_range_ctx(root_b, 0x2000, 0x4000, 0, false, true, false),
                Ok(())
            );
            assert_eq!(
                mem.map4k_range_ctx(root_b, 0x2000, 0, 0x4000, false, true, false),
                Ok(())
            );
            assert_eq!(
                mem.map4k_range_ctx(root_b, 0x2000, u64::MAX - 0x0fff, 0x2000, false, true, false),
                Err(EINVAL)
            );
            assert_eq!(
                mem.map4k_range_ctx(root_b, u64::MAX - 0x0fff, 0x4000, 0x2000, false, true, false),
                Err(EINVAL)
            );
            assert_eq!(
                mem.map4k_range_ctx(
                    root_b,
                    0xffff_ffff_ffff_e800,
                    0x4000,
                    0x2000,
                    false,
                    true,
                    false
                ),
                Err(EINVAL)
            );
            assert_eq!(
                mem.map4k_range_ctx(
                    root_b,
                    0x2000,
                    0xffff_ffff_ffff_f800,
                    0x1000,
                    false,
                    true,
                    false
                ),
                Err(EINVAL)
            );
            assert_eq!(
                mem.map4k_range_ctx(
                    root_b,
                    0x2000,
                    0xffff_ffff_ffff_e800,
                    0x2000,
                    false,
                    true,
                    false
                ),
                Err(EINVAL)
            );
            assert_eq!(mem.int_used, used);
            unsafe { fixture_pt_window(core::ptr::null_mut(), 0) };
        }
    }
}
