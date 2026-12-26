use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet};

const ROOT: u64 = 0x1000;
const BASE: u64 = 0x1_8000_0000;
const PA: u64 = 0xa_4000_0000;
const N: u64 = 2048;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Bus {
    Read(u64),
    Write(u64, u64),
    Zero(u64),
    Fence,
    TableFlush,
    Flush(u64),
    Invalidate(u64),
    Free(u64),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Target {
    Invalid,
    Sparse,
    Pte(u64),
}

/// What the card finds for `va`, and whether a 2 MiB entry gave it.
fn lookup(read: impl Fn(u64) -> u64, va: u64) -> (Target, bool) {
    let mut table = ROOT;
    for (shift, mask) in [(56, 1), (47, 511), (38, 511), (29, 511)] {
        let pde = read(table + ((va >> shift) & mask) * 8);
        if pde & 7 == 0 {
            let target = if pde == 0 {
                Target::Invalid
            } else {
                Target::Sparse
            };
            return (target, false);
        }
        assert_eq!(pde & 7, 2, "unexpected directory aperture");
        table = pde & 0x000f_ffff_ffff_f000;
    }
    let slot = table + ((va >> 21) & 255) * 16;
    let low = read(slot);
    let high = read(slot + 8);
    if low & 1 != 0 {
        assert_eq!(high, 0, "large leaf overlaps a second word");
        assert_eq!(low & 0x1f_f000, 0, "misaligned large PA");
        return (Target::Pte(low + (va & 0x1f_f000)), true);
    }
    assert_eq!(low & 7, 0, "unexpected big table");
    if high & 7 == 0 {
        let target = if low == 0 && high == 0 {
            Target::Invalid
        } else {
            Target::Sparse
        };
        return (target, false);
    }
    assert_eq!(high & 7, 2, "unexpected small-table aperture");
    let pt = high & 0x000f_ffff_ffff_f000;
    let pte = read(pt + ((va >> 12) & 511) * 8);
    let target = match pte {
        0 => Target::Invalid,
        8 => Target::Sparse,
        valid => {
            assert_ne!(valid & 1, 0, "unexpected PTE");
            Target::Pte(valid)
        }
    };
    (target, false)
}

#[cfg(split_recovery)]
use crate as fw;

#[derive(Clone, Copy, PartialEq, Eq)]
enum RestoreFault {
    Store,
    Flush,
    Invalidate,
}

type Watch = Vec<(u64, Target, Target)>;

struct Card {
    cpu: BTreeMap<u64, u64>,
    visible: BTreeMap<u64, u64>,
    pending: Vec<(u64, u64)>,
    live: BTreeSet<u64>,
    trace: RefCell<Vec<Bus>>,
    next: u64,
    budget: usize,
    cut: usize,
    read_cut: Cell<usize>,
    // A refused store takes the card with it (as in the driver), or is refused alone.
    leaves: bool,
    removed: bool,
    runs: bool,
    large: bool,
    // So many of the next flushes with invalidate stay without an answer.
    silent: usize,
    flush_ok: bool,
    // 2 MiB blocks whose large entry a TLB may still hold: seen since the last confirmed invalidate.
    tlb: RefCell<BTreeSet<u64>>,
    // The block whose large entry was cleared and whose small table is not published yet.
    hole: Option<u64>,
    // Blocks for which a TLB may have noted "nothing here" in that time.
    missed: RefCell<BTreeSet<u64>>,
    // Small tables with stores that no answered flush has followed.
    unlanded: BTreeSet<u64>,
    watch: Watch,
    reads: Cell<usize>,
    fences: usize,
    alloc_attempts: usize,
    restore_fault: Option<RestoreFault>,
    faults_left: usize,
    #[cfg(split_recovery)]
    large_restore: Option<V3LeafRestore>,
}
impl Card {
    fn new(large: bool, runs: bool) -> Self {
        Self {
            cpu: BTreeMap::new(),
            visible: BTreeMap::new(),
            pending: vec![],
            live: BTreeSet::from([ROOT]),
            trace: RefCell::new(vec![]),
            next: ROOT + 4096,
            budget: usize::MAX,
            cut: usize::MAX,
            read_cut: Cell::new(usize::MAX),
            leaves: true,
            removed: false,
            runs,
            large,
            silent: 0,
            flush_ok: true,
            tlb: RefCell::new(BTreeSet::new()),
            hole: None,
            missed: RefCell::new(BTreeSet::new()),
            unlanded: BTreeSet::new(),
            watch: vec![],
            reads: Cell::new(0),
            fences: 0,
            alloc_attempts: 0,
            restore_fault: None,
            faults_left: 0,
            #[cfg(split_recovery)]
            large_restore: None,
        }
    }
    // RECOVERY_QUERY

    fn refuse(&mut self, fault: RestoreFault) -> bool {
        if self.restore_fault == Some(fault) && self.faults_left != 0 {
            self.faults_left -= 1;
            return true;
        }
        false
    }

    fn check(&self, all: bool) {
        for (page, &(va, old, new)) in self.watch.iter().enumerate() {
            if !all && old == new && page % 59 != 0 && page % 512 != 511 {
                continue;
            }
            let (actual, large) = lookup(|a| *self.visible.get(&a).unwrap_or(&0), va);
            if large {
                self.tlb.borrow_mut().insert(va >> 21);
            } else if matches!(actual, Target::Pte(_)) {
                assert!(
                    !self.tlb.borrow().contains(&(va >> 21)),
                    "VA {va:#x}: valid 4 KiB entry while a TLB may still hold the 2 MiB entry"
                );
            }
            let hole = self.hole == Some(va >> 21) && actual == Target::Invalid;
            if hole {
                self.missed.borrow_mut().insert(va >> 21);
            }
            assert!(
                actual == old || actual == new || hole,
                "VA {va:#x} at fence {} gave {actual:?}, expected {old:?} or {new:?}",
                self.fences
            );
        }
    }
    fn fence(&mut self) {
        self.fences += 1;
        self.trace.get_mut().push(Bus::Fence);
        // Replay both arrival orders. Check every watched address at fence
        // boundaries and changed pages plus neighbours as stores arrive.
        if !self.watch.is_empty() {
            self.check(true);
            if self.pending.len() > 1 {
                let previous: Vec<_> = self
                    .pending
                    .iter()
                    .map(|(a, _)| (*a, self.visible.get(a).copied().unwrap_or(0)))
                    .collect();
                for &(a, v) in self.pending.iter().rev() {
                    self.visible.insert(a, v);
                    self.check(false);
                }
                self.visible.extend(previous);
            }
        }
        let burst = self.pending.len() > 1;
        for (a, v) in std::mem::take(&mut self.pending) {
            self.visible.insert(a, v);
            if burst && !self.watch.is_empty() {
                self.check(false);
            }
        }
        self.check(true);
    }
    fn store(&mut self, a: u64, v: u64, last: bool) {
        if self.removed {
            return;
        }
        assert!(self.live.contains(&(a & !4095)), "store to free table");
        self.trace.get_mut().push(Bus::Write(a, v));
        self.cpu.insert(a, v);
        self.pending.push((a, v));
        if last {
            self.fence();
        }
    }
    fn target(&self, va: u64) -> Target {
        lookup(|a| *self.visible.get(&a).unwrap_or(&0), va).0
    }
    fn pd0(&self, va: u64) -> u64 {
        let mut table = ROOT;
        for shift in [56, 47, 38, 29] {
            let mask = if shift == 56 { 1 } else { 511 };
            table = self
                .cpu
                .get(&(table + ((va >> shift) & mask) * 8))
                .copied()
                .unwrap_or(0)
                & 0x000f_ffff_ffff_f000;
        }
        table
    }
    fn low(&self, va: u64) -> u64 {
        self.cpu
            .get(&(self.pd0(va) + ((va >> 21) & 255) * 16))
            .copied()
            .unwrap_or(0)
    }
    fn reset_trace(&mut self) {
        self.trace.get_mut().clear();
        self.reads.set(0);
        self.fences = 0;
    }
    fn counts(&self) -> [usize; 3] {
        let written = self
            .trace
            .borrow()
            .iter()
            .map(|op| match op {
                Bus::Write(..) => 1,
                Bus::Zero(_) => 512,
                _ => 0,
            })
            .sum();
        [self.reads.get(), written, self.fences]
    }
    fn free(&mut self, pa: u64) {
        assert!(self.pending.is_empty(), "free with unfenced stores");
        assert!(
            !self.unlanded.contains(&pa),
            "table freed while stores may still be on their way to it"
        );
        assert_ne!(pa, ROOT);
        assert!(self.live.remove(&pa), "double free");
        self.trace.get_mut().push(Bus::Free(pa));
    }
}
impl V3Tables for Card {
    fn rd64(&self, a: u64) -> u64 {
        self.reads.set(self.reads.get() + 1);
        self.trace.borrow_mut().push(Bus::Read(a));
        *self.cpu.get(&a).unwrap_or(&0)
    }
    fn wr64(&mut self, a: u64, v: u64) {
        self.store(a, v, true);
    }
    #[cfg(pte_runs_backend)]
    fn write_runs(&self) -> bool {
        self.runs
    }
    #[cfg(pte_runs_backend)]
    fn write_pte(&mut self, a: u64, v: u64, last: bool) {
        self.store(a, v, last);
    }
    fn alloc_table(&mut self) -> Option<u64> {
        self.alloc_attempts += 1;
        if self.budget == 0 || self.removed {
            return None;
        }
        self.budget -= 1;
        let pa = self.next;
        self.next += 4096;
        self.trace.get_mut().push(Bus::Zero(pa));
        for j in 0..512 {
            self.cpu.insert(pa + j * 8, 0);
            self.pending.push((pa + j * 8, 0));
        }
        self.live.insert(pa);
        self.fence();
        Some(pa)
    }
    #[cfg(x52)]
    fn large_vram(&self, _root: u64, _va: u64) -> bool {
        self.large
    }
    #[cfg(x52)]
    fn large_read(&self, a: u64) -> Option<u64> {
        let reads_left = self.read_cut.get();
        if self.removed || reads_left == 0 {
            return None;
        }
        self.read_cut.set(reads_left - 1);
        Some(self.rd64(a))
    }
    #[cfg(x52)]
    fn large_write(&mut self, a: u64, word: u64, last: bool) -> Option<()> {
        // A new child must be complete before a store to a different parent.
        if let Some((prior, _)) = self.pending.last() {
            assert_eq!(
                a >> 12,
                prior >> 12,
                "child stores pending at parent publication"
            );
        }
        if self.cut == 0 || self.removed {
            self.removed = self.leaves;
            self.cut = usize::MAX;
            if self.runs {
                self.fence();
            }
            return None;
        }
        self.cut -= 1;
        // The words of the one PD0 of these tests: low = 2 MiB entry, high = pointer to a small table.
        let in_pd0 = a & !4095 == self.pd0(BASE);
        let block = (BASE >> 21) + ((a & 4095) >> 4);
        let old = self.cpu.get(&a).copied().unwrap_or(0);
        if in_pd0 && a & 8 == 0 && word & 1 != 0 && self.hole == Some(block)
            && self.refuse(RestoreFault::Store)
        {
            return None;
        }
        if in_pd0 && a & 8 == 0 && old & 1 != 0 && word == 0 {
            self.hole = Some(block);
        }
        self.store(a, word, last);
        if !in_pd0 {
            self.unlanded.insert(a & !4095);
        } else if word != 0 {
            // Published, or the large entry put back.
            self.hole = None;
            self.check(true);
        }
        Some(())
    }
    #[cfg(split_hole)]
    fn flush_tables(&mut self) -> Option<()> {
        assert!(self.pending.is_empty(), "flush with unfenced stores");
        self.trace.get_mut().push(Bus::TableFlush);
        if !self.flush_ok || self.removed {
            return None;
        }
        self.unlanded.clear();
        Some(())
    }
    #[cfg(split_hole)]
    fn leaf_gone(&mut self, root: u64, _va: u64) -> Option<()> {
        assert!(self.pending.is_empty(), "flush with unfenced stores");
        self.trace.get_mut().push(Bus::Flush(root));
        if self.silent > 0 || self.removed {
            self.silent = self.silent.saturating_sub(1);
            return None;
        }
        if self.hole.is_none() && self.refuse(RestoreFault::Flush) {
            return None;
        }
        self.trace.get_mut().push(Bus::Invalidate(root));
        if self.hole.is_none() && self.refuse(RestoreFault::Invalidate) {
            return None;
        }
        self.tlb.get_mut().clear();
        self.missed.get_mut().clear();
        Some(())
    }
    // RECOVERY_CALLBACKS

    // The first form of the split switched the live parent to a copy of the directory. Kept so that
    // `--tree` can show what this test says to that order.
    #[cfg(all(x52, not(split_hole)))]
    fn finish_table_writes(&mut self) {
        self.fence();
    }
    #[cfg(all(x52, not(split_hole)))]
    fn retire_directory(&mut self, root: u64, pa: u64) {
        self.trace.get_mut().push(Bus::Flush(root));
        if self.silent == 0 {
            self.trace.get_mut().push(Bus::Invalidate(root));
            self.tlb.get_mut().clear();
            self.free(pa);
        }
    }
    #[cfg(x52)]
    fn discard_table(&mut self, pa: u64) {
        self.free(pa);
    }
}

fn map(card: &mut Card, va: u64, pa: u64, n: u64, kind: u8, prefer: bool) -> Result<(), u64> {
    let pte = |i| v3_range_pte(pa + (i << 12), false, kind, true, true);
    #[cfg(x52)]
    if prefer && v3_large_vram_range(va, pa, n, kind) {
        return v3_map_large_vram(card, ROOT, va, n, pte);
    }
    v3_replace_4k(card, ROOT, va, n, true, pte)
}

fn clear(card: &mut Card, va: u64, n: u64) -> Result<(), u64> {
    #[cfg(x52)]
    {
        v3_clear_4k(card, ROOT, va, n, 0)
    }
    #[cfg(not(x52))]
    {
        v3_replace_4k(card, ROOT, va, n, false, |_| 0)
    }
}

fn watch(card: &mut Card, old: &[Target], new: &[Target]) {
    // The caller ended the operation before this one with a flush and an invalidate.
    card.tlb.get_mut().clear();
    card.missed.get_mut().clear();
    card.hole = None;
    card.watch = (0..old.len())
        .map(|j| (BASE + j as u64 * 4096, old[j], new[j]))
        .collect();
}

fn target(pa: u64, kind: u8) -> Target {
    Target::Pte(pa | 0xe9 | (u64::from(kind) << 8))
}

fn deterministic() {
    let mut card = Card::new(true, true);
    let old = vec![Target::Invalid; N as usize];
    let mut new = old.clone();
    for j in 0..1024 {
        new[j] = target(PA + j as u64 * 4096, 6);
    }
    watch(&mut card, &old, &new);
    map(&mut card, BASE, PA, 1024, 6, true).unwrap();
    assert_eq!(
        card.low(BASE),
        PA | 0x6e9,
        "first aligned block lacks its 2 MiB leaf"
    );
    assert_eq!(
        card.low(BASE + 0x20_0000),
        PA + 0x20_0000 | 0x6e9,
        "second 2 MiB leaf missing"
    );
    let old = new.clone();
    for j in 233..249 {
        new[j] = target(PA + 0x60_0000 + (j as u64 - 233) * 4096, 0);
    }
    watch(&mut card, &old, &new);
    card.reset_trace();
    let (pd0, tables) = (card.pd0(BASE), card.live.len());
    map(&mut card, BASE + 233 * 4096, PA + 0x60_0000, 16, 0, false).unwrap();
    assert_eq!(card.low(BASE), 0);
    assert_eq!(card.target(BASE + 233 * 4096), new[233]);
    for (j, &want) in new.iter().enumerate() {
        assert_eq!(
            card.target(BASE + j as u64 * 4096),
            want,
            "split disturbed page {j}"
        );
    }
    assert_eq!(card.pd0(BASE), pd0, "the directory itself stays");
    assert_eq!(card.live.len(), tables + 1, "one small table per split");
    // The whole table first, then in the slot: clear, flush, invalidate, publish.
    let trace = card.trace.borrow();
    let tail = &trace[trace.len() - 8..];
    let Bus::Write(small_slot, pde) = tail[6] else {
        panic!("the split does not end with the publication: {tail:?}");
    };
    assert!(
        matches!(tail[0], Bus::Fence),
        "small table not fenced: {tail:?}"
    );
    assert_eq!(
        *tail,
        [
            Bus::Fence,
            Bus::TableFlush,
            Bus::Write(pd0, 0),
            Bus::Fence,
            Bus::Flush(ROOT),
            Bus::Invalidate(ROOT),
            Bus::Write(pd0 + 8, pde),
            Bus::Fence
        ],
        "order of the split"
    );
    assert_eq!((small_slot, pde & 7), (pd0 + 8, 2));
    drop(trace);

    card.watch.clear();
    let mut occupied = Card::new(true, true);
    map(&mut occupied, BASE, PA, 512, 6, false).unwrap();
    let live = occupied.live.clone();
    map(&mut occupied, BASE, PA + 0x20_0000, 512, 0, true).unwrap();
    assert_eq!(occupied.low(BASE), 0, "existing Small-PT was displaced");
    assert_eq!(occupied.live, live);
    assert_eq!(occupied.target(BASE), target(PA + 0x20_0000, 0));
    let mut empty = Card::new(true, true);
    map(&mut empty, BASE, PA, 512, 6, true).unwrap();
    empty.budget = 0;
    clear(&mut empty, BASE, 512).unwrap();
    assert_eq!(empty.low(BASE), 0, "whole clear must need no allocation");

    // The last block below 1 TiB of video memory and the first above it.
    #[cfg(x52)]
    for (pa, fits) in [((1 << 40) - 0x20_0000, true), (1 << 40, false)] {
        assert_eq!(v3_large_vram_range(BASE, pa, 512, 6), fits, "video limit");
    }
    for (va, pa, n, kind) in [
        (BASE + 4096, PA, 512, 6),
        (BASE, PA + 4096, 512, 6),
        (BASE, PA, 513, 6),
        (BASE, PA, 512, 8),
    ] {
        let mut card = Card::new(true, true);
        map(&mut card, va, pa, n, kind, true).unwrap();
        #[cfg(x52)]
        assert!(
            !v3_large_vram_range(va, pa, n, kind),
            "ineligible range admitted"
        );
        assert_eq!(card.low(va), 0, "ineligible mapping promoted");
        assert_eq!(card.target(va), target(pa, kind));
    }
}

/// What goes wrong in a split. One table and 514 stores make one: 512 for the small table, the clear, the
/// publication.
#[derive(Clone, Copy, Debug)]
struct Trouble {
    budget: usize,
    cut: usize,
    leaves: bool,
    flush_ok: bool,
    silent: usize,
}

/// Whatever goes wrong while a 2 MiB entry is split, `Err(0)` has to be true: the block is as before, for a
/// TLB too as soon as the card answers, and the next try finds its whole work still to do.
fn failed_split(pa: u64, first: u64, len: u64, remap: bool, trouble: Trouble) {
    let mut card = Card::new(true, true);
    map(&mut card, BASE, pa, 512, 6, true).unwrap();
    let tables = card.live.len();
    let old: Vec<_> = (0..512).map(|j| target(pa + j * 4096, 6)).collect();
    let mut new = old.clone();
    for j in 0..len {
        new[(first + j) as usize] = if remap {
            target(PA + 0x4000_0000 + j * 4096, 0)
        } else {
            Target::Invalid
        };
    }
    let change = |card: &mut Card| {
        let va = BASE + first * 4096;
        if remap {
            map(card, va, PA + 0x4000_0000, len, 0, false)
        } else {
            clear(card, va, len)
        }
    };
    watch(&mut card, &old, &old);
    card.budget = trouble.budget;
    card.cut = trouble.cut;
    card.leaves = trouble.leaves;
    card.flush_ok = trouble.flush_ok;
    card.silent = trouble.silent;
    assert_eq!(change(&mut card), Err(0), "{trouble:?}");
    assert!(card.pending.is_empty());
    if card.removed {
        // Nobody can put anything back on a card that has left. No later try may call that done.
        assert_eq!(change(&mut card), Err(0), "{trouble:?}: done on no card");
        if trouble.cut == 513 {
            return;
        }
    }
    for (j, &want) in old.iter().enumerate() {
        let va = BASE + j as u64 * 4096;
        assert_eq!(card.target(va), want, "{trouble:?}: page {j} lost");
    }
    assert_eq!(card.low(BASE), pa | 0x6e9, "{trouble:?}: large entry lost");
    // A table goes back once no store to it can be on its way.
    let kept = card.live.len() - tables;
    let unsure = !trouble.flush_ok || (trouble.leaves && trouble.cut < 512);
    assert_eq!(kept, usize::from(unsure), "{trouble:?}: tables kept");
    if card.removed {
        return;
    }
    if trouble.silent <= 1 {
        let missed = card.missed.borrow();
        assert!(missed.is_empty(), "{trouble:?}: a TLB may still say nothing");
    }
    card.budget = usize::MAX;
    card.cut = usize::MAX;
    card.flush_ok = true;
    card.silent = 0;
    watch(&mut card, &old, &new);
    change(&mut card).unwrap();
    for (j, &want) in new.iter().enumerate() {
        let va = BASE + j as u64 * 4096;
        assert_eq!(card.target(va), want, "{trouble:?}: page {j}, next try");
    }
}

fn faults() {
    let old: Vec<_> = (0..512).map(|j| target(PA + j * 4096, 6)).collect();
    let part = BASE + 17 * 4096;
    let none = Trouble {
        budget: 1,
        cut: usize::MAX,
        leaves: false,
        flush_ok: true,
        silent: 0,
    };
    for remap in [false, true] {
        for trouble in [
            // A slow card answers the second time, a hung one never.
            Trouble { silent: 1, ..none },
            Trouble {
                silent: usize::MAX,
                ..none
            },
            Trouble {
                flush_ok: false,
                ..none
            },
            Trouble { budget: 0, ..none },
        ] {
            failed_split(PA, 17, 16, remap, trouble);
        }
        for cut in [0, 1, 300, 511, 512, 513] {
            for leaves in [false, true] {
                failed_split(PA, 17, 16, remap, Trouble { cut, leaves, ..none });
            }
        }
    }
    // A failed read on the way down changes nothing.
    for reads in 0..6 {
        let mut card = Card::new(true, true);
        map(&mut card, BASE, PA, 512, 6, true).unwrap();
        let live = card.live.clone();
        card.read_cut.set(reads);
        assert_eq!(clear(&mut card, part, 16), Err(0));
        assert_eq!(card.live, live);
        assert_eq!(card.target(part), target(PA + 17 * 4096, 6));
    }
    // A whole block goes without a table; the split behind it finds none and says what was done.
    let mut card = Card::new(true, true);
    map(&mut card, BASE, PA, 1024, 6, true).unwrap();
    card.budget = 0;
    assert_eq!(clear(&mut card, BASE, 512 + 16), Err(512));
    assert_eq!(card.target(BASE + 511 * 4096), Target::Invalid);
    assert_eq!(card.target(BASE + 512 * 4096), target(PA + 0x20_0000, 6));
    // Restoring a sparse area over a whole entry leaves it sparse.
    #[cfg(x52)]
    {
        let mut card = Card::new(true, true);
        map(&mut card, BASE, PA, 512, 6, true).unwrap();
        v3_clear_4k(&mut card, ROOT, BASE, 512, 8).unwrap();
        for j in 0..512 {
            assert_eq!(card.target(BASE + j * 4096), Target::Sparse);
        }
    }

    let mut card = Card::new(true, true);
    card.budget = 5; // PD4..PD0, then fail crossing the next PD1 entry.
    let va = BASE + 0x1fe0_0000;
    assert_eq!(map(&mut card, va, PA, 1024, 6, true), Ok(()));
    // The following mapping crosses a PD1 boundary after its first leaf.
    let mut card = Card::new(true, true);
    card.budget = 4;
    assert_eq!(
        map(&mut card, BASE + 0x1fe0_0000, PA, 1024, 6, true),
        Err(512)
    );
    assert_eq!(card.target(BASE + 0x1fe0_0000), target(PA, 6));
    assert_eq!(card.target(BASE + 0x2000_0000), Target::Invalid);

    // Taking a sparse reservation back splits the same way.
    let mut card = Card::new(true, true);
    map(&mut card, BASE, PA, 512, 6, true).unwrap();
    let mut new = old.clone();
    new[125..141].fill(Target::Invalid);
    watch(&mut card, &old, &new);
    v3_unsparsify(&mut card, ROOT, BASE + 125 * 4096, 16).unwrap();
    for (j, &want) in new.iter().enumerate() {
        assert_eq!(card.target(BASE + j as u64 * 4096), want);
    }
}

#[cfg(x52)]
fn mixed_clear_runs() {
    for (name, first, end, keep_large) in [
        ("start inside large leaf", 512 + 17, 1024 + 5, false),
        ("end inside large leaf", 512 - 5, 512 + 17, false),
        ("large leaf between small tables", 512 - 5, 1024 + 5, true),
    ] {
        let mut card = Card::new(true, true);
        map(&mut card, BASE, PA, 512, 6, false).unwrap();
        map(&mut card, BASE + (512 << 12), PA + (512 << 12), 512, 6, true).unwrap();
        map(&mut card, BASE + (1024 << 12), PA + (1024 << 12), 512, 6, false).unwrap();
        let slot = card.pd0(BASE) + 16;
        assert_ne!(card.low(BASE + (512 << 12)), 0);
        let tables = card.live.len();
        card.reset_trace();
        v3_unsparsify(&mut card, ROOT, BASE + (first << 12), end - first).unwrap();
        assert_eq!(card.live.len(), tables + usize::from(!keep_large), "{name}");
        assert_eq!(card.low(BASE + (512 << 12)), 0, "{name}");
        for j in 0..1536 {
            let want = if (first..end).contains(&j) {
                Target::Invalid
            } else {
                target(PA + (j << 12), 6)
            };
            assert_eq!(card.target(BASE + (j << 12)), want, "{name}, page {j}");
        }
        let trace = card.trace.borrow();
        let mut prev = None;
        for &event in trace.iter() {
            match event {
                Bus::Write(addr, _) => {
                    if addr == slot || addr == slot + 8 {
                        assert_eq!(prev, None, "{name}, run reached the large slot");
                    }
                    if let Some(last) = prev {
                        assert_eq!(addr, last + 8, "{name}, noncontiguous run");
                        assert_eq!(addr >> 12, last >> 12, "{name}, run crossed tables");
                        assert_ne!(last, slot, "{name}, large clear ran into next store");
                    }
                    prev = Some(addr);
                }
                Bus::Fence => prev = None,
                _ => assert_eq!(prev, None, "{name}, unfinished run at {event:?}"),
            }
        }
        assert_eq!(prev, None, "{name}, unfinished run on return");
        assert!(trace.windows(2).any(|p| p == [Bus::Write(slot, 0), Bus::Fence]));
        assert_eq!(trace.iter().filter(|e| **e == Bus::Fence).count(),
                   if keep_large { 3 } else { 5 }, "{name}, fences");
        println!("mixed clear with runs: {name} passed");
    }
}

fn random_faults() {
    let mut seed = 120_122u64;
    for step in 0..96 {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let kind = (seed >> 50) % 6;
        let trouble = Trouble {
            budget: usize::from(kind != 0),
            cut: match kind {
                1 | 2 => (seed >> 40) as usize % 514,
                _ => usize::MAX,
            },
            leaves: kind == 2,
            flush_ok: kind != 3,
            silent: [0, 0, 0, 0, 1, usize::MAX][kind as usize],
        };
        let (first, len) = ((seed >> 32) % 481, 1 + (seed >> 16) % 31);
        failed_split(PA + step * 0x20_0000, first, len, seed & 2 != 0, trouble);
    }
}

fn cases(emit: bool) {
    // This trace records addresses and values as well as read/write/fence order.
    // The Python runner compares patched-off and base dumps byte for byte.
    for runs in [false, true] {
        let mut ordinary = Card::new(false, runs);
        let mut checked = Card::new(false, runs);
        for card in [&mut ordinary, &mut checked] {
            map(card, BASE, PA, 1024, 6, true).unwrap();
            assert_eq!(
                card.low(BASE),
                0,
                "module switch off still installed a leaf"
            );
            map(card, BASE + 503 * 4096, PA + 0x40_0000, 64, 0, false).unwrap();
            v3_sparsify(card, ROOT, BASE + 1024 * 4096, 640).unwrap();
            v3_unsparsify(card, ROOT, BASE + 1030 * 4096, 90).unwrap();
            clear(card, BASE + 487 * 4096, 555).unwrap();
        }
        assert_eq!(*checked.trace.borrow(), *ordinary.trace.borrow());
        if emit {
            for event in checked.trace.into_inner() {
                println!("{runs} {event:?}");
            }
        }
    }
}

fn random_steps() {
    for runs in [false, true] {
        let mut model = vec![Target::Invalid; N as usize];
        let mut card = Card::new(true, runs);
        let mut seed = 0x3355_abff_1234_5678u64;
        for step in 0..384 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let block = (seed >> 40) % 4;
            let op = seed % 9;
            let kind = if seed & 0x100 != 0 { 0 } else { 6 };
            let (first, len) = if op == 0 || op == 1 || op == 2 {
                (block * 512, 512)
            } else {
                let first = (seed >> 16) % N;
                (first, (1 + (seed >> 32) % 35).min(N - first))
            };
            let va = BASE + first * 4096;
            let pa = PA + (step as u64 + 2) * 0x20_0000;
            let mut next = model.clone();
            for (delta, out) in next[first as usize..(first + len) as usize]
                .iter_mut()
                .enumerate()
            {
                *out = match op {
                    0 | 1 | 3 | 4 => target(pa + delta as u64 * 4096, kind),
                    2 | 5 | 6 => Target::Invalid,
                    _ if *out == Target::Invalid => Target::Sparse,
                    _ => *out,
                };
            }
            watch(&mut card, &model, &next);
            match op {
                0 | 1 | 3 | 4 => map(&mut card, va, pa, len, kind, op <= 1).unwrap(),
                2 | 5 => clear(&mut card, va, len).unwrap(),
                6 => v3_unsparsify(&mut card, ROOT, va, len).unwrap(),
                _ => v3_sparsify(&mut card, ROOT, va, len).unwrap(),
            }
            assert!(card.pending.is_empty(), "step {step} left pending writes");
            for (j, &want) in next.iter().enumerate() {
                assert_eq!(
                    card.target(BASE + j as u64 * 4096),
                    want,
                    "step {step}, page {j}"
                );
            }
            model = next;
            card.reset_trace();
        }
    }
}

fn counts() {
    println!("MiB layout runs mode map[R,W,F] whole-clear[R,W,F] part-64KiB[R,W,F]");
    for mib in [256, 64, 4] {
        for (label, va, pa) in [("aligned", BASE, PA), ("unaligned", BASE + 4096, PA + 4096)] {
            let n = mib * 256;
            for runs in [false, true] {
                for large in [false, true] {
                    let mut full = Card::new(large, runs);
                    let mut part = Card::new(large, runs);
                    for card in [&mut full, &mut part] {
                        map(card, va, pa, n, 6, true).unwrap();
                    }
                    let map = full.counts();
                    full.reset_trace();
                    part.reset_trace();
                    clear(&mut full, va, n).unwrap();
                    clear(&mut part, va + (n / 2 + 32) * 4096, 16).unwrap();
                    println!(
                        "{mib} {label} {runs} {large} {map:?} {:?} {:?}",
                        full.counts(),
                        part.counts()
                    );
                }
            }
        }
    }
}

// These stand-ins supply the outer sync and unmap operations to the extracted map failure path.
#[cfg(split_hole)]
struct Ga10xGpu {
    mem: Card,
}

#[cfg(split_hole)]
impl Card {
    fn unmap4k_range_opt(&mut self, root: u64, va: u64, count: u64, sparse: bool) -> Result<(), u64> {
        v3_clear_4k(self, root, va, count, if sparse { 8 } else { 0 })
    }
}

#[cfg(split_hole)]
fn sync_dma_vas(g: &mut Ga10xGpu, root: u64) -> Result<(), u32> {
    g.mem.leaf_gone(root, BASE).ok_or(1)
}

#[cfg(split_hole)]
fn route_failed_map(
    g: &mut Ga10xGpu,
    root: u64,
    va: u64,
    map_len: u64,
    written_pages: u64,
    dma_sparse: bool,
) -> Result<(), (u32, u64, bool)> {
    if let Err(st) = Err::<(), u32>(2) {
    // MAP_ERROR
    Ok(())
}

#[cfg(split_hole)]
fn abandoned_restore(name: &str, fault: RestoreFault) {
    let n = 16;
    let va = BASE + 17 * 4096;
    let remap = |card: &mut Card| map(card, va, PA + 0x4000_0000, n, 0, false);
    for refusals in [3, 1] {
        let mut card = Card::new(true, true);
        map(&mut card, BASE, PA, 512, 6, true).unwrap();
        let old: Vec<_> = (0..512).map(|j| target(PA + j * 4096, 6)).collect();
        watch(&mut card, &old, &old);
        // Page 0 is a sibling. The first wait after LOW is cleared fails with a cached miss.
        card.silent = 1;
        card.restore_fault = Some(fault);
        card.faults_left = refusals;
        card.reset_trace();
        let Err(written) = remap(&mut card) else { panic!("split unexpectedly published"); };
        assert_eq!(written, 0);
        let mut g = Ga10xGpu { mem: card };
        let outcome = route_failed_map(&mut g, ROOT, va, n * 4096, written, false);
        let missed_after_caller = g.mem.missed.borrow().contains(&(BASE >> 21));
        let card = &mut g.mem;
        let allocs = card.alloc_attempts;
        card.budget = 0;
        if refusals == 3 {
            // The caller tried again and still got no answer. The first retry stays
            // blocked before reading the empty slot or trying to allocate a table.
            let first_retry = remap(card);
            let gated_allocs = card.alloc_attempts - allocs;
            let still_missing = card.missed.borrow().contains(&(BASE >> 21));
            let recovered = remap(card);
            assert!(
                !card.missed.borrow().contains(&(BASE >> 21)),
                "{name}: neighbour still cached invalid after retry with no table"
            );
            assert_eq!(card.target(BASE), old[0], "{name}: neighbour still missing");
            assert!(missed_after_caller && still_missing, "{name}: miss injection ineffective");
            assert_eq!(first_retry, Err(0), "{name}: unconfirmed retry succeeded");
            assert_eq!(gated_allocs, 0, "{name}: allocation attempted before recovery");
            assert_eq!(recovered, Err(0), "{name}: retry should run out of tables");
            assert_eq!(card.alloc_attempts, allocs + 1);
            assert_eq!(outcome, Err((2, n * 4096, false)), "{name}: backing reservation");
        } else {
            assert!(!missed_after_caller, "{name}: caller skipped its recovery attempt");
            assert_eq!(remap(card), Err(0), "{name}: retry should run out of tables");
            assert_eq!(card.target(BASE), old[0], "{name}: neighbour still missing");
            assert_eq!(card.alloc_attempts, allocs + 1);
            assert_eq!(outcome, Err((2, 0, true)), "{name}: confirmed recovery");
        }
        let low = card.pd0(BASE);
        let restored = Bus::Write(low, PA | 0x6e9);
        assert_eq!(card.trace.borrow().iter().filter(|e| **e == restored).count(), 1,
                   "{name}: repeated the successful restore store");
    }
    println!("{name}: cached neighbour miss retired before an allocation-starved retry");
}

fn main() {
    match std::env::args().nth(1).as_deref() {
        Some("counts") => counts(),
        Some("off") => cases(true),
        #[cfg(split_hole)]
        Some("restore-store") => abandoned_restore("restore-store", RestoreFault::Store),
        #[cfg(split_hole)]
        Some("restore-flush") => abandoned_restore("restore-flush", RestoreFault::Flush),
        #[cfg(split_hole)]
        Some("restore-invalidate") => abandoned_restore("restore-invalidate", RestoreFault::Invalidate),
        _ => {
            deterministic();
            #[cfg(x52)]
            mixed_clear_runs();
            cases(false);
            faults();
            random_faults();
            random_steps();
            #[cfg(split_recovery)]
            for (name, fault) in [
                ("restore-store", RestoreFault::Store),
                ("restore-flush", RestoreFault::Flush),
                ("restore-invalidate", RestoreFault::Invalidate),
            ] {
                abandoned_restore(name, fault);
            }
            println!("2 MiB install, clear and split through an empty slot, 38 fixed and 96 random failures, prefix accounting, and 768 random steps passed");
        }
    }
}
