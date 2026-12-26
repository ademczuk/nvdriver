"""Compile the real walker and MMU encoders with a tracing table backend."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2] / "src/nvidia/src"


class Runs(unittest.TestCase):
    def test_fence(self):
        src = (ROOT.parents[2] / "kernel-open/nvidia/pci_adapter.c").read_text()
        writer = src[src.index("int nv_rs_pci_bar1_wc_write64("):src.index("int nv_rs_pci_bar1_wc_write_words(")]
        switch = src[src.index("static bool pte_write_runs"):src.index("static bool enable_resizable_bar")]
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "stores"
            subprocess.run(["cc", "-x", "c", "-", "-o", str(exe)], input=STORES + switch + writer + CHECK,
                           text=True, check=True)
            subprocess.run([str(exe)], check=True)

    def test_runs(self):
        self.run_walker(TEST)

    def test_unsparsify_runs(self):
        self.run_walker(UNSPARSIFY)

    def run_walker(self, test):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "runs.rs"
            source = Path(os.environ.get("V3_SOURCE_ROOT", ROOT))
            src = (source / "gpu/ga10x_gsp.rs").read_text()
            mmu = (source / "uvm/mmu_v3.rs").read_text()
            # Omit the v2 translator and unrelated protection encoders.
            encoders = mmu[mmu.index("pub const PAGE_4K"):mmu.index("#[inline]")]
            encoders += mmu[mmu.index("pub const PDE_ADDRESS"):mmu.index("#[cfg(test)]")]
            encoders += mmu[mmu.index("pub const fn split_2m_pte"):mmu.index("/// A PTE as")]
            walker = src[src.index("pub trait V3Tables"):src.index("/// The version 3 4 KiB PTE")]
            walker += src[src.index("fn v3_split_sparse_pde"):src.index("// ---- boot RPC payloads ----")]
            path.write_text("mod uvm { pub mod mmu_v3 {" + encoders + "}}" + walker + CARD + test)
            cfg = ["--cfg", "has_write_runs"] if "fn write_runs(" in walker else []
            subprocess.run(["rustc", "--edition=2024", "-Awarnings", str(path),
                            *cfg, "-o", str(path.with_suffix(""))], check=True)
            subprocess.run([str(path.with_suffix(""))], check=True)


STORES = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <errno.h>
#define NV_RS_PCI_HOST_FIXTURE
typedef unsigned long long u64;
#define __iomem
struct nv_rs_pci { void *bar1_wc; u64 bar1_wc_length; };
static int fences, writes;
static bool nv_rs_pci_is_removed(struct nv_rs_pci *p) { return !p->bar1_wc; }
static void nv_rs_pci_context_wc_flush(void) { fences++; }
static void nv_rs_pci_write_pte64(u64 v, void *p) { *(u64 *)p = v; writes++; }
"""
CHECK = r"""
int main(void) {
    u64 data[512] = {0};
    struct nv_rs_pci p = {data, sizeof data};
    pte_write_runs = true;
    for (int i = 0; i < 512; i++) {
        assert(!nv_rs_pci_bar1_wc_write64(&p, i*8, i+1, i==511));
        assert(data[i] == i+1 && fences == (i==511));
    }
    assert(!nv_rs_pci_bar1_wc_write64(&p, 0, 7, false));
    assert(nv_rs_pci_bar1_wc_write64(&p, 4096, 9, false) == -ERANGE);
    assert(fences == 2 && writes == 513);
    assert(!nv_rs_pci_bar1_wc_write64(&p, 0, 3, false));
    p.bar1_wc = NULL;
    assert(nv_rs_pci_bar1_wc_write64(&p, 8, 0, false) == -ENODEV);
    assert(fences == 3 && writes == 514 && data[1] == 2);
}
"""

CARD = r"""
use std::cell::RefCell;
use std::collections::BTreeMap;


#[derive(Clone, Default)]
struct Card {
    words: BTreeMap<u64, u64>,
    log: RefCell<Vec<(char, u64)>>,
    next: u64,
    fast: bool,
    limit: u64,
}
impl V3Tables for Card {
    fn rd64(&self, a: u64) -> u64 {
        self.log.borrow_mut().push(('R', a));
        *self.words.get(&a).unwrap_or(&0)
    }
    fn wr64(&mut self, a: u64, v: u64) {
        self.store(a, v, true);
    }
    #[cfg(has_write_runs)]
    fn write_runs(&self) -> bool { self.fast }
    #[cfg(has_write_runs)]
    fn write_pte(&mut self, a: u64, v: u64, last: bool) {
        self.store(a, v, last);
    }
    fn alloc_table(&mut self) -> Option<u64> {
        if self.next >= self.limit { return None }
        self.next += 4096;
        Some(self.next)
    }
}
impl Card {
    fn store(&mut self, a: u64, v: u64, last: bool) {
        self.log.get_mut().push(('W', a));
        if v == 0 { self.words.remove(&a); } else { self.words.insert(a, v); }
        if last { self.log.get_mut().push(('F', a)); }
    }
}
fn card(fast: bool) -> Card {
    Card { fast, next: 4096, limit: 1 << 24, ..Default::default() }
}
fn counts(c: &Card) -> Vec<usize> {
    ['R','W','F'].iter().map(|k| c.log.borrow().iter().filter(|x| x.0 == *k).count()).collect()
}
"""

TEST = r"""
fn main() {
    for fast in [false, true] {
        let mut c = card(fast);
        v3_replace_4k(&mut c,4096,0,65536,true,|i| (i<<12)|1).unwrap();
        println!("fast={fast} cold {:?}",counts(&c));
        if fast {
            let log = c.log.borrow();
            let first = log.iter().position(|&x| x == ('W',24576)).unwrap();
            assert_eq!(log[first+512], ('F',24576+511*8));
            assert_eq!(log[first+513], ('W',20488));
            assert_eq!(counts(&c), [640,65668,260]);
        }
        for create in [true,false] {
            c.log.get_mut().clear();
            v3_replace_4k(&mut c,4096,0,65536,create,|i| if create {(i<<12)|5} else {0}).unwrap();
            println!("fast={fast} create={create} {:?}",counts(&c));
            assert_eq!(counts(&c), if fast {[640,65536,128]} else {[66176,65536,65536]});
        }
    }
    let mut split = card(true);
    v3_sparsify(&mut split,4096,0,512).unwrap();
    v3_replace_4k(&mut split,4096,4096,1,true,|_|1).unwrap();
    assert_eq!(split.words[&split.next],uvm::mmu_v3::make_sparse_pte());
    assert_eq!(split.words[&(split.next+8)],1);
    let mut a = card(false);
    let mut b = card(true);
    let mut seed = 42u64;
    for step in 0..20000 {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let va = ((seed >> 32) % 2048) << 12;
        let n = 1 + (seed >> 16) % 19;
        for c in [&mut a,&mut b] {
            c.log.get_mut().clear();
            match seed % 5 {
                0 => v3_sparsify(c,4096,va,n).unwrap(),
                1 => v3_replace_4k(c,4096,va,n,false,|_|0).unwrap(),
                _ => v3_replace_4k(c,4096,va,n,true,|i| (seed.wrapping_add(i)<<12)|1).unwrap(),
            }
            assert_ne!(c.log.borrow().last().map(|x|x.0),Some('W'));
        }
        assert_eq!(a.words,b.words,"step {step}");
        assert_eq!(a.next,b.next);
    }
    for fast in [false,true] {
        let mut c = card(fast);
        c.limit = 24576;
        assert_eq!(v3_replace_4k(&mut c,4096,510<<12,4,true,|_|1),Err(2));
        assert_eq!(c.words[&(24576+511*8)],1);
        assert_eq!(c.log.borrow().last().unwrap().0,'R');
    }
}
"""

UNSPARSIFY = r"""
const ROOT_PA: u64 = 4096;

fn clear_pair(a: &mut Card, b: &mut Card, first: u64, n: u64, result: Result<(), u64>) {
    for c in [&mut *a, &mut *b] {
        c.log.get_mut().clear();
        assert_eq!(v3_unsparsify(c, ROOT_PA, first << 12, n), result);
    }
    assert_eq!(a.words, b.words, "entry values for pages {first}..{}", first + n);
    assert_eq!(a.next, b.next, "allocated tables");
    let a_log = a.log.borrow();
    let b_log = b.log.borrow();
    assert!(a_log.iter().filter(|x| x.0 != 'F').eq(b_log.iter().filter(|x| x.0 != 'F')),
            "read/store order for pages {first}..{}", first + n);
    assert!(a_log.windows(2).all(|p| p[0].0 != 'W' || p[1] == ('F', p[0].1)));
    assert_ne!(a_log.last().map(|e| e.0), Some('W'));
    let mut pending = None;
    for &(op, at) in b_log.iter() {
        match op {
            'W' => {
                if let Some(prev) = pending {
                    assert_eq!(at, prev + 8, "write run must be contiguous");
                    assert_eq!(at >> 12, prev >> 12, "write run crossed a table");
                }
                pending = Some(at);
            }
            'F' => assert_eq!(pending.take(), Some(at), "fence ends its run"),
            'R' => assert_eq!(pending, None, "unfinished run before read"),
            _ => unreachable!(),
        }
    }
    assert_eq!(pending, None, "unfinished run on exit");
}

fn map(c: &mut Card, first: u64, n: u64) {
    v3_set_4k(c, ROOT_PA, first << 12, n, true, |i, _| ((first + i) << 12) | 1).unwrap();
}

fn main() {
    let mut results = Vec::new();
    for (name, first, n, scalar, runs) in [
        ("256 MiB", 0, 65536, [768, 65536, 65536], [768, 65536, 128]),
        ("part of 64 KiB", 3, 8, [6, 8, 8], [6, 8, 1]),
        ("sparse PD0 split and whole PD0 clear", 508, 516, [12, 520, 520], [12, 520, 517]),
        ("whole sparse PD1 clear", 0, 1 << 17, [4, 1, 1], [4, 1, 1]),
        ("absent PD0 child and absent PD1 child", (1 << 17) - 1, 2, [10, 0, 0], [10, 0, 0]),
    ] {
        let mut a = card(false);
        match name {
            "sparse PD0 split and whole PD0 clear" => v3_sparsify(&mut a, ROOT_PA, 0, 1024).unwrap(),
            "whole sparse PD1 clear" => v3_sparsify(&mut a, ROOT_PA, 0, 1 << 17).unwrap(),
            "absent PD0 child and absent PD1 child" => map(&mut a, 0, 1),
            _ => map(&mut a, 0, n.max(16)),
        }
        let mut b = a.clone();
        b.fast = true;
        clear_pair(&mut a, &mut b, first, n, Ok(()));
        println!("{name} R/W/F off {:?} on {:?}", counts(&a), counts(&b));
        assert_eq!(counts(&a), scalar, "{name}, scalar");
        results.push((name, counts(&b), runs));
    }

    let mut seed = 42u64;
    for i in 0..1024 {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let first = (seed >> 32) % 2048;
        let n = 1 + (seed >> 19) % 600;
        let mut a = card(false);
        // A sparse PD0, an existing table, a hole, and either another sparse PD0 or a leaf table.
        v3_sparsify(&mut a, ROOT_PA, 0, 512).unwrap();
        map(&mut a, 512, 512);
        if i % 2 == 0 {
            v3_sparsify(&mut a, ROOT_PA, 1536 << 12, 512).unwrap();
        } else {
            map(&mut a, 1536, 53);
        }
        let mut b = a.clone();
        b.fast = true;
        clear_pair(&mut a, &mut b, first, n, Ok(()));
    }
    println!("1024 randomized clears matched in entries, allocations and read/store order");

    let mut a = card(false);
    map(&mut a, 510, 2);
    v3_sparsify(&mut a, ROOT_PA, 512 << 12, 512).unwrap();
    a.limit = a.next;
    let mut b = a.clone();
    b.fast = true;
    clear_pair(&mut a, &mut b, 510, 4, Err(2));
    assert_eq!(counts(&a), [12, 2, 2]);
    results.push(("split allocation failure after two clears", counts(&b), [12, 2, 1]));

    for (name, actual, expected) in results {
        assert_eq!(actual, expected, "{name}, runs");
    }
}
"""

if __name__ == "__main__":
    unittest.main()
