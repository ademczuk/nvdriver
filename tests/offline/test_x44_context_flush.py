"""Check every context invalidation site and compile the real ordering helper."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("X44_SOURCE_ROOT", Path(__file__).resolve().parents[2]))


def function(source, name):
    start = source.index(f"fn {name}(")
    return source[start:source.index("\n}", start) + len("\n}")]


class ContextFlush(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = (ROOT / "src/nvidia/kernel/ga10x_objects.rs").read_text()

    def test_all_five_sites_use_ordered_invalidation(self):
        for name, root, count in (
            ("chan_release", "root", 1),
            ("unmap_ctx_bufs", "0", 1),
            ("golden_run", "0", 1),
            ("media_object_alloc", "vas_root", 2),
        ):
            with self.subTest(name=name):
                body = function(self.source, name)
                self.assertFalse(".tlb_invalidate(" in body, f"{name} bypasses the FB flush")
                self.assertEqual(body.count(f"flush_context_tlb(g, {root})"), count)
        golden = function(self.source, "golden_run")
        self.assertTrue("flush_context_tlb(g, 0)?;" in golden, "golden run goes on after failed synchronization")
        media = function(self.source, "media_object_alloc")
        self.assertTrue("ready.and_then(|()| g.rm_control(" in media, "media promotes after failed synchronization")

    def test_flush_completes_first_and_failure_is_rate_limited(self):
        self.assertTrue("fn flush_context_tlb(" in self.source, "missing ordered flush helper")
        helper = function(self.source, "flush_context_tlb")
        unmap = function(self.source, "unmap_ctx_bufs")
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "context_flush"
            subprocess.run(
                ["rustc", "--edition=2024", "-Awarnings", "-", "-o", str(exe)],
                input=FIXTURE + helper + unmap + CHECK,
                text=True,
                check=True,
            )
            subprocess.run([str(exe)], check=True)


FIXTURE = r"""
use std::{cell::RefCell, ffi::c_void, sync::atomic::{AtomicU64, Ordering}};

#[derive(Debug, PartialEq)]
enum Event { Write, Flush, Invalidate(u64), Log(&'static [u8], u64) }
thread_local! { static EVENTS: RefCell<Vec<Event>> = const { RefCell::new(Vec::new()) }; }
fn record(e: Event) { EVENTS.with_borrow_mut(|events| events.push(e)); }
fn events() -> Vec<Event> { EVENTS.take() }

mod ga10x_gsp {
    use super::*;
    pub static NOW: AtomicU64 = AtomicU64::new(0);
    pub fn now_ns() -> u64 { NOW.load(Ordering::Relaxed) }
    pub fn error(_: *mut c_void, what: &'static [u8], root: u64, _: u64, _: u64, _: u64) {
        record(Event::Log(what, root));
    }
}
struct Mem { error: Result<(), i32> }
impl Mem {
    fn unmap4k(&mut self, _: u64, _: u64) { record(Event::Write); }
    fn unmap4k_range_ctx(&mut self, _: u64, _: u64, _: u64) { record(Event::Write); }
    fn tlb_invalidate(&self, root: u64) -> Result<(), i32> {
        record(Event::Invalidate(root));
        self.error
    }
}
struct Ga10xGpu { pci: *mut c_void, mem: Mem, error: Result<(), i32> }
impl Ga10xGpu {
    fn fb_flush(&mut self) -> Result<(), i32> {
        record(Event::Flush);
        self.error
    }
}
"""

CHECK = r"""
fn main() {
    use Event::*;
    let mut g = Ga10xGpu { pci: std::ptr::null_mut(), mem: Mem { error: Ok(()) }, error: Ok(()) };
    unmap_ctx_bufs(&mut g, 1, &[0x4000, 0x8000, 0], &[1, 1, 1]);
    assert_eq!(events(), [Write, Write, Flush, Invalidate(0)]);
    unmap_ctx_bufs(&mut g, 1, &[0; 3], &[1; 3]);
    assert!(events().is_empty());

    g.error = Err(-110);
    assert_eq!(flush_context_tlb(&mut g, 0x1000), Err(-110));
    assert_eq!(events(), [Flush, Invalidate(0x1000), Log(b"context FB flush failed (root, errno)\0", 0x1000)]);
    ga10x_gsp::NOW.store(999_999_999, Ordering::Relaxed);
    assert_eq!(flush_context_tlb(&mut g, 0x1000), Err(-110));
    assert_eq!(events(), [Flush, Invalidate(0x1000)]);

    g.error = Ok(());
    g.mem.error = Err(-5);
    ga10x_gsp::NOW.store(1_000_000_000, Ordering::Relaxed);
    assert_eq!(flush_context_tlb(&mut g, 0x2000), Err(-5));
    assert_eq!(events(), [Flush, Invalidate(0x2000), Log(b"context TLB invalidate failed (root, errno)\0", 0x2000)]);
}
"""

if __name__ == "__main__":
    unittest.main()
