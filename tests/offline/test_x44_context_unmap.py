"""Compile the actual context teardown wrapper with a traced page-table backend."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("X44_SOURCE_ROOT", Path(__file__).resolve().parents[2]))


class ContextUnmap(unittest.TestCase):
    def test_one_range_per_nonempty_buffer(self):
        source = (ROOT / "src/nvidia/kernel/ga10x_objects.rs").read_text()
        start = source.index("fn unmap_ctx_bufs(")
        end = source.index("\n}", start) + len("\n}")
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "context_unmap"
            subprocess.run(
                ["rustc", "--edition=2024", "-Awarnings", "-", "-o", str(exe)],
                input=FIXTURE + source[start:end] + CHECK,
                text=True,
                check=True,
            )
            subprocess.run([str(exe)], check=True)


FIXTURE = r"""
use std::cell::RefCell;

#[derive(Debug, PartialEq)]
enum Call { Page(u64, u64), Range(u64, u64, u64), Invalidate(u64), Flush }
#[derive(Default)]
struct Mem(RefCell<Vec<Call>>);
impl Mem {
    fn unmap4k(&mut self, root: u64, va: u64) {
        self.0.get_mut().push(Call::Page(root, va));
    }
    fn unmap4k_range_ctx(&mut self, root: u64, va: u64, bytes: u64) {
        self.0.get_mut().push(Call::Range(root, va, bytes));
    }
    fn tlb_invalidate(&self, root: u64) -> Result<(), i32> {
        self.0.borrow_mut().push(Call::Invalidate(root));
        Ok(())
    }
}
#[derive(Default)]
struct Ga10xGpu { mem: Mem }
// The ordering test also exercises this helper with the real flush wrapper.
fn flush_context_tlb(g: &mut Ga10xGpu, root: u64) -> Result<(), i32> {
    g.mem.0.get_mut().push(Call::Flush);
    g.mem.tlb_invalidate(root)
}
"""

CHECK = r"""
fn main() {
    let mut g = Ga10xGpu::default();
    unmap_ctx_bufs(&mut g, 0, &[0x4000; 3], &[0x3000; 3]);
    unmap_ctx_bufs(&mut g, 1, &[0, 0x8000, 0], &[1, 0, 1]);
    assert!(g.mem.0.borrow().is_empty());
    unmap_ctx_bufs(&mut g, 1, &[0x4000, 0, 0x9000], &[0x2001, 2, 1]);
    let calls = g.mem.0.into_inner();
    assert_eq!(&calls[..2], &[Call::Range(1, 0x4000, 0x2001), Call::Range(1, 0x9000, 1)]);
    assert_eq!(calls.last(), Some(&Call::Invalidate(0)));
    assert!(calls.len() <= 4);
}
"""

if __name__ == "__main__":
    unittest.main()
