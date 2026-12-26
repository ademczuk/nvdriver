"""Count executed source-loop iterations while checking unaligned copies and tails."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest

LE = Path(__file__).resolve().parents[2] / "src/nvidia/src/le.rs"

PROBE = r"""
static STEPS: AtomicUsize = AtomicUsize::new(0);
use core::sync::atomic::{AtomicUsize, Ordering};
fn steps() -> usize { STEPS.swap(0, Ordering::Relaxed) }
fn main() {
    let src: [u8; 4112] = core::array::from_fn(|i| (i % 251 + 1) as u8);
    let mut page_counts = [0; 3];
    for n in (0..=17).chain([4016, 4095, 4096, 4097]) {
        for (from, to) in (0..8).zip((0..8).rev()) {
            for (extra_src, extra_dst) in [(0, 0), (3, 0), (0, 3)] {
                let mut dst = [0xa5; 4112];
                idx::copy(&mut dst[to..to+n+extra_dst], &src[from..from+n+extra_src]);
                assert_eq!(&dst[to..to+n], &src[from..from+n], "copy {n}");
                assert!(dst[..to].iter().chain(&dst[to+n..]).all(|&b| b == 0xa5));
                let copy = steps();
                idx::zero(&mut dst[to..to+n]);
                assert!(dst[to..to+n].iter().all(|&b| b == 0), "zero {n}");
                assert!(dst[..to].iter().chain(&dst[to+n..]).all(|&b| b == 0xa5));
                let zero = steps();
                if (from, to, extra_src, extra_dst) == (0, 7, 0, 0) && n >= 4016 {
                    println!("{n} bytes: copy {copy}, zero {zero}");
                    if n == 4016 { page_counts[0] = copy; }
                    if n == 4096 { page_counts[1..].copy_from_slice(&[copy, zero]); }
                }
            }
        }
    }
    assert_eq!(page_counts, [502, 512, 512], "R580 payload and 4 KiB iterations");
}
"""


class WordCopyTest(unittest.TestCase):
    def test_alignment_tails_and_iterations(self):
        def count_loops(function):
            return re.sub(r"(?m)^(        (?:while|for) .*\{)$",
                          r"\1\n            crate::STEPS.fetch_add(1, crate::Ordering::Relaxed);",
                          function[0])
        le = re.sub(r"(?ms)^    pub fn (?:copy|zero)\(.*?^    }", count_loops, LE.read_text())
        with tempfile.TemporaryDirectory() as work:
            exe = Path(work) / "probe"
            subprocess.run([os.environ.get("RUSTC", "rustc"), "--edition=2024", "-Awarnings",
                            "-O", "-o", exe, "-"], input=le + PROBE, text=True, check=True)
            result = subprocess.run([exe], capture_output=True, text=True)
            print(result.stdout, end="")
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
