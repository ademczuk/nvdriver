#[test]
fn x44_context_unmap_matches_scalar() {
    unsafe extern "C" {
        fn fixture_pt_window(base: *mut u64, bytes: u64);
        fn fixture_pt_fences() -> u32;
        fn fixture_pt_open() -> u32;
        fn fixture_pt_runs(on: bool);
    }

    const FLOOR: u64 = 0x10_0000;
    const BASE: u64 = 0x1fe0_0000;
    const PAGES: usize = 64;
    struct Space {
        mem: Ga10xMem,
        words: std::vec::Vec<u64>,
        bitmap: std::boxed::Box<[u64; PAGES / 64]>,
        root: u64,
    }
    impl Space {
        fn new(v3: bool) -> Self {
            let mut s = Self {
                mem: unsafe { core::mem::zeroed() },
                words: std::vec![0; PAGES * 512],
                bitmap: std::boxed::Box::new([0; PAGES / 64]),
                root: 0,
            };
            s.mem.regs = Regs(s.words.as_mut_ptr().cast());
            s.mem.test_set_pool(FLOOR, s.bitmap.as_mut_slice());
            s.mem.v3 = v3;
            s.bind(true);
            s.root = s.mem.alloc(0x1000, 0x1000).unwrap();
            s
        }

        fn bind(&mut self, runs: bool) {
            unsafe {
                fixture_pt_window(self.words.as_mut_ptr(), (PAGES as u64) << 12);
                fixture_pt_runs(runs);
            }
        }

        fn detach_pt(&self, va: u64) -> Option<(u64, u64)> {
            let (dirs, n) = self.mem.dirs(va);
            let mut table = self.root;
            for &off in &dirs[..n - 1] {
                table = self.mem.pde_target(self.mem.rd64(table + off))?;
            }
            let slot = table + dirs[n - 1];
            let entry = self.mem.rd64(slot);
            self.mem.wr64(slot, 0);
            Some((slot, entry))
        }
    }
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            unsafe { fixture_pt_window(core::ptr::null_mut(), 0) };
        }
    }
    let _reset = Reset;
    for v3 in [false, true] {
        let mut old = Space::new(v3);
        let mut new = Space::new(v3);
        let mut seed = 0x44u64;
        // Five directed cases followed by 5,000 pseudorandom steps.
        for step in 0..5005 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let (op, first, len) = match step {
                0 => (0, 508, 517 * 0x1000),
                1 => (1, 510, 513 * 0x1000 + 1),
                2 => (0, 508, 517 * 0x1000),
                3 => (3, 510, 514 * 0x1000),
                4 => (1, 511, 0),
                _ => {
                    let page = (seed >> 32) % 2048;
                    let len = ((seed >> 16) % 24) * 0x1000 + (seed >> 8) % 0x1000;
                    ((seed >> 56) % 5, page, len)
                }
            };
            let va = BASE + first * 0x1000;
            let pa = 0x2_0000_0000 + (seed & 0x0fff_f000);
            // Operation 4 uses a duplicate handle: it resolves to the same physical root.
            let roots = |s: &Space| [s.root, s.root];
            let mut oracle = [None, None];
            let mut fences = [0; 2];
            let runs = step < 5 || seed & 1 != 0;
            for (lane, space) in [&mut old, &mut new].into_iter().enumerate() {
                let root = roots(space)[usize::from(op == 4)];
                space.bind(runs);
                let lost = if op == 3 { space.detach_pt(va) } else { None };
                let before = unsafe { fixture_pt_fences() };
                let used = space.mem.int_used;
                if op == 0 {
                    oracle[lane] = Some(
                        space
                            .mem
                            .map4k_range_ctx(root, va, pa, len, false, true, false),
                    );
                } else {
                    if lane == 0 {
                        for off in (0..len).step_by(0x1000) {
                            space.mem.unmap4k(root, va + off);
                        }
                    } else {
                        space.mem.unmap4k_range_ctx(root, va, len);
                    }
                    assert_eq!(space.mem.int_used, used, "step {step}: unmap allocated");
                }
                fences[lane] = unsafe { fixture_pt_fences() } - before;
                assert_eq!(unsafe { fixture_pt_open() }, 0, "step {step}: unclosed run");
                if let Some((slot, entry)) = lost {
                    space.mem.wr64(slot, entry);
                }
            }
            assert_eq!(oracle[0], oracle[1], "v3={v3}, step {step}: map status");
            assert!(oracle[0].is_none_or(|status| status.is_ok()));
            assert_eq!(old.bitmap, new.bitmap, "v3={v3}, step {step}: allocations");
            assert!(
                old.words == new.words,
                "v3={v3}, step {step}: table contents"
            );
            let probe = |s: &mut Space| {
                s.bind(true);
                [va, va + len, va + len.saturating_sub(1)].map(|addr| s.mem.probe4k(s.root, addr))
            };
            assert_eq!(
                probe(&mut old),
                probe(&mut new),
                "v3={v3}, step {step}: probe"
            );
            if step == 1 {
                assert_eq!(fences, [514, 2], "v3={v3}: fenced once per touched PT");
            }
            if v3 && !runs && op != 0 {
                assert_eq!(fences[0], fences[1], "step {step}: scalar v3 switch");
            }
            if step == 4 {
                assert_eq!(fences, [0, 0], "v3={v3}: empty request");
            }
        }
    }
}
