"""Compile the driver's actual v3 walker with a fenced MMIO model."""
from pathlib import Path
import argparse
import os
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def between(source, first, last):
    return source[source.index(first):source.index(last, source.index(first))]


def build(tree, directory, source=None, mem=None, route=None):
    core = tree / "src/nvidia/src"
    if source is None:
        source = (core / "gpu/ga10x_gsp.rs").read_text()
    mmu = (core / "uvm/mmu_v3.rs").read_text()
    encoders = between(mmu, "pub const PAGE_4K", "#[inline]")
    encoders += between(mmu, "pub const fn split_2m_pte", "/// A PTE as")
    encoders += between(mmu, "pub const fn make_rm_pte", "/// The V3 form")
    encoders += between(mmu, "pub const PDE_ADDRESS", "#[cfg(test)]")
    walker = between(source, "pub trait V3Tables", "/// GB20x video SMSKED")
    walker += between(source, "fn v3_split_sparse_pde", "// ---- boot RPC payloads")
    if "pub fn v3_replace_4k" not in source:
        # List E precedes the replacement wrapper. Test its real scalar writer.
        walker += """
fn v3_replace_4k<T: V3Tables>(t: &mut T, root: u64, va: u64, n: u64, create: bool,
                             mut entry: impl FnMut(u64) -> u64) -> Result<(), u64> {
    v3_set_4k(t, root, va, n, create, |index, _| entry(index))
}
"""
    fixture = (HERE / "v3_large_vram_fixture.rs").read_text()
    recovery = "pub struct V3LeafRestore" in source
    if recovery:
        if mem is None:
            mem = (tree / "src/nvidia/kernel/ga10x_mem.rs").read_text()
        callbacks = between(mem, "    fn defer_leaf_restore(", "    fn large_leaf_split(")
        fixture = fixture.replace("    // RECOVERY_CALLBACKS", callbacks)
        query = between(mem, "    pub fn needs_leaf_restore(", "    pub fn forget_leaf_restore(")
        fixture = fixture.replace("    // RECOVERY_QUERY", query)
    if route is None:
        route = (tree / "src/nvidia/kernel/gsp_route.rs").read_text()
    error = between(route, "        let rollback_confirmed = written_pages", "    trace(")
    fixture = fixture.replace("    // MAP_ERROR", error)
    path = directory / "fixture.rs"
    path.write_text("mod uvm { pub mod mmu_v3 {" + encoders + "}}\n" + walker + fixture)
    exe = path.with_suffix("")
    command = [os.environ.get("RUSTC", "rustc"), "--edition=2024", "-Awarnings", "-O"]
    if "pub fn v3_replace_4k" in source:
        command += ["--cfg", "pte_runs_backend"]
    if "pub fn v3_map_large_vram" in source:
        command += ["--cfg", "x52"]
    if "fn leaf_gone" in source:
        command += ["--cfg", "split_hole"]
    if recovery:
        command += ["--cfg", "split_recovery"]
    subprocess.run(command + [str(path), "-o", str(exe)], check=True)
    return exe


WAIT = ".and_then(|()| t.leaf_gone(root, va))\n        "
PUBLISH = ".and_then(|()| t.large_write(small_slot, pde, true))"
MUTATIONS = (
    ("switch ignored", "let large_vram = t.large_vram(root, cur);", "let large_vram = true;"),
    ("full leaf forced to 4 KiB", "leaf_op == V3LeafOp::Map && whole && (big == 0 || leaf)", "false && leaf_op == V3LeafOp::Map && whole && (big == 0 || leaf)"),
    ("virtual alignment ignored", "(va | pa) & 0x1f_ffff != 0", "pa & 0x1f_ffff != 0"),
    ("physical alignment ignored", "(va | pa) & 0x1f_ffff != 0", "va & 0x1f_ffff != 0"),
    ("short block allowed", "pages & 511 != 0", "false"),
    ("compressed kind allowed", "!matches!(kind, 0 | 6)", "false"),
    ("split loses old attributes", "mmu_v3::split_2m_pte(leaf, j as usize)", "mmu_v3::split_2m_pte(leaf & !0xf78, j as usize)"),
    ("split update displaced", "entry(j - update.start, old)", "entry(j - update.start + 1, old)"),
    ("video limit ignored", " && pa < VIDEO_LIMIT && bytes <= VIDEO_LIMIT - pa", ""),
    ("last PT word left pending", "!runs || j == 511", "!runs"),
    ("leaf stays beside the small table", ".and_then(|()| t.large_write(small_slot - 8, 0, true))", ""),
    ("clear left pending", "t.large_write(small_slot - 8, 0, true)", "t.large_write(small_slot - 8, 0, false)"),
    ("cleared before the table landed", "let landed = t.flush_tables();", "let landed = Some(());"),
    ("cleared although the table may not have landed", "    let cleared = landed\n        .and(filled)", "    let cleared = filled"),
    ("cleared beside a refused store", "        .and(filled)\n", ""),
    ("published without an invalidate", WAIT + PUBLISH, PUBLISH),
    ("published although unconfirmed", WAIT + PUBLISH, ".and_then(|()| { let _ = t.leaf_gone(root, va); Some(()) })\n        " + PUBLISH),
    ("published before the clear", "        .and(filled)\n", "        .and(filled)\n        " + PUBLISH + "\n"),
    ("published in the wrong word", PUBLISH, PUBLISH.replace("small_slot", "small_slot - 8")),
    ("old entry not put back", "let stored = t.large_write(small_slot - 8, leaf, true)", "let stored = t.large_write(small_slot - 8, 0, true)"),
    ("old entry put back without its attributes", "let stored = t.large_write(small_slot - 8, leaf, true)", "let stored = t.large_write(small_slot - 8, leaf & !0x60, true)"),
    ("old entry put back without a wait", "let confirmed = stored && t.leaf_gone(root, va).is_some();", "let confirmed = stored;"),
    ("table goes back with stores on their way", "if split.is_none() && landed.is_some() {", "if split.is_none() {"),
    ("failed split leaks", "        t.discard_table(pt);\n", ""),
    ("failed split counts as done", "    t.large_leaf_split(root, va, split.is_some());\n    split\n", "    Some(())\n"),
    ("pages done lost by a failed split", "                        .ok_or(done)?;\n                    }\n                }", "                        .ok_or(0u64)?;\n                    }\n                }"),
    ("sparse fill lost over a leaf", "let leaf_op = if fill == 0 {", "let leaf_op = if fill == 0 || fill == 8 {"),
    ("clear misses active leaf", "if leaf_op == V3LeafOp::Clear && whole", "if leaf_op == V3LeafOp::Clear && whole && false"),
)


RECOVERY_MUTATIONS = (
    ("discard restore obligation", "walker", "if cleared.is_some() && !confirmed {",
     "if false {", "restore-store"),
    ("retry the wait without rewriting a refused restore", "walker", "if self.slot != 0 {",
     "if false {", "restore-store"),
    ("confirm recovery without a flush and invalidate", "walker",
     "        t.leaf_gone(self.root, self.va)", "        Some(())", "restore-invalidate"),
    ("forget a recovery whose retry fails", "mem",
     "            self.large_restore = Some(restore);", "", "restore-flush"),
    ("report clean zero-prefix rollback", "route",
     "        if g.mem.needs_leaf_restore(root) {", "        if false {", "restore-flush"),
    ("omit the immediate retry", "mem",
     "        let _ = self.confirm_leaf_restore();", "", "restore-store"),
    ("walk while recovery is outstanding", "walker",
     "    t.confirm_leaf_restore().ok_or(0u64)?;\n    use crate::uvm::mmu_v3;\n    let mut done = 0;",
     "    use crate::uvm::mmu_v3;\n    let mut done = 0;", "restore-flush"),
    ("rewrite an already restored leaf", "walker", "slot: if stored { 0 } else { small_slot - 8 },",
     "slot: small_slot - 8,", "restore-invalidate"),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=HERE.parents[1])
    parser.add_argument("--counts", action="store_true")
    parser.add_argument("--off-trace", action="store_true")
    parser.add_argument("--mutations", action="store_true")
    parser.add_argument("--recovery", choices=("restore-store", "restore-flush", "restore-invalidate"))
    parser.add_argument("--recovery-mutations", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        exe = build(args.tree, directory)
        if args.recovery:
            subprocess.run([exe, args.recovery], check=True)
        elif args.counts or args.off_trace:
            subprocess.run([exe, "counts" if args.counts else "off"], check=True)
        else:
            subprocess.run([exe], check=True)
        if args.mutations:
            source = (args.tree / "src/nvidia/src/gpu/ga10x_gsp.rs").read_text()
            for name, old, new in MUTATIONS:
                assert source.count(old) == 1, (name, old)
                exe = build(args.tree, directory, source.replace(old, new))
                result = subprocess.run([exe], text=True, capture_output=True)
                assert result.returncode == 101 and "panicked" in result.stderr, (name, result)
                reason = next(line for line in result.stderr.splitlines() if "panicked" in line)
                detail = result.stderr.split(reason + "\n", 1)[1].splitlines()[0]
                print(f"caught {name}: {detail}", flush=True)

        if args.recovery_mutations:
            files = {
                "walker": args.tree / "src/nvidia/src/gpu/ga10x_gsp.rs",
                "mem": args.tree / "src/nvidia/kernel/ga10x_mem.rs",
                "route": args.tree / "src/nvidia/kernel/gsp_route.rs",
            }
            versions = {key: path.read_text() for key, path in files.items()}
            for name, file, old, new, case in RECOVERY_MUTATIONS:
                assert versions[file].count(old) == 1, (name, old)
                mutated = dict(versions)
                mutated[file] = mutated[file].replace(old, new)
                exe = build(args.tree, directory, mutated["walker"], mutated["mem"], mutated["route"])
                result = subprocess.run([exe, case], text=True, capture_output=True)
                assert result.returncode == 101 and "panicked" in result.stderr, (name, result)
                reason = next(line for line in result.stderr.splitlines() if "panicked" in line)
                detail = result.stderr.split(reason + "\n", 1)[1].splitlines()[0]
                print(f"caught {name}: {detail}", flush=True)


if __name__ == "__main__":
    main()
