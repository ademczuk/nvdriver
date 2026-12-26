"""Link the first-map C paths against the driver's allocation ledger and C ABI."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("X78_ROOT", HERE.parents[1]))
C_SOURCE = Path("kernel-open/nvidia/rmapi_node.c")
RUST_ABI = Path("src/nvidia/kernel/rmapi_memory.rs")
LEDGER = Path("src/nvidia/src/rmapi/alloc_registry.rs")

C_TYPES = (
    "enum nv_rs_pool_kind", "struct nv_rs_rmapi_sysmem_plan",
    "struct nv_rs_rmapi_dma_map", "struct nv_rs_ext_release_work",
    "struct nv_rs_rmapi_alloc", "struct nv_rs_rmapi_sysmem_pending",
    "struct nv_rs_dma_check_ctx",
)
# Keep source order so the fixture needs only declarations across kernel boundaries.
C_FUNCTIONS = """
pool_claim_release_locked dma_array_pages dma_sg_pages dma_map_pages return_map_charge
dma_map_free_locked release_charge uncharge_extra alloc_dma_dir dma_map_has_mappings
dma_map_unmap_hw dma_map_free_unmapped dma_map_unmap_pending_unlock dma_map_whole
dma_single_sg_base dma_map_alloc dma_unmap_whole_discard alloc_unmap_dma alloc_find
kernel_is_vmap alloc_unmap alloc_destroy_deferred alloc_destroy alloc_destroy_pages
alloc_put_deferred alloc_put unreserve_alloc_parts unreserve_alloc
prepare_pages publish_pages discard_prepared_pages os_alloc_pages take_prepared_pages
finish_sysmem free_pages_deferred os_free_pages pfn_array_pages dma_map_drop_pfn_bits
dma_map_alloc_pfn_index
dma_refund_sg_locked whole_map_needs_sync try_whole_map_locked os_page_dma
os_page_dma_batch_per_page_locked dma_copy_encoded dma_fill_contiguous dma_read_mapped
os_page_dma_batch
""".split()
RUST_FUNCTIONS = """
reserve reserve_map unreserve_map pool_popped unreserve pool_claim charge_extra uncharge_extra
release_charge charge_map map_fresh_need return_map_charge insert find retain retain_ptr
mark_freed_and_put put_token put_ptr total_pages reserved_pages
""".split()

# Vec supplies storage only. Admission, bookkeeping, token generation and C ABI
# argument/result handling are compiled from the driver. This fixture is serialized.
RUST_HOST = r"""
use core::{ffi::c_void, ptr};
use alloc_registry::{AllocLedger, AllocRecord};

struct KernelVec<T>(Vec<T>);
impl<T> KernelVec<T> {
    const fn new() -> Self { Self(Vec::new()) }
    fn as_slice(&self) -> &[T] { &self.0 }
    fn as_mut_slice(&mut self) -> &mut [T] { &mut self.0 }
    fn push(&mut self, value: T) -> Option<()> {
        self.0.try_reserve(1).ok()?;
        self.0.push(value);
        Some(())
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn record(token: u64, out: *mut u64) -> bool {
    let slots = unsafe { &*ptr::addr_of!(ALLOC_SLOTS) };
    let Some(rec) = slots.as_slice().iter().flatten().find(|r| r.token == token) else {
        return false;
    };
    unsafe {
        ptr::copy_nonoverlapping(
            [rec.charge, rec.map_charge, rec.users.into(), rec.freed.into()].as_ptr(), out, 4,
        );
    }
    true
}
"""

# Each edit must match once in its production function and compile successfully.
MUTATIONS = (
    ("double-reserved", "rs", "return_map_charge",
     "        self.uncharge_detached(pages, user_pinned);",
     "        self.uncharge_detached(pages, user_pinned);\n"
     "        self.uncharge_detached(pages, user_pinned);"),
    ("missing-reserved", "c", "dma_map_free_locked",
     "    nv_rs_alloc_reg_return_map_charge(alloc_token, reserved, user_pinned);",
     "    (void)alloc_token;"),
    ("wrong-record", "rs", "return_map_charge", "if rec.token == token {",
     "if rec.token == token || rec.ptr != 0 {"),
    ("early-reserved", "c", "free_pages_deferred",
     "    if (ptr && !destroy)\n        nv_rs_rmapi_alloc_unmap(ptr);",
     "    if (ptr && !destroy) {\n"
     "        struct nv_rs_rmapi_alloc *alloc = ptr;\n"
     "        nv_rs_alloc_reg_uncharge_extra(nv_rs_rmapi_dma_map_pages(alloc->count),\n"
     "                                     alloc->user_pinned);\n"
     "        nv_rs_rmapi_alloc_unmap(ptr);\n    }"),
    ("double-index", "c", "dma_map_alloc_pfn_index", "    if (index)\n",
     "    if (index)\n"
     "        (void)nv_rs_alloc_reg_charge_extra(charge, dm->user_pinned, 0,\n"
     "                                          nv_rs_rmapi_total_max_pages(),\n"
     "                                          nv_rs_rmapi_memory_max_pages());\n"
     "    if (index)\n"),
    ("missing-bounce-map", "c", "try_whole_map_locked", "    if (!bounce)\n        return 0;",
     "    if (!bounce)\n        return 0;\n    dm->charge = dm->reserved;"),
)


def extract(source, opening, closing):
    match = re.search(opening + r".*?^" + closing + r"$", source, re.M | re.S)
    if not match:
        raise AssertionError(f"source definition missing: {opening}")
    return match.group()


def c_function(source, name):
    return extract(source, rf"^\w[^\n]*\bnv_rs_{name}\([^;{{}}]*\)\n\{{", r"\}")


def mutate(body, old, new):
    if body.count(old) != 1:
        raise AssertionError(f"expected exactly one mutation site: {old}")
    return body.replace(old, new)


def prove_old_fixture_misses_double_refund(tmp, c_source, ledger):
    # Give X59 the same source tree that X78 is about to compile. It reads
    # rmapi_node.c and its counter stubs never reach the mutated Rust body.
    for path, contents in ((C_SOURCE, c_source), (LEDGER, ledger)):
        destination = tmp / path
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(contents)
    old = subprocess.run(
        [sys.executable, "-B", str(HERE / "test_x59_page_map.py")],
        env=dict(os.environ, X59_ROOT=str(tmp)), capture_output=True, text=True, timeout=30,
    )
    if old.returncode or "PASS published preparation" not in old.stdout:
        raise AssertionError((old.stdout, old.stderr))
    print("X59 on the double-reserved mutant: exit 0", flush=True)


def compile_and_run(root, mutation=None):
    c_source = (root / C_SOURCE).read_text()
    abi = (root / RUST_ABI).read_text()
    ledger = (root / LEDGER).read_text()
    c_types = [extract(c_source, rf"^{name} \{{", r"\};") for name in C_TYPES]
    c_code = []
    for name in C_FUNCTIONS:
        symbol = name if name.startswith("pool_") else f"rmapi_{name}"
        body = c_function(c_source, symbol)
        if mutation and mutation[1:3] == ("c", name):
            body = mutate(body, *mutation[3:])
        c_code.append(body)
    if mutation and mutation[1] == "rs":
        method = extract(ledger, rf"^    pub fn {mutation[2]}\(", r"    \}")
        ledger = mutate(ledger, method, mutate(method, *mutation[3:]))
    rust_storage = re.search(r"^static mut ALLOC_LEDGER:.*\nstatic mut ALLOC_SLOTS:.*$", abi, re.M)
    rust_abi = [extract(
        abi, rf'^#\[unsafe\(no_mangle\)\]\npub unsafe extern "C" fn nv_rs_alloc_reg_{name}\(',
        r"\}",
    ) for name in RUST_FUNCTIONS]
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        (tmp / "driver_types.h").write_text("\n".join(c_types))
        (tmp / "driver_map.h").write_text("\n".join(c_code))
        (tmp / "alloc_registry.rs").write_text(ledger)
        (tmp / "host.rs").write_text(
            "mod alloc_registry;\n" + RUST_HOST + rust_storage.group() + "\n" + "\n".join(rust_abi)
        )
        archive = tmp / "libledger.a"
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=c11", "-Werror", "-I", str(tmp),
             "-c", str(HERE / "x78_page_map_ledger.c"), "-o", str(tmp / "map.o")],
            timeout=30, check=True,
        )
        subprocess.run(
            [os.environ.get("RUSTC", "rustc"), "--edition=2024",
             "-o", str(archive), str(tmp / "host.rs"), "--crate-type=staticlib", "-Awarnings"],
            timeout=45, check=True,
        )
        command = [os.environ.get("CC", "cc"), str(tmp / "map.o"), str(archive),
                   "-o", str(tmp / "run")]
        if sys.platform.startswith("linux"):
            command += ["-ldl", "-lpthread", "-lm"]
        subprocess.run(command, timeout=30, check=True)
        args = []
        if mutation and mutation[0] == "double-reserved":
            prove_old_fixture_misses_double_refund(tmp, c_source, ledger)
            args.append("owner-frees-in-map")
        return subprocess.run([tmp / "run", *args], capture_output=True, text=True, timeout=10)


class TestPageMapLedger(unittest.TestCase):
    def test_ledger(self):
        result = compile_and_run(ROOT)
        print(result.stdout.strip())
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    if "--mutate" in sys.argv:
        for mutation in MUTATIONS:
            result = compile_and_run(ROOT, mutation)
            if result.returncode != 1 or "ledger:" not in result.stderr:
                raise AssertionError((mutation[0], result))
            print(f"caught {mutation[0]} ({result.stderr.strip()})", flush=True)
    else:
        unittest.main()
