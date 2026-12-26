"""Compile the RM cache decisions, mmap switch and pin scan with x86 PAT on."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

SOURCE = Path(__file__).resolve().parents[2] / "kernel-open/nvidia/rmapi_node.c"

FIXTURE = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
typedef unsigned pgprot_t;
struct nv_rs_rmapi_alloc {
    u32 cache;
    bool kernel_uc, kernel_wc, user_pinned;
    struct nv_rs_rmapi_alloc **sources;
    u64 source_count;
};
struct vm_area_struct {
    unsigned long vm_start, vm_end;
    int *vm_ops;
    void *vm_private_data;
    pgprot_t vm_page_prot;
};
struct mm_struct { struct vm_area_struct area; };
static int nv_rs_rmapi_vm_operations;
#define find_vma(mm, p) ((p) < (mm)->area.vm_end ? &(mm)->area : NULL)
#define kvcalloc(n, size, flags) calloc(n, size)
#define NV_RS_PINNED_SOURCES_MAX 2
#define NV_RS_STATUS_NO_MEMORY 1
#define NV_RS_STATUS_INSUFFICIENT_RESOURCES 2
/* One whole VMA. Source retention and byte intersection live in Rust. */
#define nv_rs_pinned_area_bytes(start, end, a, b) ((end) - (start))
#define nv_rs_pinned_sources_add(seen, n, set, count, ...) ((void)(n), ++*(count) == 1)
#define CONFIG_X86 1
#define pat_enabled() true
#define nv_rs_sysmem_make_wc(pages, n) (direct = 2, 0)
#define nv_rs_sysmem_make_uncached(pages, n) (direct = 1, 0)
#define PAGE_KERNEL 0
#define PAGE_KERNEL_NOCACHE 3 /* strict UC, distinct from UC- */
#define pgprot_writecombine(p) 2
#define pgprot_noncached(p) 1
"""

CHECK = r"""
static int check(struct nv_rs_rmapi_alloc *alloc, u32 expected)
{
    struct mm_struct mm = { {0, 4096, &nv_rs_rmapi_vm_operations, alloc, PAGE_KERNEL} };
    struct vm_area_struct *vma = &mm.area;
    u64 uc, wc, count;
    void **set;
    @MMAP@
    u32 status = nv_rs_rmapi_pin_scan(&mm, 0, 4096, &uc, &wc, &set, &count);
    free(set);
    pgprot_t kernel = nv_rs_rmapi_kernel_prot(alloc);
    if (status || count != 1 || kernel != expected || vma->vm_page_prot != expected ||
        uc != (expected == 1 ? 4096 : 0) || wc != (expected == 2 ? 4096 : 0)) {
        fprintf(stderr, "request=%u pin=%d expected=%u kernel=%u mmap=%u scan(UC,WC)=(%llu,%llu)\n",
                alloc->cache, alloc->user_pinned, expected, kernel, vma->vm_page_prot,
                (unsigned long long)uc, (unsigned long long)wc);
        return 1;
    }
    return 0;
}

int main(void)
{
    u32 cache = 2;
    bool want_wc;
    struct nv_rs_rmapi_alloc owner = {0}, *alloc = &owner;
    @PROBE@
    /* Successful PAT change on the fresh pages. */
    @REQUEST@
    int direct, pat_rc;
    @CHANGE@
    if (pat_rc || direct != EXPECTED)
        return 2;
    @ATTRIBUTES@
    int failed = check(alloc, EXPECTED);
    owner.kernel_uc = owner.kernel_wc = false; /* WB restored after a failed change */
    failed |= check(alloc, 0);
    owner.kernel_uc = true;
    owner.cache = 1;
    failed |= check(alloc, 1);
    /* A pin's cache value is the type proven over its entire range. */
    for (cache = 0; cache <= 2; cache++) {
        struct nv_rs_rmapi_alloc pin = {0};
        alloc = &pin;
        @PIN@
        failed |= check(alloc, cache);
    }
    return failed;
}
"""


def harness():
    src = SOURCE.read_text()

    def function(name):
        return re.search(rf"^static [^;{{]*?\b{name}\([^;{{]*\)\n\{{.*?^\}}",
                         src, re.M | re.S).group()

    alloc = src[src.index("static u32 nv_rs_rmapi_prepare_pages("):]
    check = CHECK.replace("@PROBE@", re.search(r"want_wc = [^;]+;", alloc).group())
    check = check.replace("@REQUEST@", re.search(r"alloc->cache = [^;]+;", alloc).group())
    check = check.replace("@CHANGE@", re.search(r"pat_rc = want_wc[^;]+;", alloc).group())
    check = check.replace("@ATTRIBUTES@", re.search(
        r"if \(pat_rc == 0\) \{([^{}]*)\}", alloc).group(1))
    check = check.replace("@PIN@", re.search(
        r"alloc->cache = cache;[^{}]*?alloc->user_pinned = true;", src).group())
    check = check.replace("@MMAP@", re.search(
        r"switch \(nv_rs_rmapi_user_cache\(alloc\)\) \{.*?\n    \}", src, re.S).group())
    functions = [function("nv_rs_" + name) for name in (
        "pat_wc_supported", "rmapi_kernel_is_wc", "rmapi_user_cache", "rmapi_kernel_prot",
        "rmapi_area_alloc", "rmapi_pin_scan")]
    return "\n".join([FIXTURE, *sorted(functions, key=src.index), check])


class PatCache(unittest.TestCase):
    def run_probe(self, supported):
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / "cache"
            flags = ["-DNV_RS_HAVE_PAT_WC_POOL", "-DEXPECTED=2"] if supported else ["-DEXPECTED=1"]
            cc = [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                  *flags, "-x", "c", "-"]
            code = harness()
            subprocess.run(cc + ["-fsyntax-only"], input=code, text=True, check=True, timeout=15)
            subprocess.run(cc + ["-o", binary], input=code, text=True, check=True, timeout=15)
            result = subprocess.run([binary], text=True, capture_output=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_pat_on_probe_off(self):
        self.run_probe(False)

    def test_pat_on_probe_on(self):
        self.run_probe(True)


if __name__ == "__main__":
    unittest.main()
