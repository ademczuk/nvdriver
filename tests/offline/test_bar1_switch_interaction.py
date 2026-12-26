"""Check BAR1 read width and the scalar and batched store boundary."""

from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class Bar1Switches(unittest.TestCase):
    def test_reads_and_fences_when_switches_are_independent(self):
        source = (ROOT / "kernel-open/nvidia/pci_adapter.c").read_text()
        self.assertIn("static bool pte_write_runs", source)
        start = source.index("static bool pte_write_runs")
        selector = source[start:source.index("static bool enable_resizable_bar", start)]
        start = source.index("static bool bar1_readq")
        start = source.rindex("#if", 0, start)
        reader = source[start:source.index("static inline void nv_rs_pci_write_pte64", start)]
        writer = source[source.index("int nv_rs_pci_bar1_wc_write64("):
                        source.index("int nv_rs_pci_bar1_wc_write_words(")]
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "switches"
            subprocess.run(
                ["cc", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o", str(exe)],
                input=IO + selector + reader + writer + CASES,
                text=True, check=True,
            )
            subprocess.run([exe], check=True)


IO = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define CONFIG_64BIT 1
#define __iomem
#define module_param(...)
#define MODULE_PARM_DESC(...)
typedef uint32_t u32;
typedef unsigned long long u64;
struct nv_rs_pci { void *bar1_wc; u64 bar1_wc_length; };
static int reads32, reads64, writes, fences;
static bool nv_rs_pci_is_removed(struct nv_rs_pci *p) { return !p->bar1_wc; }
static void nv_rs_pci_context_wc_flush(void) { fences++; }
static void nv_rs_pci_write_pte64(u64 v, void *p) { *(u64 *)p = v; writes++; }
static u32 readl(const void *src)
{
    u32 v;
    memcpy(&v, src, sizeof v);
    reads32++;
    return v;
}
static u64 readq(const void *src)
{
    u64 v;
    memcpy(&v, src, sizeof v);
    reads64++;
    return v;
}
"""

CASES = r"""
int main(void)
{
    u64 words[2] = {0, 0}, value;
    struct nv_rs_pci pci = {words, sizeof words};
    assert(!nv_rs_pci_pte_write_runs());
    assert(!bar1_readq);
    for (unsigned int mode = 0; mode < 4; mode++) {
        pte_write_runs = mode & 1;
        bar1_readq = mode & 2;
        reads32 = reads64 = writes = fences = 0;
        assert(!nv_rs_pci_bar1_wc_write64(&pci, 0, 0x1234567887654321ULL,
                                          !nv_rs_pci_pte_write_runs()));
        assert(fences == !pte_write_runs);
        assert(nv_rs_pci_bar1_wc_write64(&pci, 16, 1, true) == -ERANGE);
        assert(fences == 1 && writes == 1);
        assert(!nv_rs_pci_bar1_wc_read64(&pci, 0, &value));
        assert(value == 0x1234567887654321ULL);
        assert(reads32 == (bar1_readq ? 0 : 2) && reads64 == bar1_readq);
    }
    puts("BAR1: all four read/write switch combinations passed");
    return 0;
}
"""

if __name__ == "__main__":
    unittest.main()
