"""Exercise the GEM import pin guard on both sides of Linux 6.5."""
from pathlib import Path
import subprocess
import tempfile
import unittest

SOURCE = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-drm/nvidia_rs_drm.c"

PROBE = r"""
#include <assert.h>
#include <stddef.h>
#include <errno.h>
#define CONFIG_X86 1
#define _PAGE_CACHE_MASK 0x98
#define pgprot_val(x) (x)
#define PAGE_SHIFT 12
#define FOLL_WRITE 1
#define FOLL_LONGTERM 2
struct mm_struct { int held; };
struct page { int dummy; };
struct vm_area_struct { unsigned long vm_start, vm_end, vm_page_prot; };
static struct vm_area_struct map[] = {{4096, 8192, 7}, {8192, 12288, 7}};
static struct mm_struct mm;
static int pins;
static void mmap_read_lock(struct mm_struct *m) { assert(!m->held); m->held = 1; }
static void mmap_read_unlock(struct mm_struct *m) { assert(m->held); m->held = 0; }
static struct vm_area_struct *find_vma(struct mm_struct *m, unsigned long a)
{
    assert(m->held);
    for (int i = 0; i < 2; i++)
        if (map[i].vm_end > a) return &map[i];
    return NULL;
}
static long pin_user_pages(unsigned long a, unsigned long n, int flags, struct page **out
#ifdef NV_RS_PIN_USER_PAGES_HAS_VMAS
                           , void *vmas
#endif
)
{
    assert(mm.held && a == 4096 && flags == 3 && out);
    pins++;
    return n;
}
@BODY@
int main(void)
{
    struct page *p[2];
    assert(nv_rs_pin_gem_user_pages(&mm, 4096, 2, p) == 2);
    for (unsigned bit = 8; bit <= 128; bit <<= 1) {
        if (!(bit & _PAGE_CACHE_MASK)) continue;
        map[1].vm_page_prot = bit | 7;
        assert(nv_rs_pin_gem_user_pages(&mm, 4096, 2, p) == -EOPNOTSUPP);
        assert(nv_rs_pin_gem_user_pages(&mm, 4096, 1, p) == 1);
    }
    assert(!mm.held && pins == 4);
}
"""


class GemPinType(unittest.TestCase):
    def test_import(self):
        src = SOURCE.read_text()
        start = src.index("static long nv_rs_pin_gem_user_pages(")
        end = src.index("\n}", start) + 2
        self.assertIn("pinned = nv_rs_pin_gem_user_pages(", src[end:])
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "probe"
            for flags in ([], ["-DNV_RS_PIN_USER_PAGES_HAS_VMAS"]):
                subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", *flags,
                                "-x", "c", "-", "-o", str(exe)], check=True,
                               text=True, input=PROBE.replace("@BODY@", src[start:end]))
                subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
