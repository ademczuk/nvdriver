"""Compile the real R580 ALLOC_DEVICE reply writes against a bounded buffer."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("W4_ROOT", Path(__file__).resolve().parents[2]))
SOURCE = ROOT / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"


def probe(s):
    fn = s.split("static long nv_rs_modeset_alloc_device(", 1)[1]
    writes = fn[fn.index("memcpy(zeros, &head,"):].split("if (copy_to_user", 1)[0]
    helper = re.search(r"^static u32 nv_rs_surface_alignment\(.*?^\}", s, re.M | re.S)
    init = re.search(r"^\s*alignment = nv_rs_surface_alignment\(kms_dev\);", fn, re.M)
    code = r"""
#include <stdio.h>
#include <string.h>
#include <stdint.h>
typedef uint32_t u32;
#define NV_RS_KMS_ABI_FLAG_GMC 1
struct nv_rs_kms_device { struct {u32 boot0, rm_abi_flags;} caps; };
static int on;
static _Bool nv_rs_stock_surface_replies(void) { return on; }
""" + (helper[0] if helper else "") + r"""
int main(void) {
    u32 chips[]={0x1b2000a1,0x1b3000a1,0x1b5000a1,0x176000a1,0x1b2001a1,0};
    size_t sizes[]={52,63,64,887,888,889};
    for (on=0;on<2;on++) for (int i=0;i<6;i++) for (int g=0;g<2;g++) for (int j=0;j<6;j++) {
        struct nv_rs_kms_device d={{chips[i],g}}, *kms_dev=i==5?NULL:&d;
        size_t reply_len=sizes[j];
        unsigned char zeros[905], expected[905], head[52];
        memset(head,7,sizeof(head)); memset(zeros,0xa5,sizeof(zeros));
        memset(zeros,0,reply_len); memcpy(expected,zeros,sizeof(expected));
        memcpy(expected,head,sizeof(head));
        if (on && i<2 && !g && reply_len==888) {
            expected[61]=0x10;
            expected[64]=0xc0; expected[65]=0xff; expected[66]=7;
            expected[68]=0xff; expected[69]=0x7f;
            expected[72]=0xff; expected[73]=0x7f;
        }
        u32 alignment=0;
""" + (init[0] if init else "") + writes + r"""
        if(memcmp(expected,zeros,sizeof(zeros))) {
            fprintf(stderr,"FAIL chip %x gmc %d len %zu\n",chips[i],g,reply_len);
            return 1;
        }
    }
    puts("PASS 144 switch, chip, ABI and length combinations");
}
"""
    with tempfile.TemporaryDirectory() as d:
        exe = Path(d) / "align"
        subprocess.run(["cc", "-std=c11", "-x", "c", "-", "-o", exe],
                       input=code, text=True, check=True, timeout=30)
        return subprocess.run([exe], capture_output=True, text=True, timeout=10)


class Alignment(unittest.TestCase):
    def test_switch_is_off_and_can_be_changed(self):
        s = (ROOT / "kernel-open/nvidia/gpu_owner.c").read_text()
        self.assertRegex(s, r"(?m)^static bool stock_surface_replies;$")
        self.assertIn("module_param(stock_surface_replies, bool, 0644);", s)

    def test_alignment(self):
        r = probe(SOURCE.read_text())
        self.assertEqual(r.returncode, 0, r.stderr)
        print(r.stdout.strip())


if __name__ == "__main__":
    unittest.main()
