"""Compile the trace helpers from the three modules. No user or kernel pointers."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("W4_ROOT", Path(__file__).resolve().parents[2]))
FILES = ["nvidia/rmapi_node.c", "nvidia-drm/nvidia_rs_drm.c",
         "nvidia-modeset/nvidia_rs_modeset.c", "nvidia-modeset/nv_rs_kms_abi.h"]


def source():
    return "\n".join((ROOT / "kernel-open" / f).read_text() for f in FILES)


HEADER = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define S64_MAX INT64_MAX
#define U32_MAX UINT32_MAX
#define READ_ONCE(v) (v)
#define CHECK(c) do { if(!(c)) {fprintf(stderr,"FAIL %s\n",#c);return 1;} } while(0)
struct nv_rs_kms_memory { u64 size; u8 block_linear,compressible; };
enum { NV_RS_GEM_NVKMS,NV_RS_GEM_DMABUF };
struct nv_rs_gem_object { struct {u64 size;} base; int kind; };
struct nv_rs_drm_fb { bool has_modifier; struct nv_rs_gem_object *nv_gem; };
static char line[256];
static int calls, budget;
#define pr_info_ratelimited(...) do {calls++; if(budget>0){budget--;snprintf(line,sizeof(line),__VA_ARGS__);}} while(0)
#define HAS(x) (strstr(line,x)!=NULL)
#define W(buf,off,v) do {u32 word=(v);memcpy((buf)+(off),&word,4);} while(0)
"""
CASES = r"""
int main(void) {
    u8 top[184]={0},p[128]={0},n[32]={0};
    struct nv_rs_kms_memory mem={8192,1,1};
    struct nv_rs_gem_object obj={{16384},NV_RS_GEM_DMABUF};
    struct nv_rs_drm_fb fb={true,&obj};
    u64 mod=0x0300000000006014ULL;
    budget=1;
    W(top,12,0x40); W(p,32,8); W(p,64,16); W(p,68,1); W(p,24,2<<16);
    nv_rs_trace_layout_rm(0x2b,top,48,p,128,NULL,0);
    nv_rs_trace_layout_fb(&fb,mod); nv_rs_trace_layout_gem(&mem); nv_rs_trace_layout_import(&mem,NULL);
    nv_rs_trace_layout_register(0,5,8192);
    CHECK(!calls && !line[0]);
    trace_surface_layout=true;
    nv_rs_trace_layout_rm(0x2b,top,48,p,128,NULL,0);
    CHECK(calls==1 && !strcmp(line,"nvidia_rs: surface q=0x2b/0x40 kind=8 block_h_log2=-1 block_depth=-1 size=4294967312 imported=0 layout=2\n"));
    nv_rs_trace_layout_fb(&fb,mod); CHECK(calls==2 && HAS("q=0x2b"));
    budget=100;
    nv_rs_trace_layout_fb(&fb,mod);
    CHECK(HAS("q=ADDFB2 kind=6 block_h_log2=4 block_depth=-1 size=16384 imported=1"));
    obj.kind=NV_RS_GEM_NVKMS;fb.has_modifier=false;
    nv_rs_trace_layout_fb(&fb,mod);CHECK(HAS("kind=-1 block_h_log2=-1") && HAS("imported=-1"));
    nv_rs_trace_layout_gem(&mem); CHECK(HAS("q=GEM_ALLOC") && HAS("imported=0"));
    nv_rs_trace_layout_import(&mem,NULL); CHECK(HAS("q=GEM_IMPORT") && HAS("size=8192 imported=1"));
    nv_rs_trace_layout_register(0,5,4096); CHECK(HAS("block_h_log2=5 block_depth=-1 size=4096 imported=-1"));
    nv_rs_trace_layout_register(1,5,4096); CHECK(HAS("block_h_log2=-1"));
    nv_rs_trace_layout_register(0,999,4096); CHECK(HAS("block_h_log2=-1"));
    for (int i=0;i<3;i++) {
        u32 func=(u32[]){2,6,14}[i];
        memset(top,0,sizeof(top)); W(top,8,func);
        W(top,func==6?0x48:0x3c,6);W(top,func==14?0x50:0x58,32768);
        W(top,func==6?0x40:0x38,0x20004);
        int before=calls;
        nv_rs_trace_layout_rm(0x4a,top,sizeof(top),NULL,0,NULL,0);
        CHECK(calls==before+1 && HAS("q=0x4a/") && HAS("kind=6 ") && HAS("size=32768 imported=0 layout=2"));
    }
    memset(top,0,sizeof(top)); W(top,8,0x410110); W(p,0,4);
    W(n,0,8);W(n,4,0x20000);W(n,8,1);W(n,12,2);
    W(n,16,3);W(n,20,1);W(n,24,2);W(n,28,4096);
    nv_rs_trace_layout_rm(0x2a,top,32,p,16,n,32);
    CHECK(HAS("q=0x410110 kind=-1") && HAS("size=4294971392 imported=-1 layout=2 compressed=1"));
    W(p,0,1);nv_rs_trace_layout_rm(0x2a,top,32,p,16,n,8);
    CHECK(HAS("size=-1 imported=-1 layout=2 compressed=-1"));
    int before=calls;
    nv_rs_trace_layout_rm(0x2a,top,32,p,16,n,7);
    W(p,0,65);nv_rs_trace_layout_rm(0x2a,top,32,p,16,n,520);
    W(top,28,1); W(p,0,1);nv_rs_trace_layout_rm(0x2a,top,32,p,16,n,8);
    W(top,12,0x40); nv_rs_trace_layout_rm(0x2b,top,32,p,128,NULL,0);
    W(top,40,1);nv_rs_trace_layout_rm(0x2b,top,48,p,128,NULL,0);
    W(top,40,0);nv_rs_trace_layout_rm(0x2b,top,48,p,127,NULL,0);
    W(top,12,0xdead);nv_rs_trace_layout_rm(0x2b,top,48,p,128,NULL,0);
    W(top,20,1); W(top,8,2);nv_rs_trace_layout_rm(0x4a,top,184,NULL,0,NULL,0);
    nv_rs_trace_layout_rm(0x4a,top,8,NULL,0,NULL,0);
    CHECK(calls==before);
    trace_surface_layout=false;nv_rs_trace_layout_fb(&fb,mod);CHECK(calls==before);
    puts("PASS toggle, limiter stub, alloc, heap, control, GEM, register, FB, bounds and errors");
}
"""


def probe(src):
    decl = "static bool trace_surface_layout;"
    assert decl in src, "missing default-off trace"
    assert "module_param(trace_surface_layout, bool, 0644);" in src
    assert "EXPORT_SYMBOL(nv_rs_surface_layout_enabled);" in src
    assert "memcpy(&log2_gobs, buf + 136, sizeof(log2_gobs));" in src
    assert "nv_rs_trace_layout_register(layout, log2_gobs, plane0_size);" in src
    assert "nv_rs_trace_layout_rm(request.command, top, request.size," in src
    assert "nv_rs_trace_layout_fb(nv_fb," in src
    assert "nv_rs_trace_layout_gem(nv_gem->kms_mem);" in src
    assert "nv_rs_trace_layout_import(nv_gem->kms_mem, by_fd ? raw : NULL);" in src
    parts = [HEADER, decl]
    for name in ("surface_layout_enabled", "layout_u32", "trace_layout_rm",
                 "trace_layout_fb", "trace_layout_gem", "trace_layout_import", "trace_layout_register"):
        fn = re.search(r"^(?:static )?\w+ nv_rs_" + name + r"\([^;]*?\n\{.*?^\}", src, re.M | re.S)
        assert fn, name
        assert "%p" not in fn[0]
        parts.append(fn[0])
    with tempfile.TemporaryDirectory() as d:
        exe = Path(d) / "trace"
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-x", "c", "-", "-o", exe],
                       input="\n".join(parts + [CASES]), text=True, check=True, timeout=30)
        return subprocess.run([exe], capture_output=True, text=True, timeout=10)


class Trace(unittest.TestCase):
    def test_surface(self):
        r = probe(source())
        self.assertEqual(r.returncode, 0, r.stderr)
        print(r.stdout.strip())


if __name__ == "__main__":
    unittest.main()
