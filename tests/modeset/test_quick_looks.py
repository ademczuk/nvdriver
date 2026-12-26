"""Use the existing host Window emulator, supplying raster words and sleep ranges."""
import unittest
import subprocess
import tempfile
from pathlib import Path
import runpy
import types

probe = types.SimpleNamespace(**runpy.run_path(str(Path(__file__).with_name("test_latch_probe.py"))))

HOOKS = r"""
static unsigned short_count, minimum, maximum, samples, stop_at;
static u32 word;
static u32 next_line(void) {
    CHECK(gpu.commit_lock);
    return samples++ < stop_at ? word : 0xbadf0100;
}
static void nap(unsigned low, unsigned high) {
    CHECK(!gpu.commit_lock);
    if (low==20) {
        CHECK(high==40 && short_count==samples-1);
        short_count++;
    }
    minimum+=low;
    maximum+=high;
    now+=low*1000;
}
#undef usleep_range
#define usleep_range(a,b) nap(a,b)
"""
CASES = r"""
static void timeout_case(unsigned expected) {
    short_count=minimum=maximum=samples=0;
    never=true;
    flip(0,60,1000,1,0);
    CHECK(short_count==expected && samples<=4);
    CHECK(minimum==100000 && maximum==200000);
}
int main(void) {
    gpu.disp_bar0=bar;
    gpu.disp_fe=fe;
    now=1000000000;
    word=120;
    stop_at=4;
    gpu.caps.core_channel_class=0xca7d;
    gpu.caps.window_channel_class=0xca7e;
    timeout_case(0);
    CHECK(!samples);
    minimum=0;
    never=false;
    flip(0,60,1000,1,0);
    CHECK(!samples && !minimum);
    quick_looks=true;
    flip(0,60,1000,1,0);
    CHECK(!samples && !minimum);
    flip(0,60,1000,-980,0);
    CHECK(samples==1 && minimum==20 && short_count==1);
    for (stop_at=0;stop_at<=4;stop_at++) timeout_case(stop_at);
    word=40; timeout_case(0); /* top is 41 */
    word=41; timeout_case(4);
    word=1080; timeout_case(0);
    word=~0U; timeout_case(0);
    word=0; timeout_case(0);
    word=0xbadf0080; timeout_case(0);
    word=120;
    gpu.caps.core_channel_class=0xc97d;
    timeout_case(0);
    gpu.caps.window_channel_class=0xc97e;
    timeout_case(4);
    gpu.disp_fe=NULL; timeout_case(0);
    gpu.disp_fe=fe;
    gpu.commit_lock=1;
    struct nv_rs_kms_mode_timings *m=&gpu.heads[0].hw_mode;
    m->pixel_clock_khz=220000; /* 10 us/line */
    stop_at=100;
    word=1069; CHECK(!kms_quick_room(&gpu,0)); /* 10 lines minus drift */
    word=1068; CHECK(kms_quick_room(&gpu,0));
    m->flags=DRM_MODE_FLAG_INTERLACE; CHECK(!kms_quick_room(&gpu,0));
    m->flags=DRM_MODE_FLAG_DBLSCAN; CHECK(!kms_quick_room(&gpu,0));
    m->flags=0; m->pixel_clock_khz=0; CHECK(!kms_quick_room(&gpu,0));
    m->pixel_clock_khz=220000;
    m->vsync_start=0; CHECK(!kms_quick_room(&gpu,0));
    m->vsync_start=m->vtotal; CHECK(!kms_quick_room(&gpu,0));
    puts("raster borders, dead reads, timing and timeout passed");
}
"""


def test_quick():
    source = probe.M.read_text()
    program = probe.program(source)
    program = program[:program.index("static void start(void)")]
    begin = program.index("static u32 raster(void)")
    end = program.index("static u32 readl(", begin)
    program = (program[:begin] + HOOKS + "static u32 raster(void) { return next_line(); }\n"
               + program[end:])
    # Base enforces 200 us GET spacing. Check the split budget instead.
    program = "\n".join(line for line in program.splitlines() if "CHECK(now==last_get" not in line)
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "quick"
        subprocess.run(["cc", "-std=gnu11", "-x", "c", "-", "-o", str(exe)],
                       input=program + CASES, text=True, check=True)
        subprocess.run([exe], check=True)


class Replay(unittest.TestCase):
    def test_driver(self):
        test_quick()


if __name__ == "__main__":
    unittest.main()
