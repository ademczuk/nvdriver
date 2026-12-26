"""The time line of a connector look: one line per 100, at most three slow ones between."""

from pathlib import Path
import subprocess
import tempfile
import unittest


SOURCE = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
MOCK = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define NSEC_PER_MSEC 1000000L
#define NV0073_DP_GET_CAPS_SIZE_620 64
#define READ_ONCE(x) (x)
#define cmpxchg(p, o, n) __sync_val_compare_and_swap(p, o, n)
#define smp_store_release(p, v) (*(p) = (v))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
typedef struct { int counter; } atomic_t;
#define atomic_read(v) ((v)->counter)
struct task_struct { int unused; };
static struct task_struct first_task, other_task, *current = &first_task;
static u64 now, sum_us;
static u32 slow_lines, sum_lines, sum_looks;
static u64 ktime_get_ns(void) { return now; }
static u64 div_u64(u64 n, u32 d) { return n / d; }
static void note(const char *fmt, u32 what, u64 us) {
    if (strstr(fmt, "slow look")) {
        assert(what == 0x100U);
        slow_lines++;
    } else {
        sum_lines++;
        sum_looks = what;
        sum_us = us;
    }
}
static u32 omitted_lines;
static void omission(const char *fmt, u32 dpy, const char *names) {
    assert(strstr(fmt, "fast_link=0") && dpy == 0x100U);
    assert(!strcmp(names, " 3440x1440@962280kHz"));
    omitted_lines++;
}
#define pr_info(fmt, what, value, ...) _Generic((value), char *: omission, default: note)(fmt, what, value)
'''
CASES = r'''
static void look(struct nv_rs_kms_device *dev, u64 ms) {
    u64 start;

    kms_look_begin(dev, 0x100U);
    start = kms_look_clock(dev);
    assert(start != 0ULL);
    now += ms * NSEC_PER_MSEC;
    kms_look_add(dev, KMS_LOOK_QUERY, start);
    kms_look_end(dev);
    assert(!dev->look.task);
}
int main(void) {
    struct nv_rs_kms_device dev;
    u32 i;

    memset(&dev, 0, sizeof(dev));
    now = 1;
    for (i = 0; i < 99; i++)
        look(&dev, 20);
    assert(!slow_lines && !sum_lines);
    look(&dev, 20);
    assert(!slow_lines && sum_lines == 1 && sum_looks == 100 && sum_us == 2000000);
    for (i = 0; i < 100; i++)
        look(&dev, 60);
    assert(slow_lines == 3 && sum_lines == 2 && sum_us == 6000000);
    for (i = 0; i < 100; i++)
        look(&dev, 60);
    assert(slow_lines == 6 && sum_lines == 3 && sum_us == 6000000);

    /* Outside a look, and for another task during one, nothing is counted. */
    assert(kms_look_clock(&dev) == 0ULL);
    kms_look_begin(&dev, 0x100U);
    current = &other_task;
    assert(kms_look_clock(&dev) == 0ULL);
    kms_look_begin(&dev, 0x200U);
    kms_look_end(&dev);
    assert(dev.look.task == &first_task && dev.look.dpy_id == 0x100U && dev.look.looks == 0);
    current = &first_task;
    kms_look_end(&dev);
    assert(!dev.look.task && dev.look.looks == 1);
    kms_look_end(&dev);
    assert(dev.look.looks == 1);
    kms_look_begin(&dev, 0x100U);
    strcpy(dev.look.omitted, " 3440x1440@962280kHz");
    dev.look.omitted_len = strlen(dev.look.omitted);
    kms_look_end(&dev);
    look(&dev, 1);
    assert(omitted_lines == 1);
    kms_look_begin(NULL, 1U);
    kms_look_end(NULL);
    return 0;
}
'''


def block(source, start, end):
    first = source.index(start)
    return source[first:source.index(end, first) + len(end)]


class ConnectorLookTests(unittest.TestCase):
    def test_lines_are_rare_and_belong_to_one_task(self):
        source = SOURCE.read_text()
        defines = [line for line in source.splitlines() if line.startswith("#define KMS_LOOK")]
        parts = [block(source, "enum kms_look_step {", "\n};"),
                 *defines,
                 block(source, "struct kms_look {", "\n};"),
                 "struct nv_rs_kms_device { struct kms_look look; atomic_t hotplug_seq; };",
                 block(source, "static u64 kms_look_clock(", "\n}"),
                 block(source, "static void kms_look_add(", "\n}"),
                 block(source, "static void kms_look_begin(", "\n}"),
                 block(source, "static u64 kms_look_us(", "\n}"),
                 block(source, "static void kms_look_end(", "\n}")]
        with tempfile.TemporaryDirectory() as tmp:
            probe = Path(tmp) / "probe"
            subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-x", "c", "-", "-o", probe],
                           input="\n".join((MOCK, *parts, CASES)), text=True, check=True)
            subprocess.run([probe], cwd=tmp, check=True)


if __name__ == "__main__":
    unittest.main()
