"""A full mapper queue is normal: it must not use up the log budget of real refusals."""
from pathlib import Path
import subprocess
import tempfile
import unittest


class MapperFullLog(unittest.TestCase):
    def test_full_queue_has_its_own_line_and_budget(self):
        src = (Path(__file__).resolve().parents[2] /
               "kernel-open/nvidia/rmapi_node.c").read_text()
        start = src.index("} else if (request.command == 0x2a && request.size >= 0x20)",
                          src.index("nv_rs_trace_layout_rm(request.command"))
        end = src.index("} else if (request.command == 0x4e", start)
        code = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
#define HZ 1000
#define RATELIMIT_MSG_ON_RELEASE 1
struct ratelimit_state { int interval, burst, flags, used, missed; };
#define RATELIMIT_STATE_INIT_FLAGS(name, i, b, f) { (i), (b), (f), 0, 0 }
static struct ratelimit_state *seen;
static int __ratelimit(struct ratelimit_state *l) {
    seen = l;
    if (l->used++ < l->burst)
        return 1;
    ++l->missed;
    return 0;
}
static int ratelimit_state_reset_miss(struct ratelimit_state *l) {
    int missed = l->missed;
    l->missed = 0;
    return missed;
}
static char line[200];
static unsigned refusals, full;
#define pr_info_ratelimited(...) (++refusals)
#define pr_info(...) (++full, snprintf(line, sizeof(line), __VA_ARGS__))
static void run(u32 cmd, u32 status) {
    u32 words[8] = { [2] = cmd, [7] = status };
    unsigned char *top = (unsigned char *)words;
    struct { u32 command, size; } request = { 0x2a, sizeof(words) };
    if (0) {
""" + src[start:end] + r"""
    }
}
int main(void) {
    for (int i = 0; i < 1000; ++i)
        run(0x00fe0101, 0x55);
    assert(full == 1 && refusals == 0 && strstr(line, " more=0\n"));
    /* one line a minute, and no "callbacks suppressed" from the kernel */
    assert(seen->interval == 60 * HZ && seen->burst == 1 && seen->flags == RATELIMIT_MSG_ON_RELEASE);
    seen->used = 0;
    run(0x00fe0101, 0x55);
    assert(full == 2 && strstr(line, " more=999\n"));
    run(0x00fe0101, 0x51);
    run(0x00fe0101, 0x1f);
    run(0x00fe0102, 0x55);
    run(0x00730123, 0x55);
    assert(refusals == 4);
    run(0x00fe0101, 0);
    run(0x90960101, 0x80);
    run(0x2080182a, 0x56);
    assert(full == 2 && refusals == 4);
    run(0x90960101, 0x51);
    assert(refusals == 5);
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "mapper_full"
            subprocess.run(["cc", "-std=c11", "-x", "c", "-", "-o", exe],
                           input=code, text=True, check=True, timeout=15)
            subprocess.run([exe], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
