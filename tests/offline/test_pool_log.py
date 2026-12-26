"""Compile the runtime refusal block with a capture sink."""
from pathlib import Path
import subprocess
import tempfile
import unittest


class PoolLog(unittest.TestCase):
    def test_refusals(self):
        src = (Path(__file__).resolve().parents[2] / "kernel-open/nvidia/rmapi_node.c").read_text()
        start = src.index("if (nv_rs_runtime_engines() && result == 0) {", src.index("nv_rs_trace_layout_rm(request.command"))
        block = src[start:src.index("for (index = 0; index < write_count", start)]
        code = r"""
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
typedef uint32_t u32;
typedef unsigned long long u64;
struct { u32 command, size; } request;
static char logbuf[512];
static struct task { char comm[16]; } task = {"worker"};
#define current (&task)
/* the process, not the thread: one program can ask from many threads */
#define task_tgid_nr(t) 42
#define task_pid_nr(t) 43
#define nv_rs_runtime_engines() 1
#define pr_info_ratelimited(...) snprintf(logbuf, sizeof(logbuf), __VA_ARGS__)
/* the full mapper queue has a limit of its own: test_mapper_full_log.py */
#define HZ 1000
#define RATELIMIT_MSG_ON_RELEASE 1
struct ratelimit_state { int unused; };
#define RATELIMIT_STATE_INIT_FLAGS(name, interval, burst, flags) { 0 }
#define __ratelimit(limit) ((void)(limit), 1)
#define ratelimit_state_reset_miss(limit) 0
#define pr_info pr_info_ratelimited
static void run(unsigned char *top, int result) {
    logbuf[0] = 0;
""" + block + r"""
}
int main(void) {
    u32 t[46] = {0};
    unsigned char *p = (unsigned char *)t;
    request.command = 0x4a;
    request.size = sizeof(t);
    t[13] = 0x4000;
    for (int i = 0; i < 3; i++) {
        t[2] = (unsigned[]){2,6,14}[i];
        t[20] = 11;
        t[22] = 22;
        t[23] = 1;
        t[5] = 0;
        run(p, 0);
        assert(!*logbuf);
        t[5] = 0x51;
        run(p, 0);
        assert(strstr(logbuf, "status=0x51") && strstr(logbuf, "flags=0x4000"));
        assert(strstr(logbuf, i == 2 ? "bytes=11 " : "bytes=4294967318 "));
    }
    /* tiled without a size: height times pitch, more than 32 bits, and no negative pitch */
    t[2] = 6;
    t[22] = t[23] = 0;
    t[14] = 0x10000;
    t[15] = 0x20000;
    run(p, 0);
    assert(strstr(logbuf, "bytes=8589934592 "));
    t[15] = 0x80000000u;
    run(p, 0);
    assert(strstr(logbuf, "bytes=0 "));
    /* giving back and asking questions are no requests for memory */
    for (int i = 0; i < 4; i++) {
        t[2] = (unsigned[]){3,5,20,27}[i];
        run(p, 0);
        assert(!*logbuf);
    }
    t[2] = 2;
    request.size--;
    run(p, 0);
    assert(!*logbuf);
    request.command = 0x2b;
    request.size = 32;
    t[3] = 0x83de;
    t[7] = 0x19;
    run(p, 0);
    assert(!*logbuf);
    t[3]++;
    run(p, 0);
    assert(strstr(logbuf, "pid=42 comm=worker"));
    t[3]--;
    request.size = 48;
    t[10] = 0x51;
    run(p, 0);
    assert(strstr(logbuf, "status=0x51"));
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "check"
            subprocess.run(["clang", "-x", "c", "-", "-o", exe], input=code, text=True, check=True)
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
