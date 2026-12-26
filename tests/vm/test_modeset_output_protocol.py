"""Verify the standalone modeset's link selection against mocked OR_GET_INFO replies."""

from pathlib import Path
import subprocess
import tempfile
import unittest

SOURCE = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
MOCK = r'''
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint8_t u8;
enum { NV_RS_KMS_CONN_DP=1, NV_RS_KMS_CONN_HDMI=2, NV_RS_KMS_CONN_EDP=3, NV_RS_KMS_CONN_DVI=4 };
#define NV_KMS_H_DISP_COMMON 1
#define NV0073_CMD_SPECIFIC_OR_GET_INFO 0x0073028bU
#define U32_MAX UINT32_MAX
static void pr_info(const char *fmt, ...) { (void)fmt; }
#define pr_warn pr_info
#define pr_warn_ratelimited pr_warn
typedef int64_t ktime_t;
#define ktime_get() 0
#define ktime_add_ms(start, ms) ((start) + (ms))
#define kms_dp_aux_transfer_until_gsp(dev, dpy, addr, data, len, write, deadline) \
    ((void)(deadline), assert((addr) == 0x600U && *(data) == 1 && (len) == 1 && (write)), true)
#define mutex_lock(p) ((void)0)
#define mutex_unlock(p) ((void)0)
#define kms_set_head_power_gsp(...) 0
struct nv_rs_kms_device { u32 h_client; struct { u32 dpy_id; } dp_wake[4]; };
static bool dp_ok = true;
static u32 protocol, query_rc, dp_calls, hdmi_calls, frl_calls;
static u32 kms_rm_control(u32 client, u32 object, u32 cmd, u8 *p, u32 len) {
    u32 sor_type = 2;
    assert(client && object && cmd == NV0073_CMD_SPECIFIC_OR_GET_INFO && len == 56);
    memcpy(p + 0x0c, &sor_type, 4);
    memcpy(p + 0x10, &protocol, 4);
    return query_rc;
}
static u32 dp_floor, floor_reads;
#define READ_ONCE(x) (++floor_reads, (x))
#define atomic_read(p) 0
#define kms_dp_wake_recheck(...) 0
#define kms_dp_wake_current(...) true
#define kms_train_dp_link_gsp(...) (dp_calls++, dp_ok)
#define kms_enable_hdmi_gsp(...) ((void)hdmi_calls++)
#define kms_train_hdmi_frl_gsp(...) (frl_calls++, true)
'''
CASES = r'''
int main(void) {
    dp_floor = 20;
    for (u32 port = NV_RS_KMS_CONN_DP; port <= NV_RS_KMS_CONN_EDP; port += 2) {
        const u32 wire[] = {1, 2, 5, 8, 9}; /* single/dual TMDS, then DP A and B */
        for (u32 i = 0; i < 5; i++) {
            protocol = wire[i]; dp_calls = hdmi_calls = frl_calls = 0;
            assert(setup_link(port, 148500000));
            assert(dp_calls == (i >= 3) && hdmi_calls == 0 && frl_calls == 0);
        }
    }
    assert(floor_reads == 2);
    const struct { u64 tmds_hz; u32 frl; } hdmi[] = {
        {148500000, 0}, {600000000, 0}, {600000001, 1}, {800000000, 1},
    };
    protocol = 1;
    for (u32 i = 0; i < sizeof(hdmi) / sizeof(hdmi[0]); i++) {
        dp_calls = hdmi_calls = frl_calls = 0;
        assert(setup_link(NV_RS_KMS_CONN_HDMI, hdmi[i].tmds_hz));
        assert(hdmi_calls == 1 && frl_calls == hdmi[i].frl && dp_calls == 0);
    }
    assert(floor_reads == 2);
    assert(setup_link(NV_RS_KMS_CONN_DVI, 148500000) && dp_calls == 0);
    dp_ok = false;
    protocol = 8;
    assert(!setup_link(NV_RS_KMS_CONN_DP, 148500000) && dp_calls == 1);
    protocol = 1;
    assert(setup_link(NV_RS_KMS_CONN_DP, 148500000) && dp_calls == 1);
    dp_ok = true;
    dp_calls = 0;
    query_rc = 1;
    assert(setup_link(NV_RS_KMS_CONN_DP, 148500000) && dp_calls == 1);
    /* A mandatory post-assignment query cannot take the legacy fallback. */
    assert(setup_link_checked(NV_RS_KMS_CONN_DP, 148500000, true) == -EIO);
    assert(dp_calls == 1);
    query_rc = 0;
    protocol = 8;
    assert(setup_link_checked(NV_RS_KMS_CONN_HDMI, 148500000, true) == -EIO);
    assert(setup_link_checked(NV_RS_KMS_CONN_DP, 148500000, true) == 0);
    assert(dp_calls == 2);
    protocol = 1;
    assert(setup_link_checked(NV_RS_KMS_CONN_HDMI, 148500000, true) == 0);
}
'''


class OutputProtocolTests(unittest.TestCase):
    def test_selected_transport_controls_dp_training(self):
        source = SOURCE.read_text()
        def function(prefix):
            start = source.index(prefix)
            return source[start:source.index("\n}", start) + 2]
        defines = "\n".join(line for line in source.splitlines() if line.startswith(("#define NVDISP_SOR_PROTO_", "#define KMS_DP_WAKE_MS")))
        # Mode validation also queries the SOR but does not train a link.
        commit = function("static int kms_hw_commit_head(")
        start = commit.index("sor_proto = kms_query_or_protocol_gsp(")
        end = commit.index("if (!link_ok)", start)
        dispatch = r'''
static int setup_link_checked(u32 port, u64 tmds_hz, bool c9_core) {
    struct nv_rs_kms_device device = {1}, *dev = &device;
    struct { u32 connector_type, dpy_id, sor_index; } params = {port, 4, 3}, *commit = &params;
    u32 sor_proto, or_index = U32_MAX, head = 0, win = 0, sor = 1, fallback_sor = 0;
    struct { u32 floor_bw; } rx = {0};
    bool link_ok = true, dp_trained, native_dp;
    int wake_rc = 0;
    struct { struct { int error; } wake_pause; } storage = {0}, *hs = &storage;
    bool will_flip = true;
    struct { u32 dpy_id, proto; int seq, hpd_seq; } last = {0};
    int wake_hpd_seq __attribute__((unused)) = 0;
''' + commit[start:end] + r'''
    assert(rx.floor_bw == (port == NV_RS_KMS_CONN_DP && native_dp ? dp_floor : 0));
    (void)dp_trained; (void)native_dp; (void)wake_rc; (void)hs;
    return link_ok ? 0 : -EIO;
}
static bool setup_link(u32 port, u64 tmds_hz) {
    return setup_link_checked(port, tmds_hz, false) == 0;
}
'''
        native = function("static bool kms_dp_native_proto(") if "static bool kms_dp_native_proto(" in source else ""
        parts = (MOCK, defines, native, function("static u32 kms_sor_protocol_for_conn("),
                 function("static u32 kms_read_or_gsp("),
                 function("static u32 kms_query_or_protocol_gsp("), dispatch, CASES)
        with tempfile.TemporaryDirectory() as tmp:
            probe = Path(tmp) / "probe"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-x", "c", "-", "-o", probe],
                           input="\n".join(parts), text=True, check=True)
            subprocess.run([probe], cwd=tmp, check=True)
