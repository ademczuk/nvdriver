"""Asking for one display must give the same answer as asking for all of them."""

from pathlib import Path
import subprocess
import tempfile
import unittest


SOURCE = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
ABI = SOURCE.with_name("nv_rs_kms_abi.h")
MOCK = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define U32_MAX 0xffffffffU
#define BIT(n) (1U << (n))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define is_power_of_2(n) ((n) != 0 && ((n) & ((n) - 1)) == 0)
#define msleep(ms) ((void)(ms))
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
#define READ_ONCE(x) (x)
#define kms_look_clock(d) 0ULL
#define kms_look_add(d, step, start) ((void)(start))
#define NV_KMS_H_DISP_COMMON 0x73U
enum { NV0073_CMD_SYSTEM_GET_SUPPORTED = 1, NV0073_CMD_SYSTEM_GET_CONNECT_STATE,
       NV0073_CMD_SPECIFIC_GET_TYPE, NV0073_CMD_SPECIFIC_GET_CONNECTOR };
struct nv0073_get_supported_params { u32 sub_device_instance, display_mask, display_mask_ddc; };
struct nv0073_get_connect_state_params { u32 sub_device_instance, flags, display_mask, retry_time_ms; };
struct nv0073_specific_get_type_params { u32 sub_device_instance, display_id, display_type; };
struct nv0073_connector_entry { u32 index, type, location; };
struct nv0073_specific_get_connector_data_params {
    u32 sub_device_instance, display_id, flags, ddc_partners, count;
    struct nv0073_connector_entry data[4];
    u32 platform;
};
struct nv_rs_kms_connector_info {
    u32 dpy_id, physical_index, sor_index, possible_heads, type;
    u8 display_type, connected, internal;
};
struct nv_rs_kms_device {
    u32 h_client;
    bool rm_disp_ready, has_physical_connectors, connector_probe_ok;
    u32 num_heads;
    struct { u32 max_sors; } caps;
    u32 dsc_teardown_sink_mask, dsc_teardown_fec_ready_mask;
    u32 dsc_disconnected_mask, dsc_pending_power_off_mask;
    u64 dsc_teardown_gen;
    int conn_probe_lock;
};
static int nv_rs_kms_lock;
static u64 *modeset_meanwhile;
static u32 supported, connected, extra, asked_state, calls, state_error, virtual_count;
static u32 connector_error;
static bool no_entry, custom_entry;
static struct nv0073_connector_entry entry;
static u32 kms_virtual_connector_count(const struct nv_rs_kms_device *dev) {
    return dev->has_physical_connectors ? 0U : virtual_count;
}
static u32 kms_rm_control(u32 client, u32 object, u32 cmd, void *params, u32 size) {
    (void)client; (void)object; (void)size;
    calls++;
    switch (cmd) {
    case NV0073_CMD_SYSTEM_GET_SUPPORTED:
        ((struct nv0073_get_supported_params *)params)->display_mask = supported;
        return 0;
    case NV0073_CMD_SYSTEM_GET_CONNECT_STATE: {
        struct nv0073_get_connect_state_params *p = params;
        asked_state = p->display_mask;
        if (modeset_meanwhile)
            ++*modeset_meanwhile;
        p->display_mask = (p->display_mask & connected) | extra;
        return state_error;
    }
    case NV0073_CMD_SPECIFIC_GET_TYPE:
        ((struct nv0073_specific_get_type_params *)params)->display_type = 2;
        return 0;
    default: {
        struct nv0073_specific_get_connector_data_params *p = params;
        p->count = !no_entry;
        p->data[0] = custom_entry ? entry : (struct nv0073_connector_entry) {
            .type = 0x40U + (u32)__builtin_ctz(p->display_id),
            .index = (u32)__builtin_ctz(p->display_id),
        };
        return connector_error;
    }
    }
}
'''
CASES = r'''
/* The answers and the notes are the same, whether the card senses all displays or one. */
static void physical(bool single) {
    struct nv_rs_kms_device dev = { .rm_disp_ready = true, .num_heads = 4, .caps = { 4 } };
    struct nv_rs_kms_connector_info all[16], one;
    u32 n = 0, i, gone, left;

    single_connect_state = single;
    calls = 0;
    supported = 0x3f80U | 0x1U; /* eight displays with a gap, more than four SORs */
    connected = 0x2100U;
    assert(kms_query_connectors(&dev, all, 16, &n) == 0 && n == 8);
    assert(calls == 2 + 2 * 8 && asked_state == supported);
    for (i = 0; i < n; i++) {
        memset(&one, 0xa5, sizeof(one));
        calls = 0;
        assert(kms_query_connector(&dev, all[i].dpy_id, &one) == 0);
        assert(memcmp(&one, &all[i], sizeof(one)) == 0);
        assert(calls == 4 && asked_state == (single ? all[i].dpy_id : supported));
    }
    assert(all[5].sor_index == 1 && dev.has_physical_connectors);

    /* A modeset of one display reads the notes about others, so all that the card
     * answered for are renewed. Asked about one alone, only its own notes change. */
    assert(dev.dsc_disconnected_mask == (supported & ~connected));
    dev.dsc_teardown_sink_mask = dev.dsc_teardown_fec_ready_mask = 0x2300U;
    dev.dsc_pending_power_off_mask = 0x2300U;
    connected = 0x200U; /* 0x2000 and 0x100 pulled, 0x200 plugged in */
    assert(kms_query_connector(&dev, 0x2000U, &one) == 0 && !one.connected);
    gone = single ? supported & ~0x100U : supported & ~connected;
    left = single ? 0x300U : 0x200U;
    assert(dev.dsc_disconnected_mask == gone);
    assert(dev.dsc_teardown_sink_mask == left && dev.dsc_teardown_fec_ready_mask == left);
    assert(dev.dsc_pending_power_off_mask == left);
    assert(kms_query_connector(&dev, 0x200U, &one) == 0 && one.connected);
    assert(dev.dsc_disconnected_mask == (gone & ~0x200U));
    assert(dev.dsc_teardown_sink_mask == left);
    assert(kms_query_connector(&dev, 0x100U, &one) == 0 && !one.connected);
    assert(dev.dsc_disconnected_mask == (supported & ~connected));
    assert(dev.dsc_teardown_sink_mask == 0x200U);
    extra = single ? 0x400U : 0x4000U; /* not asked for: ignored */
    assert(kms_query_connector(&dev, 0x200U, &one) == 0 && one.connected);
    assert(dev.dsc_disconnected_mask == (supported & ~connected));
    extra = 0;

    /* An answer that a modeset overlapped isn't noted. The next look makes up for it,
     * whichever display it is about, unless the card is asked about one alone. */
    connected = 0;
    modeset_meanwhile = &dev.dsc_teardown_gen;
    assert(kms_query_connector(&dev, 0x200U, &one) == 0 && !one.connected);
    assert(dev.dsc_disconnected_mask == (supported & ~0x200U));
    modeset_meanwhile = NULL;
    assert(kms_query_connector(&dev, 0x100U, &one) == 0 && !one.connected);
    assert(dev.dsc_disconnected_mask == (single ? supported & ~0x200U : supported));

    /* A display the card doesn't list, a bad id, a failed state query. */
    calls = 0;
    assert(kms_query_connector(&dev, 0x2U, &one) == -ENOENT);
    assert(calls == 1);
    assert(dev.has_physical_connectors);
    assert(kms_query_connector(&dev, 0x3U, &one) == -EINVAL);
    assert(kms_query_connector(&dev, 0U, &one) == -EINVAL);
    state_error = 0x1fU;
    assert(kms_query_connector(&dev, 0x100U, &one) == -EIO);
    state_error = 0;
}
static void connector_type_answers(void) {
    struct nv_rs_kms_device dev = { .rm_disp_ready = true, .num_heads = 4, .caps = { 4 } };
    struct nv_rs_kms_connector_info one;
    u32 count;

    supported = connected = 0x2000U;
    custom_entry = true;
    entry = (struct nv0073_connector_entry) { .type = NV0073_CONN_TYPE_HDMI_A,
                                            .index = U32_MAX };
    no_entry = true;
    assert(kms_query_connector(&dev, 0x2000U, &one) == 0 && one.connected);
    assert(one.physical_index == U32_MAX && one.type == NV_RS_KMS_CONN_UNKNOWN);
    assert(kms_query_connectors(&dev, &one, 1, &count) == 0 && count == 1);
    assert(one.type == NV_RS_KMS_CONN_VGA);
    no_entry = false;
    connector_error = 0x1fU;
    assert(kms_query_connector(&dev, 0x2000U, &one) == 0 && one.type == NV_RS_KMS_CONN_UNKNOWN);
    connector_error = 0;
    assert(kms_query_connector(&dev, 0x2000U, &one) == 0 && one.type == NV_RS_KMS_CONN_HDMI);
    assert(one.physical_index == U32_MAX);
    entry = (struct nv0073_connector_entry) { .type = NV0073_CONN_TYPE_VGA, .index = 0 };
    assert(kms_query_connector(&dev, 0x2000U, &one) == 0 && one.type == NV_RS_KMS_CONN_VGA);
    assert(one.physical_index == 0);
    custom_entry = false;
}

int main(void) {
    struct nv_rs_kms_device dev = { .rm_disp_ready = true, .num_heads = 4, .caps = { 4 } };
    struct nv_rs_kms_connector_info all[16], one;
    u32 n = 0, i;

    /* Nothing set: the card senses every display, as before the switch. */
    supported = 0x3f80U;
    connected = 0x2100U;
    assert(kms_query_connector(&dev, 0x2000U, &one) == 0 && one.connected);
    assert(calls == 4 && asked_state == supported);

    physical(false);
    physical(true);
    connector_type_answers();

    /* No physical output: each virtual display still answers for itself. */
    supported = 0;
    virtual_count = 3;
    assert(kms_query_connectors(&dev, all, 16, &n) == 0 && n == 3);
    for (i = 0; i < n; i++) {
        assert(kms_query_connector(&dev, 1U << i, &one) == 0);
        assert(memcmp(&one, &all[i], sizeof(one)) == 0 && one.connected == 1);
    }
    assert(kms_query_connector(&dev, 1U << 3, &one) == -ENOENT);
    return 0;
}
'''


def function(source, signature):
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2]


class ConnectorSingleQueryTests(unittest.TestCase):
    def test_one_display_matches_the_full_list(self):
        source = SOURCE.read_text()
        start = source.index("static bool single_connect_state")
        # The real line, so that the default is the driver's and not the test's.
        abi = ABI.read_text()
        start_enum = abi.index("enum nv_rs_kms_connector_type {")
        parts = [source[start:source.index(";", start) + 1],
                 abi[start_enum:abi.index("};", start_enum) + 2]]
        parts += [line for line in source.splitlines() if line.startswith("#define NV0073_CONN_TYPE_")]
        parts += [function(source, signature) for signature in (
            "static u32 kms_map_nv0073_connector_type(",
            "static int kms_query_connectors_only(",
            "static int kms_query_connectors(",
            "static int kms_query_connector(")]
        with tempfile.TemporaryDirectory() as tmp:
            probe = Path(tmp) / "probe"
            subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-x", "c", "-", "-o", probe],
                           input="\n".join((MOCK, *parts, CASES)), text=True, check=True)
            subprocess.run([probe], cwd=tmp, check=True)


if __name__ == "__main__":
    unittest.main()
