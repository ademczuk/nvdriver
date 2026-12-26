"""Check the real display-session HOTPLUG registration and its error paths."""
from pathlib import Path
import runpy
import subprocess
import tempfile
import unittest

KIT = runpy.run_path(str(Path(__file__).with_name("test_atomic_refusal.py")))
M = KIT["M"]

STUBS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
struct nv_rs_kms_device {
    u32 h_client, gpu_id;
    bool rm_disp_ready;
    int hotplug_irq_slot;
    struct { bool is_gsp_rm, display_present; } caps;
};
static unsigned holds, allocs, controls, frees, warns;
static bool awake = true;
static u32 alloc_status, control_status;
#define pr_warn_ratelimited(...) ((void)warns++)
static bool nv_rs_sleep_get(void) { if (awake) holds++; return awake; }
static void nv_rs_sleep_put(void) { assert(holds == 1); holds--; }
static void nv_rs_modeset_hotplug_rm_callback(void *arg, void *data, u32 e, u32 v, u32 st) {}
static u32 kms_rm_alloc_sized(u32 root, u32 parent, u32 event, u32 type, void *p, u32 n)
{
    struct req { u32 client, source, class, index; u64 data; } *r = p;
    assert(holds == 1 && root == 4 && parent == NV_KMS_H_SUBDEVICE);
    assert(event == NV_KMS_H_HOTPLUG_EVENT && type == 0x7e && n == 24);
    assert(r->client == root && r->source == parent && r->index == 1 && r->data);
    allocs++;
    return alloc_status;
}
static u32 kms_rm_control(u32 client, u32 subdev, u32 cmd, void *p, u32 n)
{
    u32 *r = p;
    assert(holds == 1 && client == 4 && subdev == NV_KMS_H_SUBDEVICE);
    assert(cmd == 0x20800301 && n == 20 && r[0] == 1 && r[1] == 2);
    assert(!r[2] && !r[3] && !r[4]);
    controls++;
    return control_status;
}
static void kms_rm_free(u32 client, u32 subdev, u32 event)
{
    assert(holds == 1 && client == 4 && subdev == NV_KMS_H_SUBDEVICE);
    assert(event == NV_KMS_H_HOTPLUG_EVENT);
    frees++;
}
"""

CASES = r"""
int main(void)
{
    struct nv_rs_kms_device d = { .h_client = 4, .hotplug_irq_slot = -1,
        .rm_disp_ready = true, .caps = { true, true } };
    kms_subscribe_hotplug(&d);
    d.hotplug_irq_slot = 0;
    awake = false;
    kms_subscribe_hotplug(&d);
    awake = true;
    d.caps.display_present = false;
    kms_subscribe_hotplug(&d);
    assert(!holds && !allocs && !controls && !frees);
    d.caps.display_present = true;
    kms_subscribe_hotplug(&d);
    assert(!holds && allocs == 1 && controls == 1 && !frees);
    alloc_status = 1;
    kms_subscribe_hotplug(&d);
    assert(!holds && allocs == 2 && controls == 1 && !frees && warns == 1);
    alloc_status = 0;
    control_status = 1;
    kms_subscribe_hotplug(&d);
    assert(!holds && allocs == 3 && controls == 2 && frees == 1 && warns == 2);
}
"""


class HotplugSubscription(unittest.TestCase):
    def test_subdevice_event_repeats(self):
        self.assertIn("kms_subscribe_hotplug(dev);", KIT["fn"](M, "kms_open_device"))
        defines = "\n".join(line for line in M.splitlines() if line.startswith(
            ("#define NV_KMS_H_SUBDEVICE ", "#define NV_KMS_H_HOTPLUG_EVENT ")))
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "subscribe"
            subprocess.run(
                ["cc", "-std=c11", "-Wall", "-Werror", "-x", "c", "-", "-o", exe],
                input="\n".join((defines, STUBS, KIT["fn"](M, "kms_subscribe_hotplug"), CASES)),
                check=True, text=True)
            subprocess.run([exe], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
