"""Exercise the actual IRQ registration branch of kms_open_device."""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_hotplug_subscription import KIT, M


class PlugEvents(unittest.TestCase):
    def test_load_time_switch(self):
        params = re.search(r"^static bool plug_events[^;]*;\nmodule_param\(plug_events, bool, 0444\);",
                           M, re.M)
        # Keep the feature branch runnable on the parent, which has no switch.
        param = params[0] if params else "static bool plug_events;"
        body = KIT["fn"](M, "kms_open_device")
        start = body.index("\tif (dev->rm_open) {\n\t\t", body.index("mapping is idempotent"))
        stop = body.index("\n\tmutex_lock(&nv_rs_kms_lock);", start)
        source = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#define module_param(name, type, perm)
#define NV_RS_KMS_MAX_HEADS 2
typedef unsigned u32;
""" + param + r"""
static unsigned hotplug, vblank, subscription;
static int kms_hotplug_irq_trampoline, kms_vblank_irq_trampoline;
struct device {
    bool rm_open;
    int hotplug_irq_slot;
    unsigned num_heads;
    struct { int vblank_irq_slot; } heads[NV_RS_KMS_MAX_HEADS];
};
static int nv_rs_modeset_register_irq_callback(unsigned kind, unsigned gpu,
    unsigned mask, unsigned line, unsigned long fn, unsigned long arg)
{
    assert(gpu == 1 && !line && arg);
    if (kind == 1) {
        assert(mask == 0xffffffffU && fn == (unsigned long)&kms_hotplug_irq_trampoline);
        return (int)++hotplug;
    }
    assert(kind == 2 && mask == vblank % 2 && fn == (unsigned long)&kms_vblank_irq_trampoline);
    return (int)++vblank;
}
static void kms_subscribe_hotplug(struct device *d)
{
    assert(d->hotplug_irq_slot > 0);
    ++subscription;
}
static void open_irqs(struct device *dev, unsigned gpu_id)
{
    int i;
#define kms_hotplug_irq_trampoline (&kms_hotplug_irq_trampoline)
#define kms_vblank_irq_trampoline (&kms_vblank_irq_trampoline)
""" + body[start:stop] + r"""
}
int main(void)
{
    struct device d = { .hotplug_irq_slot = -1, .num_heads = 2 };
    open_irqs(&d, 1);
    assert(!hotplug && !subscription && !vblank);
    d.rm_open = true;
    open_irqs(&d, 1);
    assert(!hotplug && !subscription && d.hotplug_irq_slot == -1 && vblank == 2);
    plug_events = true;
    open_irqs(&d, 1);
    assert(hotplug == 1 && subscription == 1 && d.hotplug_irq_slot == 1 && vblank == 4);
    puts("PASS default leaves only vblank IRQs, opt-in registers both and subscribes");
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "plug-events"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-x", "c", "-", "-o", exe], input=source, check=True, text=True)
            subprocess.run([exe], check=True, timeout=5)
        self.assertIsNotNone(params, "plug_events must be a read-only module parameter")


if __name__ == "__main__":
    unittest.main()
