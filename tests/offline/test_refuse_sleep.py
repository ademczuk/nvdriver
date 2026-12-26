"""Replay the two PM callbacks with the actual meter, file gates and head accounting."""
from pathlib import Path
import os
import re
import runpy
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
K = ROOT / "kernel-open"
RM = (K / "nvidia/rmapi_node.c").read_text()
PCI = (K / "nvidia/pci_driver.c").read_text()
DRM = (K / "nvidia-drm/nvidia_rs_drm.c").read_text()
KMS = (K / "nvidia-modeset/nvidia_rs_modeset.c").read_text()
UVM = (K / "nvidia/uvm_node.c").read_text()
METER = runpy.run_path(str(Path(__file__).with_name("test_lock_times.py")))


def function(text, name):
    return re.search(r"^static [^;{\n]*\b" + name + r"\([^;{]*?\n\{.*?^\}", text, re.S | re.M)[0]


STUBS = r"""
static int armed;
#undef schedule_delayed_work
#define schedule_delayed_work(w,d) do { pending=(d); armed=1; } while(0)
#undef cancel_delayed_work_sync
#define cancel_delayed_work_sync(w) (pending=armed=0)
#define module_param(...)
#define EXPORT_SYMBOL_GPL(x)
#define notifier_from_errno(x) (0x8000 | (1-(x)))
static int reports, touched, failed, rejected, stopped;
static u64 clock_ns;
static u64 ktime_get_boottime_ns(void) { return clock_ns; }
static void log_busy(const char *text) {
    assert(strstr(text,"a program or a lit screen still uses the card"));
    reports++;
}
typedef long atomic_long_t;
#define ATOMIC_LONG_INIT(v) (v)
#define atomic_long_read(p) (*(p))
#define atomic_long_dec(p) do { assert(*(p)>0); --*(p); } while (0)
static bool atomic_long_add_unless(long *p,long n,long unless) {
    if (*p==unless) return false;
    *p+=n;
    return true;
}
static long atomic_long_cmpxchg(long *p,long old,long val) {
    long prev=*p;
    if(prev==old) *p=val;
    return prev;
}
struct device { int x; };
struct pci_dev { int x; };
struct nv_rs_gpu_owner { int x; };
static struct pci_dev pci;
static struct nv_rs_gpu_owner mock_owner;
#define to_pci_dev(x) (&pci)
#define pci_get_drvdata(p) (&mock_owner)
#define nv_rs_gpu_owner_state(o) (touched++, (void *)(o))
#define nv_rs_gpu_pm_has_resume_failed(x) ((void)(x), failed)
#define nv_rs_gpu_pm_is_suspended(x) (0)
#define nv_rs_pdev_gpu_id(p) 0
#define nv_rs_modeset_unregister_gpu(id) (stopped++)
#define nv_rs_gpu_owner_runtime_stop_bounded(o,t) (stopped++)
#define pci_clear_master(p) (stopped++)
#define udelay(t) ((void)0)
struct inode;
struct file;
struct drm_device;
struct drm_file;
typedef struct { bool async_update; } nv_rs_drm_atomic_state_t;
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define GFP_KERNEL 0
#define kzalloc(size, flags) calloc(1,size)
#define kfree free
#define nv_rs_atomic_state_init(dev,state) 0
#define nv_rs_atomic_state_default_release(state) ((void)0)
static bool old_backing;
static atomic_long_t sleep_users;
static void nv_rs_atomic_state_default_clear(nv_rs_drm_atomic_state_t *state) {
    if (old_backing)
        assert(sleep_users > 0);
    old_backing = false;
}
#define nv_rs_rmapi_open_inner(...) rejected
#define nv_rs_rmapi_gpu_open_index_inner(...) rejected
#define nv_rs_uvm_open_inner(...) rejected
#define nv_rs_modeset_open_inner(...) rejected
#define nv_rs_drm_open_inner(...) rejected
struct nv_rs_kms_head_state { bool active, hw_active, hw_detach_pending; struct {void *pending,*latched;} c9; };
struct display { unsigned num_heads; bool sleep_display; struct nv_rs_kms_head_state heads[2]; };
struct import { bool sleep_import; };
#define IS_ERR_OR_NULL(x) (!(x))
#define to_nv_gem(x) (x)
#define xchg(p,x) __atomic_exchange_n(p,x,__ATOMIC_SEQ_CST)
#undef pr_info
#define pr_info log_busy
"""

CASES = r"""
static int request(int event) { return lt_pm_hook.notifier_call(&lt_pm_hook,event,NULL); }
static void refuse(void) {
    u64 gen=lt_config;
    int delay=pending, prior=touched;
    assert(gen && sleep_users>0);
    for(int i=0;i<10;i++)
        assert(request(i%2 ? PM_SUSPEND_PREPARE : PM_HIBERNATION_PREPARE)==notifier_from_errno(-EBUSY));
    assert(!lt_paused && !sleep_check && !sleep_refused && lt_config==gen && dma_epoch==gen);
    assert(pending==delay && touched==prior && !stopped);
}
static void slipped(int event,int post) {
    u64 gen=lt_config, start=lt_start_ns, epoch=lt_epoch;
    int prior=touched;
    u64 turns=lt_live.turns;
    assert(request(event)==NOTIFY_OK && !pending && lt_paused);
    assert(nv_rs_drm_open(NULL,NULL)==0);
    assert(lt_try(11962) && dma_epoch==gen);
    release_owner();
    assert(nv_rs_pmops_prepare(NULL)==-EBUSY && touched==prior && !stopped);
    assert(request(post)==NOTIFY_OK && !sleep_refused && !sleep_check);
    assert(!lt_paused && lt_config==gen && dma_epoch==gen && lt_epoch==epoch && lt_alloc_enabled);
    assert(lt_start_ns==start && lt_live.turns==turns+1 && pending==9000);
    nv_rs_sleep_put();
}
int main(void) {
    assert(!lt_online() && refuse_sleep && lt_pm_hook.priority==INT_MAX);
    assert(lt_set("10",NULL)==0);
    for(int error=0;error<2;error++) {
        rejected=error?-ENOMEM:0;
        #define CLIENT(x) do { assert((x)==rejected); if(!error) {refuse();nv_rs_sleep_put();} assert(!sleep_users); } while(0)
        CLIENT(nv_rs_rmapi_open(NULL,NULL));
        CLIENT(nv_rs_rmapi_gpu_open_index(0,NULL,NULL));
        CLIENT(nv_rs_uvm_open(NULL,NULL));
        CLIENT(nv_rs_modeset_open(NULL,NULL));
        CLIENT(nv_rs_drm_open(NULL,NULL));
    }
    rejected=0;
    assert(reports==1);
    for (int i=0; i<3; i++) {
        int error=i==1 ? -EINVAL : 0;
        bool fast=i==2;
        assert(submit(fast,error)==error && sleep_users==1);
        refuse();
        if (!fast && !error)
            finish();
        /* A final framebuffer reference can be dropped here, after the tail. */
        old_backing=true;
        clear();
        assert(!old_backing && !sleep_users);
        clear(); /* A deadlock retry can clear this state again before freeing it. */
        assert(!sleep_users);
        destroy();
    }
    struct display panel={.num_heads=2};
    panel.heads[1].hw_active=true;
    heads(&panel); heads(&panel); refuse();
    panel.heads[1].hw_active=false; panel.heads[0].active=true;
    heads(&panel); refuse();
    panel.heads[0].active=false; panel.heads[0].c9.pending=&panel;
    heads(&panel); refuse();
    panel.heads[0].c9.pending=NULL; heads(&panel); assert(!sleep_users);
    struct import image={0};
    mark_prime(&image); mark_prime(&image); refuse(); assert(sleep_users==1);
    drop_image(&image); assert(!sleep_users);
    image.sleep_import=false;
    mark_kms(&image); refuse(); drop_image(&image); assert(!sleep_users);
    lt_live.generation=lt_config; lt_live.turns=19; jiffies=1000;
    for(int i=0;i<10;i++) slipped(PM_SUSPEND_PREPARE,PM_POST_SUSPEND);
    clock_ns=60ULL*NSEC_PER_SEC-1; slipped(PM_HIBERNATION_PREPARE,PM_POST_HIBERNATION);
    assert(reports==1); clock_ns++; slipped(PM_HIBERNATION_PREPARE,PM_POST_HIBERNATION);
    assert(reports==2);
    for(int i=0;i<2;i++) {
        assert(request(i?PM_HIBERNATION_PREPARE:PM_SUSPEND_PREPARE)==NOTIFY_OK);
        failed=i;
        assert(nv_rs_pmops_prepare(NULL)==!i);
        assert(nv_rs_pmops_prepare(NULL)==!i && sleep_users==-1);
        assert(nv_rs_drm_open(NULL,NULL)==-EBUSY);
        assert(submit(false,0)==-EBUSY && sleep_users==-1);
        clear(); destroy();
        assert(submit(true,0)==-EBUSY && sleep_users==-1);
        clear(); destroy();
        nv_rs_pmops_complete(NULL);
        assert(request(i?PM_POST_HIBERNATION:PM_POST_SUSPEND)==NOTIFY_OK);
        assert(!sleep_users && lt_config && pending==10000);
    }
    failed=0;
    /* The posted deadline can expire while waiting for the freezer. */
    unsigned long deadline=lt_due;
    assert(request(PM_SUSPEND_PREPARE)==NOTIFY_OK);
    assert(nv_rs_sleep_get() && nv_rs_pmops_prepare(NULL)==-EBUSY);
    jiffies=deadline+1;
    assert(request(PM_POST_SUSPEND)==NOTIFY_OK && armed && !pending && lt_config);
    nv_rs_sleep_put();
    assert(nv_rs_sleep_get());
    refuse_sleep=false;
    assert(request(PM_SUSPEND_PREPARE)==NOTIFY_OK && !lt_config);
    assert(nv_rs_pmops_prepare(NULL)==1);
    assert(request(PM_POST_SUSPEND)==NOTIFY_OK && lt_config);
    refuse_sleep=true;
    assert(request(PM_RESTORE_PREPARE)==NOTIFY_OK && nv_rs_pmops_prepare(NULL)==1);
    assert(request(PM_POST_RESTORE)==NOTIFY_OK);
    assert(request(999)==NOTIFY_DONE);
    assert(!nv_rs_pmops_poweroff(NULL));
    nv_rs_shutdown(&pci); assert(stopped==3);
    nv_rs_sleep_put();
    assert(request(PM_SUSPEND_PREPARE)==NOTIFY_OK);
    assert(nv_rs_sleep_get() && nv_rs_pmops_prepare(NULL)==-EBUSY);
    assert(!lt_set("3",NULL));
    assert(request(PM_POST_SUSPEND)==NOTIFY_OK && pending==3000);
    nv_rs_sleep_put();
    lt_offline(); assert(!pending && !lt_config);
    puts("PASS holders, late veto, timer, logs, idle, off, restore and shutdown");
    return 0;
}
"""


def program():
    guard = RM[RM.index("static bool refuse_sleep"):RM.index("/* End sleep guard.")]
    code = ["#define TEST_SLEEP_GUARD", METER["HEAD"], STUBS, guard,
            "#undef pr_info\n#define pr_info write_line", METER["extract"](ROOT),
            METER["TAIL"].split("static void exercise(void)")[0]]
    for name in ("nv_rs_pmops_prepare", "nv_rs_pmops_complete", "nv_rs_pmops_poweroff", "nv_rs_shutdown"):
        code.append(function(PCI, name))
    for text, name in [(RM,"nv_rs_rmapi_open"), (RM,"nv_rs_rmapi_gpu_open_index"),
                       (UVM,"nv_rs_uvm_open"), (KMS,"nv_rs_modeset_open"), (DRM,"nv_rs_drm_open")]:
        code.append(function(text, name))
    commit = function(DRM,"nv_rs_drm_atomic_commit")
    tail = function(DRM,"nv_rs_atomic_commit_tail")
    code += ["#include <stddef.h>"]
    if "struct nv_rs_atomic_state {" in DRM:
        code += [DRM[DRM.index("struct nv_rs_atomic_state {"):].split("\n};",1)[0]+"\n};"]
        code += ["struct nv_rs_drm_device { void *kms_dev; };",
                 "static struct nv_rs_drm_device *nv_dev;",
                 "static struct { u64 (*probe_modes)(void *, int, u64, void *); } nv_kms;",
                 "#define NV_IMP_BEGIN 0",
                 "#define nv_rs_imp_end(s) abort()"]
        code += [function(DRM,"nv_rs_atomic_state_"+name) for name in ("alloc","clear","free")]
        code += ["static nv_rs_drm_atomic_state_t *state;",
                 "static void clear(void) { nv_rs_atomic_state_clear(state); }",
                 "static void destroy(void) { nv_rs_atomic_state_free(state); }"]
        setup = "state=nv_rs_atomic_state_alloc(NULL); assert(state); state->async_update=fast;"
        gate = commit[commit.index("struct nv_rs_atomic_state *nv_state"):commit.index("/* DRM core enforces")]
        end = commit[commit.index("ret = drm_atomic_helper_commit"):]
    else:
        code += ["static nv_rs_drm_atomic_state_t item,*state=&item;",
                 "static void clear(void) { nv_rs_atomic_state_default_clear(state); }",
                 "static void destroy(void) {}"]
        setup = "state->async_update=fast;"
        gate = commit[commit.index("bool inline_update"):commit.index("/* DRM core enforces")]
        end = commit[commit.index("ret = drm_atomic_helper_commit"):]
    code += ["#define drm_atomic_helper_commit(d,s,n) helper_result",
             "static int submit(bool fast,int helper_result) {",setup,gate,end,
             "static void finish(void) {",tail.split("drm_atomic_helper_cleanup_planes(dev, old_state);")[1]]
    heads = function(KMS, "kms_commit_head").split("/* The submitting commit")[1]
    code += ["static void heads(struct display *dev) { unsigned h;",
             heads.split("*/",1)[1].split("if (commit->picture_limit")[0], "}"]
    prime = function(DRM,"nv_rs_gem_prime_import").split("mark:")[1].split("return obj;")[0]
    code += ["static void mark_prime(struct import *obj) {",prime,"}"]
    for fn, pattern in [("mark_kms",r"nv_gem->sleep_import = nv_rs_sleep_get\(\);"),
                        ("drop_image",r"if \(nv_gem->sleep_import\)\s+nv_rs_sleep_put\(\);")]:
        code += ["static void "+fn+"(struct import *nv_gem) {",re.search(pattern, DRM)[0],"}"]
    return "\n".join(code + [CASES])


def run(code):
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp)/"sleep"
        subprocess.run([os.environ.get("CC","cc"), "-std=gnu11", "-Wall", "-Werror",
                        "-Wno-unused-variable", "-Wno-unused-function", "-x","c","-","-o",str(exe)],
                       input=code, text=True, timeout=30, check=True)
        return subprocess.run([exe], capture_output=True, text=True, timeout=15)


class Sleep(unittest.TestCase):
    def test_refusal(self):
        result = run(program())
        self.assertEqual(result.returncode,0,result.stderr)
        print(result.stdout.strip())

    def test_wiring(self):
        for text, name in [(RM,"nv_rs_rmapi_release"), (UVM,"nv_rs_uvm_release"),
                           (KMS,"nv_rs_modeset_release"), (DRM,"nv_rs_drm_postclose")]:
            self.assertEqual(function(text,name).count("nv_rs_sleep_put();"),1)
        for hook in ("prepare","complete","freeze","suspend","poweroff"):
            self.assertRegex(PCI, r"\."+hook+r"\s*= nv_rs_pmops_"+hook+r",")
        self.assertIn(".shutdown = nv_rs_shutdown,",PCI)
        self.assertIn("module_param(refuse_sleep, bool, 0644)",RM)
        for text,name in [(PCI,"nv_rs_pmops_prepare"),(RM,"lt_pm")]:
            self.assertNotRegex(function(text,name),r"nv_rs_(pm_do_suspend|modeset_notify_suspend|rmapi_revoke|pm_flush|gpu_pm_suspend)")
        commit=function(DRM,"nv_rs_drm_atomic_commit")
        self.assertLess(commit.index("nv_rs_sleep_get()"),commit.index("drm_atomic_helper_commit("))
        for hook in ("alloc","clear","free"):
            self.assertIsNotNone(re.search(r"\.atomic_state_"+hook+r"\s*= nv_rs_atomic_state_"+hook+r",", DRM), hook)


if __name__=="__main__":
    unittest.main()
