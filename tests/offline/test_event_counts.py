"""Run the real IRQ adapter with a serial workqueue and the register replay."""
from pathlib import Path
import os
import subprocess
import tempfile
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_ga10x_irq_delivery as replay

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "kernel-open/nvidia"
MOCK = ROOT / "tests/irq-mock"

CLOCK = r"""
#include <stdio.h>
#include "irq_mock.h"
#define HZ 100
#define DEFINE_MUTEX(n) struct mutex n
#define LIST_HEAD(n) struct list_head n = { &n, &n }
struct list_head { struct list_head *next, *prev; };
static void list_add(struct list_head *n, struct list_head *h) {
    n->next=h->next; n->prev=h; h->next->prev=n; h->next=n;
}
static void list_del(struct list_head *n) {
    n->prev->next=n->next; n->next->prev=n->prev;
}
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
#define list_for_each_entry_safe(i,tmp,h,m) \
    for(i=container_of((h)->next,__typeof__(*i),m); &i->m!=(h) && \
        ((tmp)=container_of(i->m.next,__typeof__(*i),m),1); i=tmp)
#define list_for_each_entry(i,h,m) \
    for(i=container_of((h)->next,__typeof__(*i),m); &i->m!=(h); \
        i=container_of(i->m.next,__typeof__(*i),m))
struct kernel_param { int dummy; };
struct kernel_param_ops {
    int (*set)(const char *,const struct kernel_param *);
    int (*get)(char *,const struct kernel_param *);
};
#define param_get_bool NULL
#define MODULE_PARM_DESC(n,d)
#define module_param_cb(n,ops,p,mode) _Static_assert((mode)==0644,"mode")
static int kstrtobool(const char *v,bool *b) {
    if(strcmp(v,"1") && strcmp(v,"0")) return -EINVAL;
    *b=*v=='1'; return 0;
}
static u64 ticks;
#define get_jiffies_64() ticks
#define div_u64(n,d) ((n)/(d))
struct work_struct { void (*fn)(struct work_struct *); };
struct delayed_work { struct work_struct work; u64 when; };
#define INIT_DELAYED_WORK(w,f) ((w)->work.fn=(f))
#define to_delayed_work(w) container_of(w,struct delayed_work,work)
static struct delayed_work *queue[4];
static int submitted, drained;
static void schedule_delayed_work(struct delayed_work *w,u64 delay) {
    submitted++;
    for(int i=0;i<4;i++) if(!queue[i]) {
        queue[i]=w; w->when=ticks+delay; return;
    }
    assert(0);
}
static void cancel_delayed_work_sync(struct delayed_work *w) {
    drained++;
    for(int i=0;i<4;i++) if(queue[i]==w) queue[i]=NULL;
}
static void advance(int sec) {
    ticks=(u64)sec*HZ;
    for(int i=0;i<4;i++) if(queue[i] && queue[i]->when<=ticks) {
        struct delayed_work *w=queue[i];
        queue[i]=NULL;
        w->work.fn(&w->work);
    }
}
static struct nv_rs_pci cards[2];
static int lines[2];
#define dev_info(devptr,fmt,...) do { \
    int id=(devptr)==&cards[1].pdev.dev; \
    lines[id]++; printf("%d " fmt,id,__VA_ARGS__); \
} while(0)
"""

CASES = r"""
static void snapshot(void *ctx,u64 *v) {
    for(int i=0;i<8;i++) v[i]=*(int *)ctx+i;
}
static struct nv_rs_irq *start(int id) {
    struct nv_rs_irq *irq=calloc(1,sizeof(*irq));
    cards[id].refs=2;
    irq->pci=&cards[id]; irq->pdev=&cards[id].pdev;
    irq->context=&cards[id].pdev.dev.unused;
    nv_rs_irq_first_enable(irq,id?~0U:64,!id,7,snapshot);
    return irq;
}
static void toggle(const char *v) { assert(!event_counts_ops.set(v,NULL)); }
static void empty(void) {
    for(int i=0;i<4;i++) assert(!queue[i]);
    assert(event_owners.next==&event_owners);
}
int main(void) {
    struct nv_rs_irq *a=start(0);
    advance(601);
    assert(lines[0]==1 && submitted==0);
    toggle("1"); advance(601);
    assert(lines[0]==3 && submitted==1);
    toggle("0"); toggle("1"); advance(1000);
    assert(lines[0]==3 && submitted==1);
    assert(!nv_rs_irq_close(a)); empty();

    ticks=0; lines[0]=0;
    a=start(0);
    advance(20);
    struct nv_rs_irq *b=start(1);
    advance(59); assert(lines[0]==1 && lines[1]==1);
    cards[0].pdev.dev.unused=10;
    advance(60); assert(lines[0]==3 && lines[1]==1);
    toggle("1"); toggle("0"); advance(75); toggle("1");
    advance(80); assert(lines[1]==3);
    advance(599); assert(lines[0]==3 && lines[1]==3);
    cards[0].pdev.dev.unused=20;
    advance(600); assert(lines[0]==5 && lines[1]==3);
    advance(620); assert(lines[1]==5);
    advance(2000); assert(lines[0]==5 && lines[1]==5);
    assert(!nv_rs_irq_close_lost(b)); assert(!nv_rs_irq_close(a)); empty();

    /* Lost suspend retains the owner. The other card must keep its deadlines. */
    ticks=0;
    lines[0]=lines[1]=0;
    a=start(0);
    b=start(1);
    nv_rs_irq_stop_counts(a->pdev);
    toggle("0"); toggle("1");
    advance(60); advance(600);
    assert(lines[0]==1 && lines[1]==5);
    assert(!nv_rs_irq_close_lost(a));
    assert(!nv_rs_irq_close(b));
    empty();

    for(int path=0;path<3;path++) for(int step=0;step<3;step++) {
        ticks=0; lines[0]=0;
        a=start(0);
        if(step>=1) advance(60);
        if(step==2) advance(600);
        assert(lines[0]==1+2*step);
        int old=drained;
        if(path==0) assert(!nv_rs_irq_close(a));
        if(path==1) assert(!nv_rs_irq_close_lost(a));
        if(path==2) nv_rs_irq_stop_counts(a->pdev);
        assert(drained==old+2);
        empty(); toggle("0"); toggle("1"); advance(900);
        assert(lines[0]==1+2*step);
        if(path==2) assert(!nv_rs_irq_close_lost(a));
    }
    toggle("0"); ticks=0; lines[0]=0;
    a=start(0); advance(90); toggle("1"); advance(599);
    assert(lines[0]==1); advance(600); assert(lines[0]==3);
    assert(!nv_rs_irq_close(a)); empty();
}
"""


def test_event_counts():
    events = (ROOT / "src/nvidia/kernel/ga10x_events.rs").read_text()
    if "nv_rs_irq_first_enable" not in replay.HEADER:
        # This tree has no observation hook. Record an empty log and check the same successful arm.
        replay.HEADER = replay.HEADER.replace("struct Model {", "struct Model { first:Vec<(u32,bool,u64)>,")
        replay.RUN = replay.RUN.replace("        assert_eq!(m.pulses,pulse,",
            "        assert_eq!(m.first.len(),usize::from(rc==0));\n        assert_eq!(m.pulses,pulse,")
    replay.replay(events)
    src = (DRIVER / "irq_adapter.c").read_text()
    pm = (DRIVER / "pci_driver.c").read_text()
    for entry in ("static void nv_rs_remove(", "static int nv_rs_pm_suspend_lost("):
        assert "nv_rs_irq_stop_counts(pdev);" in pm.split(entry, 1)[1].split("\n}", 1)[0]
    # Enable the kernel-only sampling fields, functions and close hook in the IRQ mock.
    for marker in ("struct event_sample {", "    struct list_head event_link;",
                   "/* Private to registration", "    mutex_lock(&event_lock);"):
        guard = "#ifndef NV_RS_IRQ_HOST_FIXTURE\n" + marker
        assert guard in src
        src = src.replace(guard, "#if 1\n" + marker, 1)
    mock = (MOCK / "test.c").read_text()
    pci = mock[mock.index("bool nv_rs_pci_get"):mock.index("struct ctx {")]
    with tempfile.TemporaryDirectory() as name:
        tmp = Path(name)
        (tmp/"counts.c").write_text("#define NV_RS_IRQ_HOST_FIXTURE\n"+CLOCK+src+pci+CASES)
        subprocess.run([os.environ.get("CC","cc"), "-std=gnu11", "-I",MOCK,"-I",DRIVER,
                        "counts.c","-o","counts"],cwd=tmp,check=True,timeout=30)
        logs = subprocess.check_output([tmp/"counts"],text=True,timeout=5).splitlines()
        assert "events: first enable (pending hex, retriggered, queued) 00000040 1 7" in logs[0]
        assert logs[1].startswith("0 events: so far (601s,")
        assert any("ffffffff 0 7" in line for line in logs)
        assert any("60s," in line and line.endswith(" a b c d") for line in logs)
        assert any("600s," in line and line.endswith(" 18 19 1a 1b") for line in logs)
        print("off, late, toggles, staggered GPUs, close/lost/suspend at all three stages passed")


if __name__=="__main__":
    test_event_counts()
