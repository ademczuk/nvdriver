"""Replay the private modeset ioctl without loading a module or touching a GPU.

Set NV580_ROOT to the unmodified open-gpu-kernel-modules 580.178.04 root.
X15_ROOT can point at an earlier source tree. No vendor code is bundled.
"""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(os.getenv("X15_ROOT", Path(__file__).resolve().parents[2]))
M = "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
INCLUDES = ['src/common/unix/common/inc','src/nvidia-modeset/interface',
            'src/common/sdk/nvidia/inc','src/common/inc','src/nvidia/inc',
            'src/nvidia/inc/libraries','src/nvidia-modeset/include',
            'src/nvidia-modeset/src','kernel-open/nvidia-modeset']


def function(text, name):
    """The real definition, skipping prototypes."""
    hit = re.search(r"^static [\w *]+\b"+name+r"\([^;{}]*?\)\s*\n\{", text, re.M)
    assert hit, name
    return text[hit.start():text.index("\n}", hit.end())+2]+"\n"


def unit(text, sdk):
    assert "display_cmd wire=" in text, "missing nine-command evidence"
    api=(sdk/"src/nvidia-modeset/interface/nvkms-api.h").read_text(encoding="utf-8")
    enums=re.findall(r"^\s*(NVKMS_IOCTL_[A-Z0-9_]+),",api,re.M)
    index=enums.index("NVKMS_IOCTL_NOTIFY_VBLANK")
    names=enums[index-3:index+6]
    params=re.findall(r"^struct (NvKms\w+Params) \{",api[api.index("struct NvKmsExportVrrSemaphoreSurfaceParams {"):],re.M)[:9]
    assert len(params)==len(names)==9
    abi="\n".join(f'_Static_assert({k}=={i},"580 enum");' for i,k in enumerate(names,56))
    abi+='\nstatic const char *wire[]={' + ','.join('"'+k+'"' for k in names)+'};\n'
    abi+='static const unsigned int bytes[]={' + ','.join('sizeof(struct '+p+')' for p in params)+'};\n'
    abi+='static const unsigned int reply[]={' + ','.join('offsetof(struct '+p+',reply)' for p in params)+'};\n'
    abi+='static const unsigned int tails[]={' + ','.join('sizeof(((struct '+p+' *)0)->reply)' for p in params)+'};\n'
    def structure(n):
        pos=text.index('struct '+n+' {')
        return text[pos:text.index('\n};',pos)+3]+'\n'
    outer=structure("nv_rs_kms_ioctl_params")
    defs='\n'.join(l for l in text.splitlines() if l.startswith(('#define NV_RS_KMS_CMD_', '#define NV_RS_FD_ROLE_')))
    dispatch=function(text,"nv_rs_modeset_dispatch")
    cases=re.findall(r"case (\w+):\s+return (\w+)\(",dispatch)
    assert len(cases)>=64
    routes=dict((key,int(val)) for key,val in re.findall(r'#define (NV_RS_KMS_CMD_\w+)\s+(\d+)u',defs))
    real=[name for key,name in cases if 56<=routes[key]<=64]
    assert len(real)==9
    helper=function(text,'nv_rs_modeset_display_cmd')
    ioctl=function(text,'nv_rs_modeset_ioctl')
    # Unrelated operations are canaries. Wire commands 56..64 use real C
    # bodies, including all user copies. The pure Rust guards are linked below.
    unused=set(re.findall(r'return (nv_rs_modeset_\w+)\(',dispatch))-set(real)
    others='\n'.join('#define '+x+'(...) (-999)' for x in sorted(unused))
    code=HEAD+abi+defs+'\n'+outer+structure('nv_rs_vblank_waiter')+MOCK
    code+=function(text,"nv_rs_modeset_signal_unicast_file")
    for name in ['kms_vblank_work_fn','kms_vblank_irq_trampoline',
                 'kms_cancel_vblank_waiters','nv_rs_modeset_poll']:
        code+=function(text,name)
    code+=others+'\n'
    for i,name in enumerate(sorted(real,key=lambda x:text.index("return "+x+"(")),56):
        code+=function(text,name).replace('\n{','\n{\n    entered='+str(i)+';',1)
    # Preserve Linux LP64 carrier width with a Windows LLP64 host. Only
    # pointer carriers change. No command field, condition or byte changes.
    return (code+dispatch+helper+ioctl+CASES).replace(
        "unsigned long arg)", "uintptr_t arg)").replace(
        "unsigned long user_data,", "uintptr_t user_data,").replace(
        "(unsigned long)(uintptr_t)", "(uintptr_t)")


HEAD = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <errno.h>
#include "nvkms-api.h"
#undef assert
#define assert(c) do {if (!(c)){fprintf(stderr,"failed %d %s\n",__LINE__,#c); exit(1);}} while(0)
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint8_t u8;
typedef int32_t s32;
typedef unsigned int __poll_t;
typedef int poll_table;
#define __user
#define TASK_COMM_LEN 16
#define NV_RS_KMS_IOCTL_IOWR 0xabadU
#define NV_RS_KMS_MAX_HEADS 2
#define EPOLLERR 8
#define EPOLLIN 1
#define EPOLLRDNORM 64
#define poll_wait(...) ((void)0)
struct file { const void *f_op; void *private_data; };
struct list_head {struct list_head *next,*prev;};
#define LIST_HEAD(x) struct list_head x={&x,&x}
#define container_of(p,t,l) ((t *)((char *)(p)-offsetof(t,l)))
#define list_empty(h) ((h)->next==(h))
static void list_add_tail(struct list_head *e, struct list_head *h) {
    e->next=h;e->prev=h->prev;e->prev->next=e;h->prev=e;
}
static void list_del(struct list_head *e){e->prev->next=e->next;e->next->prev=e->prev;}
static void list_move_tail(struct list_head *e,struct list_head *h){list_del(e);list_add_tail(e,h);}
#define entry(e) container_of(e,struct nv_rs_vblank_waiter,link)
#define list_for_each_entry_safe(w,n,h,k) \
    for(w=entry((h)->next),n=entry(w->k.next); &w->k!=(h);w=n,n=entry(w->k.next))
struct work_struct {int x;};
#define to_delayed_work(w) (w)
typedef int atomic_t;
#define atomic_read(x) (*(x))
#define atomic_set(x,y) (*(x)=(y))
#define atomic_inc(x) (++*(x))
#define atomic_dec(x) (--*(x))
#define atomic64_inc atomic_inc
#define atomic64_read atomic_read
static int atomic_cmpxchg(int *p,int a,int b){int old=*p;if(old==a)*p=b;return old;}
static int atomic_xchg(int *p,int b){int old=*p;*p=b;return old;}
#define smp_mb__after_atomic() ((void)0)

static void mutex_lock(int *p){assert(!*p);*p=1;}
static void mutex_unlock(int *p){assert(*p);*p=0;}
#define spin_lock_irqsave(p,f) do {(f)=0;mutex_lock(p);}while(0)
#define spin_unlock_irqrestore(p,f) do {(void)(f);mutex_unlock(p);}while(0)
#define down_read(l) ((void)0)
#define up_read(l) ((void)0)
#define max_t(t,x,y) ((x)>(y)?(x):(y))
#define msecs_to_jiffies(x) (x)
#define wake_up_interruptible(p) (++*(p))
#define pr_debug(...) ((void)0)
struct nv_rs_modeset_file {
    int lock, fd_role, event_wq, ev_head, ev_tail;
    bool unicast_event_pending;
};
struct nv_rs_kms_device;
struct nv_rs_kms_head_state {
    struct work_struct vblank_work;
    struct nv_rs_kms_device *dev;
    struct list_head vblank_waiters;
    u64 hw_vblank_seq,vblank_seq;
    int vblank_enabled,vblank_waiters_count,hw_vblank_seen;
    int vblank_irq_slot,vblank_deliver_lock,vblank_work_lock;
    u32 head;
};
struct nv_rs_kms_device {
    struct nv_rs_kms_head_state heads[2];
    bool has_physical_connectors;
    u32 gpu_id;
};
struct nv_rs_kms_device_slot {struct nv_rs_kms_device *kms_dev;u32 num_disps,num_heads;};
"""

MOCK=r"""
static struct nv_rs_modeset_file client,ev;
static int nv_rs_modeset_fops;
static struct file file0={&nv_rs_modeset_fops,&client},event={&nv_rs_modeset_fops,&ev};
static struct nv_rs_kms_device card;
static struct nv_rs_kms_device_slot slot={&card,1,2};
static int entered,retained,opened,allocated,pushed,group,marked,blocked,fail_out;
static int nv_rs_kms_lock,nv_rs_modeset_owner_lock,nv_rs_kms_wq=1,nv_rs_drm_cbs_set;
static struct {void (*vblank)(u32,u32);} nv_rs_drm_cbs;
static struct file *fget(int fd){if(fd!=7)return NULL;retained++;return &event;}
static void fput(struct file *filp){assert(filp==&event&&retained);retained--;}
#define GFP_KERNEL 0
static void *kzalloc(size_t n,int flags){allocated++;return calloc(1,n);}
static void kfree(void *p){assert(allocated);allocated--;free(p);}
static void kms_close_device(struct nv_rs_kms_device *d){assert(d==&card&&opened);opened--;}
#define kms_vblank_delay_jiffies(x) 17
#define queue_delayed_work(q,w,t) ((void)(pushed++))
#define mod_delayed_work(q,w,t) ((void)(pushed++))
static struct nv_rs_kms_device_slot *nv_rs_modeset_find_device_locked(struct nv_rs_modeset_file *f,u32 h){
    return h==1 && !blocked ? &slot : NULL;
}
static bool nv_rs_modeset_get_device_info(struct nv_rs_modeset_file *f,u32 h,u32 *rm,
                                          void *a,void *b,struct nv_rs_kms_device **out) {
    if(h!=1)return false;
    if(out){opened++;*out=&card;}
    if(rm)*rm=0;
    return true;
}
#define nv_rs_modeset_has_disp(f,d,p) ((d)==1 && (p)==1)
#define nv_rs_modeset_has_disp_head(f,d,p,h) (nv_rs_modeset_has_disp(f,d,p) && (h)<2)
#define nv_rs_nvkms_validate_enable_vblank_sync_object(...) 0
#define nv_rs_nvkms_validate_disable_vblank_sync_object(...) 0
#define nv_rs_nvkms_validate_notify_vblank(...) 0
#define nv_rs_nvkms_validate_set_fliplock_group(...) 0
#define nv_rs_nvkms_validate_enable_vblank_sem_control(...) 0
#define nv_rs_nvkms_validate_disable_vblank_sem_control(...) 0
#define nv_rs_nvkms_validate_accel_vblank_sem_controls(...) 0
#define nv_rs_nvkms_validate_580_cmd_63(...) 0
#define nv_rs_nvkms_validate_580_cmd_64(...) 0
#define nv_rs_nvkms_fliplock_set(dev,h,id) (group=(id),0)
#define nv_rs_nvkms_cmd64_mark(dev,i) (marked=(i),0)
static int copy_to_user(void *p,const void *q,size_t n){
    if(fail_out)return 1;
    memcpy(p,q,n);return 0;
}
static int copy_from_user(void *p,const void *q,size_t n);
#define TASK_COMM_LEN 16
struct task_struct {struct task_struct *group_leader;const char *name;};
static struct task_struct parent={NULL,"demo\nbad\tname"},caller={&parent,"thread"};
#define current (&caller)
#define get_task_comm(x,p) snprintf(x,sizeof(x),"%s",(p)->name)
static int probes;
static int test_and_set_bit(unsigned bit,unsigned long *where){
    assert(bit<=8);
    probes++;
    unsigned long mask=1ul<<bit;
    return !!(__atomic_fetch_or(where,mask,__ATOMIC_RELAXED)&mask);
}
static unsigned lines;
static char logline[9][192];
static void capture(const char *fmt,...) {
    va_list ap;
    assert(lines<9 && !nv_rs_kms_lock && !client.lock && !nv_rs_modeset_owner_lock);
    va_start(ap,fmt);
    int n=vsnprintf(logline[lines],sizeof(logline[0]),fmt,ap);
    va_end(ap);
    assert(n>0 && n<190 && logline[lines][n-1]=='\n');
    assert(strchr(logline[lines],'\n')==logline[lines]+n-1);
    lines++;
}
#define pr_info capture
"""
CASES=r"""
static int nested;
static uintptr_t nested_ptr;
static unsigned oldsize[]={12,20,20,20,328,32,16,16,12};
static long send_wire(struct file *file,u32 cmd,u32 size,void *ptr){
    struct nv_rs_kms_ioctl_params p={cmd,size,(uintptr_t)ptr};
    return nv_rs_modeset_ioctl(file,NV_RS_KMS_IOCTL_IOWR,(unsigned long)(uintptr_t)&p);
}
static int copy_from_user(void *p,const void *q,size_t n){
    if(!q || (uintptr_t)q==1)return 1;
    if(nested && n==16 && q==((void *)(uintptr_t)nested_ptr)){
        nested=0;
        parent.name="second";
        assert(send_wire(&file0,59,19,NULL)==-EINVAL);
        parent.name="first";
    }
    memcpy(p,q,n);
    return 0;
}
static void reset(void){
    assert(!allocated&&!retained&&!opened&&!client.lock&&!ev.lock&&!nv_rs_kms_lock);
    memset(&card,0,sizeof(card));
    memset(&ev,0,sizeof(ev));
    card.has_physical_connectors=true;
    for(int i=0;i<2;i++) {
        struct nv_rs_kms_head_state *hs=card.heads+i;
        hs->dev=&card;
        hs->head=i;
        hs->vblank_waiters.prev=hs->vblank_waiters.next=&hs->vblank_waiters;
        hs->vblank_irq_slot=4+i;
    }
    blocked=fail_out=pushed=0;
    nv_rs_kms_wq=1;
}
static void initbuf(u32 *p) {
    memset(p,0x5a,1024);
    p[0]=1;p[1]=1;p[2]=0;p[3]=7;
}
static long issue(unsigned wire_id, unsigned size, u32 *p, int expect) {
    struct file second={&nv_rs_modeset_fops,&client};
    entered=0;
    long ret=send_wire(&second,wire_id,size,p);
    assert(entered==expect);
    assert(!nv_rs_kms_lock&&!client.lock&&!ev.lock&&!opened&&!nv_rs_modeset_owner_lock);
    return ret;
}
static bool readable(void){return !!(nv_rs_modeset_poll(&event,NULL)&EPOLLIN);}
static void fire(int head) {
    kms_vblank_irq_trampoline((unsigned long)(uintptr_t)&card,head);
    kms_vblank_work_fn(&card.heads[head].vblank_work);
}
static void matrix(int race) {
    u32 buf[256],check[256];
    char expected[198];
    reset();
    assert(nv_rs_modeset_ioctl(&file0,0,0)==-ENOTTY);
    assert(nv_rs_modeset_ioctl(&file0,NV_RS_KMS_IOCTL_IOWR,0)==-EFAULT);
    assert(issue(55,0,NULL,0)==-999 && issue(65,0,NULL,0)==-999);
    assert(issue(UINT32_MAX,0,NULL,0)==-999);
    assert(!lines && !probes);
    for(unsigned i=0;i<9;i++){
        unsigned id=i+56;
        assert(bytes[i]<1024 && reply[i]+tails[i]<=bytes[i]);
        initbuf(buf);memcpy(check,buf,sizeof(buf));
        if(id==59 && race) {
            nested=1;nested_ptr=(uintptr_t)buf;
        }
        long rc=issue(id,bytes[i],buf,id);
        assert(!nested);
        if(id==59) {
            assert(group==7 && !retained&&!allocated && !readable());
            assert(!rc);
            check[4]=0;
        } else if(id==58 || id==63 || id==64){
            assert(!rc);
            check[(bytes[i]-4)/4]=0;
            if(id==58) {
                assert(allocated==1 && retained==1 && !readable());
                kms_cancel_vblank_waiters(&card,&client,1,false);
            }
            if(id==64)assert(marked==1);
        } else {
            assert(rc==-ENODEV);
        }
        assert(!memcmp(buf,check,sizeof(buf)));
        assert(lines==i+1);
        snprintf(expected,sizeof(expected),"nvidia_rs_modeset: display_cmd wire=%u name=%s comm=%s size=%u ret=%ld\n",
                 id,wire[i],race && id>59?"first":"demo_bad_name",bytes[i],rc);
        assert(!strcmp(logline[i],expected));
        printf("%u %s size=%u reply=%u+%u ret=%ld\n",id,wire[i],bytes[i],reply[i],tails[i],rc);
        for(unsigned size=0;size<=512;size++){
            initbuf(buf);memcpy(check,buf,sizeof(buf));

            long r=issue(id,size,buf,id);
            int ret=-EINVAL;
            if(size==oldsize[i]){
                if(id==58 || id==59 || id==63 || id==64){
                    check[(size-4)/4]=0;ret=0;
                }else{ret=-ENODEV;}
            }
            assert(r==ret && !memcmp(buf,check,sizeof(buf)));
            if(id==58 && !r) {
                assert(allocated==1 && retained==1);
                kms_cancel_vblank_waiters(&card,&client,1,false);
                assert(!retained && !allocated);
            }
            assert(lines==i+1);
        }
        assert(issue(id,oldsize[i],(void *)(uintptr_t)1,id)==-EFAULT);
        assert(issue(id,oldsize[i],NULL,id)==-EINVAL);
    }
    assert(lines==9);
}
static void events(void){
    u32 buf[256];
    reset();
    initbuf(buf);
    assert(issue(59,20,buf,59)==0 && !readable() && !allocated && group==7);
    fire(0);
    assert(!readable());
    card.heads[0].vblank_irq_slot=-1;
    assert(issue(58,20,buf,58)==-EOPNOTSUPP);
    assert(!allocated&&!retained&&ev.fd_role==NV_RS_FD_ROLE_FRESH);
    card.heads[0].vblank_irq_slot=0;
    fail_out=1;
    assert(issue(58,20,buf,58)==-EFAULT && !allocated&&!retained);
    fail_out=0;
    blocked=1;
    assert(issue(58,20,buf,58)==-EINVAL && !allocated&&!retained);
    blocked=0;
    ev.fd_role=NV_RS_FD_ROLE_CLIENT;
    assert(issue(58,20,buf,58)==-EINVAL && !retained);
    ev.fd_role=NV_RS_FD_ROLE_FRESH;
    buf[3]=99;
    assert(issue(58,20,buf,58)==-EBADF);
    buf[3]=7;
    /* Slot installed, no armed interrupt. No fresh sequence in 500 ms. */
    assert(issue(58,20,buf,58)==0 && !pushed && retained==1);
    for(int i=0;i<30;i++)kms_vblank_work_fn(&card.heads[0].vblank_work);
    assert(!readable() && retained==1 && !pushed);
    assert(issue(58,20,buf,58)==0 && retained==2);
    fire(1);
    assert(!readable() && retained==2);
    fire(0);
    assert(readable() && retained==0 && !allocated && ev.event_wq==2);
    reset();
    /* The event descriptor is closed while outstanding. The waiter
       keeps its own reference until owner cleanup or an interrupt. */
    assert(!issue(58,20,buf,58));
    assert(!issue(58,20,buf,58));
    assert(retained==2);
    kms_cancel_vblank_waiters(&card,&client,1,false);
    assert(!allocated&&!retained&&!readable());
    reset();
    buf[2]=1;
    assert(!issue(58,20,buf,58));
    fire(0);
    assert(!readable());
    fire(1);
    assert(readable()&&!retained);
    reset();
    card.has_physical_connectors=false;
    assert(!issue(58,20,buf,58) && pushed);
    kms_vblank_work_fn(&card.heads[1].vblank_work);
    assert(readable()&&!retained);
    reset();
    nv_rs_kms_wq=0;
    assert(!issue(58,20,buf,58) && !pushed && retained==1);
    kms_cancel_vblank_waiters(&card,NULL,0,true);
    assert(!retained&&!allocated&&!readable());
    puts("PASS wrong 59, no edge, duplicate, roles, faults, cleanup, two heads, virtual, no queue");
}
int main(int argc,char **argv){
    if(argc>1 && !strcmp(argv[1],"fault")){
        assert(issue(59,20,(void *)(uintptr_t)1,59)==-EFAULT);
        assert(lines==1 && strstr(logline[0],"ret=-14\n"));
        return 0;
    }
    if(argc>1 && !strcmp(argv[1],"counterexample")){
        struct NvKmsNotifyVblankParams notify={0};
        notify.request.deviceHandle=1;
        notify.request.dispHandle=1;
        notify.request.head=0;
        notify.request.unicastEvent.fd=7;
        notify.reply.padding=0x5a5a5a5a;
        reset();
        /* This host variant routes wire 59 to the existing Notify.
         * Slot installed but no physical edge after registration. */
        assert(!issue(59,sizeof(notify),(u32 *)&notify,58));
        assert(!notify.reply.padding && retained==1 && !pushed && !readable());
        for(int i=0;i<30;i++)kms_vblank_work_fn(&card.heads[0].vblank_work);
        assert(!readable() && retained==1);
        assert(!issue(59,sizeof(notify),(u32 *)&notify,58) && retained==2);
        fire(1);
        assert(!readable() && retained==2);
        kms_cancel_vblank_waiters(&card,&client,1,false);
        assert(!retained && !allocated && !readable());
        puts("COUNTEREXAMPLE rerouted 59 accepted twice, no edge, no wake, cleanup released both");
        return 0;
    }
    matrix(argc>1);
    events();
    assert(lines==9);
    puts("PASS 9 first records and 9 x 513 full-buffer comparisons");
    return 0;
}
"""



def guards(root, tmp):
    """Compile the nine actual Rust pure validators and their FFI wrappers."""
    pure=(root/"src/nvidia/src/nvkms/mod.rs").read_text(encoding="utf-8")
    ffi=(root/"src/nvidia/kernel/modeset_ffi.rs").read_text(encoding="utf-8")
    def take(z,start):
        i=z.index(start)
        return z[i:z.index("\n}",i)+2]+"\n"
    body="#![no_std]\nextern crate self as nv_rs_core;\npub mod nvkms {\n"
    for name in ['EINVAL','MAX_HEADS_PER_DISP']:
        body+=re.search('^pub const '+name+': .*?;',pure,re.M)[0]+'\n'
    body+=take(pure,"const fn check_addr_and_size(")
    protos=[]
    for name in re.findall(r'#define (nv_rs_nvkms_validate_\w+)\(',MOCK):
        body+=take(pure,'pub const fn '+name.split('nv_rs_nvkms_')[1]+'(')
        proto=take(ffi,'pub extern "C" fn '+name+'(')
        protos.append('#[unsafe(no_mangle)]\n'+proto)
    assert len(protos)==9
    path=Path(tmp)/"guards.rs"
    path.write_text(body+"}\n"+''.join(protos),encoding="utf-8")
    obj=path.with_suffix(".o")
    subprocess.run([os.environ.get("RUSTC","rustc"),"--edition=2024","--crate-type=lib",
                    "-C","panic=abort","-C","codegen-units=1","-O","--emit=obj",str(path),
                    "-o",str(obj)],check=True,timeout=60)
    return obj


def replay(source,sdk,mutate=False):
    code=unit(source,sdk)
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/("wire.exe" if os.name=="nt" else "wire")
        cc=[os.getenv('CC','gcc'),'-std=gnu11','-m64','-O1','-Wall','-Werror','-D__linux__=1']
        if os.name=="nt":
            cc+=['-mno-ms-bitfields','-fno-ms-extensions']
        cc.extend('-I'+str(sdk/f) for f in INCLUDES)
        obj=guards(ROOT,tmp)
        driver=(ROOT/M).read_text(encoding="utf-8")
        for sym in re.findall(r'#define (nv_rs_nvkms_validate_\w+)\(',MOCK):
            signature=re.search('^extern int '+sym+r'\([^;]+;',driver,re.M)[0]
            code=re.sub(r'^#define '+sym+r'\(\.\.\.\) 0',lambda _:signature,code,flags=re.M)
        def build(body):
            subprocess.run(cc+['-x','c','-','-x','none',str(obj),'-o',str(exe)],input=body,text=True,timeout=60,check=True)
        def host(arg):
            return subprocess.run([exe,*arg],text=True,capture_output=True,timeout=8)
        build(code)
        for arg in [[],["nested"],["fault"]]:
            p=host(arg)
            assert p.returncode==0,(arg,p.stderr,p.stdout)
            if not arg:
                print(p.stdout.strip())
        # A different host executable only. This is a counterexample
        # to a bare renumbering. No alternative path goes into the driver.
        old='return nv_rs_modeset_set_fliplock_group(f, &p);'
        redirected='return f ? nv_rs_modeset_notify_vblank(f, &p) : nv_rs_modeset_set_fliplock_group(f, &p);'
        assert code.count(old)==1
        build(code.replace(old,redirected))
        p=host(["counterexample"])
        assert p.returncode==0,(p.stdout,p.stderr)
        print(p.stdout.strip())
        if mutate:
            for a,b in [
                ('p.cmd >= 56u','p.cmd > 56u'),
                ('p.cmd <= 64u','p.cmd < 64u'),
                ('"NVKMS_IOCTL_NOTIFY_VBLANK"','"NVKMS_IOCTL_SET_FLIPLOCK_GROUP"'),
                ('names[p.cmd - 56u]', 'names[0]'),
                ('comm, p.size, result);','comm, p.size, 0L);'),
                ("comm[i] = '_';","comm[i] = 'Z';"),
                ('static unsigned long seen;', 'unsigned long seen = 0;'),
                ('return nv_rs_modeset_set_fliplock_group(f, &p);',
                 'return f ? nv_rs_modeset_notify_vblank(f, &p) : nv_rs_modeset_set_fliplock_group(f, &p);'),
                ('< cur_hw_seq)', '<= cur_hw_seq)'),
            ]:
                assert a in code,a
                build(code.replace(a,b,1))
                p=host([])
                assert p.returncode==1 and 'failed' in p.stderr,(a,p.stderr)
                print("caught",a)


class WireEvidence(unittest.TestCase):
    def test_extract(self):
        src=(ROOT/M).read_text(encoding="utf-8")
        self.assertIn("display_cmd wire=",src,"wire evidence absent")
        self.assertIn('test_and_set_bit(p.cmd - 56u, &seen)',src)
        ioctl = function(src, 'nv_rs_modeset_ioctl')
        self.assertRegex(ioctl, r'if\s*\(p.cmd >= 56u && p.cmd <= 64u\)\s*'
                                 r'return nv_rs_modeset_display_cmd\(f, p\);')
        self.assertNotIn('stock_display_commands',src)
        helper=function(src,'nv_rs_modeset_display_cmd')
        self.assertLess(helper.index('test_and_set_bit'),helper.index('nv_rs_modeset_dispatch('))
        self.assertIn('.compat_ioctl',src)
        self.assertIn('compat_ptr_ioctl',src)
        self.assertNotIn("copy_from_user",helper)
        self.assertNotIn("copy_to_user",helper)

    @unittest.skipUnless(os.environ.get("NV580_ROOT"),"provide NV580_ROOT")
    def test_host(self):
        replay((ROOT/M).read_text(encoding="utf-8"),Path(os.environ['NV580_ROOT']).resolve())


if __name__=="__main__":
    if len(sys.argv)>1 and sys.argv[1]=="--headers":
        replay((ROOT/M).read_text(encoding="utf-8"),Path(sys.argv[2]).resolve(),"--mutate" in sys.argv[3:])
    else:
        unittest.main()
