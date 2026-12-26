"""Host-only register replay. Extract actual driver functions into a temporary Rust executable."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
EVENTS = ROOT / "src/nvidia/kernel/ga10x_events.rs"
GPU = ROOT / "src/nvidia/src/gpu"


def item(src, key):
    """The selected Rust functions, structs and impls have column-zero end braces."""
    i = src.index(key)
    return src[i:src.index("\n}", i)+2]


def host(src):
    chip = (GPU / "chip_arch.rs").read_text(encoding="utf-8")
    # Keep the actual architecture gates and hardware writes. Device discovery is out of scope.
    family = "#[derive(Clone,Copy)]\n" + item(chip, "pub enum ArchFamily {")
    methods = chip[chip.index("    pub const fn uses_config_space_msi_rearm("):chip.index("\n}", chip.index("    pub const fn uses_config_space_msi_rearm("))]
    policy = "#[derive(Clone,Copy,Default)]\n" + item(chip, "pub struct GspSingleMsiPolicy {")
    policy += "\n" + item(chip, "impl GspSingleMsiPolicy {")
    i=policy.index("    pub const fn for_boot_id(")
    policy=policy[:i]+policy[policy.index("    pub const fn with_single_msi("):]
    top = chip[chip.index("pub const GA10X_INTR_LEAF0:"):chip.index("pub fn execute_ga10x_top")]
    top += item(chip, "pub fn execute_ga10x_top")
    methods_e = src[src.index("impl Events {"):src.index("\n    }", src.index("    fn recompute_leaves("))+6]
    events = src[src.index("struct EventsTopBus<"):src.index('unsafe extern "C" fn ga10x_thread')]
    consts = "\n".join(re.findall(r"^(?:pub\(crate\) )?const \w+: (?:u32|usize) = [^;\n]+;",src,re.M))
    init = src[src.index("const GSP_EVENT_EMPTY:"):src.index("\n});",src.index("const GSP_EVENT_EMPTY:"))+4]
    # Run the existing pure source checks that directly read this file too.
    fw = (GPU / "ga10x_gsp.rs").read_text(encoding="utf-8")
    check = fw[fw.index('    fn ga10x_events_take_msix_then_msi_then_intx()'.strip()):].split('\n    }')[0]+'\n}'
    check = check.replace('include_str!("../../kernel/ga10x_events.rs")', 'include_str!("events.rs")')
    check = check.replace('include_str!("../../../../kernel-open/nvidia/irq_adapter.c")','include_str!("adapter.c")')
    # Keep both table profiles from the existing test, excluding the unrelated ABI server.
    check += "\n" + item(src,"fn run_ga10x_thread_dispatch(")
    test_thread = "fn ga10x_thread_dispatches_modeset_before_on_retry_and_after_post("
    check += "\nuse std::cell::RefCell;\n"+item(src,test_thread).split("\n    }")[0]+"\n}"
    resolve = "fn disp_low_engine_idx_resolves_r580_and_gmcapi_r620("
    table = item(fw,resolve).split("        assert_eq!(intr_kernel_table_param_size(false)")[0]
    assert "let t_580" in table and "let t_620" in table
    check += "\n" + table + "\n}"
    check += "\nfn table_guard(){\n"+fw[fw.index('let events_src = include_str!("../../kernel/ga10x_events.rs");'):].split("\n    }")[0].replace('include_str!("../../kernel/ga10x_events.rs")','include_str!("events.rs")')+"\n}"
    check += "\n"+fw[fw.index("pub const MC_ENGINE_IDX_DISP:"):fw.index("pub const fn mc_engine_idx_disp_low(")]
    check += "\n"+item(fw,"pub const fn mc_engine_idx_disp_low(")+"\n"+item(fw,"pub fn resolve_disp_stall_vector(")
    check += "\n"+fw[fw.index("pub fn rd16("):fw.index("pub fn rd64(")]
    check += "\n"+fw[fw.index("pub fn wr16("):fw.index("\n}",fw.index("pub fn wr32("))+2]
    le=(GPU.parent/"le.rs").read_text(encoding="utf-8")
    check += "\nmod le {"+item(le,"pub(crate) mod get {")+"}\n"
    def depth(file):
        text = (EVENTS.parent/file).read_text(encoding="utf-8")
        i = text.index("    pub(crate) fn posted_depth(")
        return text[i:text.index("\n    }",i)+6]
    return "\n".join([HEADER, "impl Firmware {", depth("ga10x_gsp.rs"), "}",
        "impl Ga10xGpu {", depth("ga10x.rs"), "}", family, "impl ArchFamily {", methods, "}", policy, top, consts,
        item(src, "pub(crate) struct Events {"), init, methods_e+"}",events,
        item(src,'unsafe extern "C" fn ga10x_unmask('), item(src,'pub(crate) fn arm('),
        item(src,'unsafe extern "C" fn event_snapshot('),
        item(src,'pub(crate) fn set_vblank_intr('), check, RUN])


HEADER = r"""
#![allow(dead_code,unexpected_cfgs)]
use core::{ffi::c_void,sync::atomic::*};
use std::collections::BTreeMap;
type Result<T> = std::result::Result<T,Error>;
#[derive(Debug)]
enum Error{Truncated}
const NONE:u32=0;
struct KcbQueue<const N:usize>;
impl<const N:usize> KcbQueue<N>{
    const fn new()->Self{Self}
    fn start(&self){}
}
struct Ga10xGpu { ev:Events, gpu_id:u32, pci:*mut c_void, gsp:*mut Firmware }
struct Firmware { posted_count:u16, posted_spill:(Vec<u8>,), posted_spill_head:usize }

#[derive(Default)]
struct Model {
    first:Vec<(u32,bool,u64)>,
    words:BTreeMap<u32,u32>, writes:Vec<(u32,u32)>, reads:Vec<u32>,
    logs:Vec<[u64;4]>, rc:i32, ready:bool, pulses:usize,
}
fn rd(pci:*mut c_void,a:u32)->u32{
    let m=unsafe{&mut *pci.cast::<Model>()};
    m.reads.push(a);
    *m.words.get(&a).unwrap_or(&0)
}
fn wr(pci:*mut c_void,a:u32,v:u32){
    let m=unsafe{&mut *pci.cast::<Model>()};
    m.writes.push((a,v));
    if a==GSP_INTR_RETRIGGER {
        assert!(m.ready);
        m.pulses+=1;
        if m.words[&GSP_IRQSTAT]&0x50!=0 { m.words.insert(GA10X_INTR_LEAF0,1<<3); }
    }
    if a==GSP_IRQSCLR { *m.words.entry(GSP_IRQSTAT).or_default() &= !v; }
    if a==GA10X_INTR_LEAF0 { *m.words.entry(a).or_default() &= !v; }
}
fn fast_post_nonstall(_:u32,bits:u32)->u32{bits}
mod ga10x_gsp {
    use super::*;
    pub fn note(p:*mut c_void,what:&[u8],a:u64,b:u64,c:u64,d:u64){
        if what.starts_with(b"events: masked") {
            assert_eq!(what.last(),Some(&0));
            unsafe{(*p.cast::<Model>()).logs.push([a,b,c,d])};
        }
    }
}
unsafe fn nv_rs_irq_first_enable(ctx:*mut c_void, stat:u32, pulse:bool, depth:u64,
    snapshot:unsafe extern "C" fn(*mut c_void,*mut u64)) {
    let mut values=[0;8];
    unsafe{snapshot(ctx,values.as_mut_ptr())};
    if depth==7 {assert_eq!(values,[1,2,3,4,5,6,7,8]);}
    let pci=unsafe{(*ctx.cast::<Events>()).pci};
    unsafe{(*pci.cast::<Model>()).first.push((stat,pulse,depth))};
}
unsafe fn nv_rs_irq_arm(ctx:*mut c_void)->i32 {
    let pci=unsafe{(*ctx.cast::<Events>()).pci};
    let rc=unsafe{(*pci.cast::<Model>()).rc};
    if rc!=0{return rc}
    let ret=unsafe{ga10x_unmask(ctx)};
    unsafe{(*pci.cast::<Model>()).ready=true};
    ret
}
"""
RUN = r"""
fn setup(m:&mut Model,vector:u32,family:ArchFamily)->Box<Ga10xGpu>{
    let p=std::ptr::from_mut(m).cast::<c_void>();
    let mut gpu=Box::new(Ga10xGpu{ev:GSP_EVENT_EMPTY.into_inner(),gpu_id:7,pci:p,gsp:std::ptr::null_mut()});
    let e=&mut gpu.ev;
    e.pci=p;
    e.vec[SLOT_GSP]=vector;
    e.vec[SLOT_DISP]=5;
    e.vec[0]=6;
    e.recompute_leaves();
    e.msi_policy=GspSingleMsiPolicy::for_arch(Some(family)).with_single_msi(true);
    let ctx=std::ptr::from_mut(e).cast();
    e.irq.store(ctx,Ordering::Release);
    gpu
}
fn service(g:&mut Ga10xGpu)->u32{
    unsafe{ga10x_top(std::ptr::from_mut(&mut g.ev).cast(),0)}
}
fn boot(){
    for (status,slot,arch,rc,pulse) in [
        (0x40,3,ArchFamily::Blackwell2,0,1),
        (0x10,3,ArchFamily::Blackwell2,0,1),
        (0x51,3,ArchFamily::Blackwell2,0,1),
        (0,3,ArchFamily::Blackwell2,0,0),
        (0x80,3,ArchFamily::Blackwell2,0,0),
        (0x40,u32::MAX,ArchFamily::Blackwell2,0,0),
        (u32::MAX,3,ArchFamily::Blackwell2,0,0),
        (0x40,3,ArchFamily::Turing,0,0),
        (0x40,3,ArchFamily::Blackwell2,-5,0),
    ] {
        let mut m=Model::default();
        m.rc=rc;
        m.words.insert(GSP_IRQSTAT,status);
        let mut g=setup(&mut m,slot,arch);
        g.ev.irqs.store(1,Ordering::Relaxed);
        g.ev.seen[0].store(2,Ordering::Relaxed);
        g.ev.posts.store(3,Ordering::Relaxed);
        g.ev.busy.store(4,Ordering::Relaxed);
        g.ev.seen[SLOT_GSP].store(5,Ordering::Relaxed);
        g.ev.seen[SLOT_DISP].store(6,Ordering::Relaxed);
        g.ev.unhandled_gsp.store(7,Ordering::Relaxed);
        g.ev.unhandled_disp.store(8,Ordering::Relaxed);
        let mut fw=Firmware{posted_count:5,posted_spill:(vec![0;4],),posted_spill_head:2};
        if status!=0 {g.gsp=&mut fw;}
        arm(&mut g);
        assert_eq!(m.pulses,pulse,"pending status {status:x}, slot {slot}, rc {rc}");
        if rc==0 { assert_eq!(m.reads.iter().filter(|a|**a==GSP_IRQSTAT).count(), (slot!=u32::MAX) as usize); }
        assert_eq!(m.words[&GSP_IRQSTAT],status);
        assert_eq!(g.ev.armed.load(Ordering::Acquire),rc==0);
        let trace=m.writes.clone();
        let reads=m.reads.len();
        arm(&mut g);
        assert_eq!(m.writes,trace);
        println!("boot writes {status:x} {slot} {trace:?}");
        let pending=if slot==u32::MAX {u32::MAX} else {status};
        let expected=if rc==0 {vec![(pending,pulse==1,if status==0 {0} else {7})]} else {vec![]};
        assert_eq!(m.first,expected);
        if rc==0 {assert_eq!(m.reads.len(),reads)}
        if pulse==1 {
            assert_eq!(trace,[(0xb81000,104),(0xb81200,104),(0xb81608,1),
                              (0x611f34,1),(GSP_INTR_RETRIGGER,1)]);
            assert_eq!(service(&mut g),GA10X_IRQ_WAKE_THREAD);
            assert_eq!(m.words[&GSP_IRQSTAT],status & !0x50);
            assert_eq!(g.ev.pending.load(Ordering::Relaxed),1<<SLOT_GSP);
        }
    }
    let mut m=Model::default();
    let mut g=setup(&mut m,3,ArchFamily::Blackwell2);
    g.ev.irq.store(std::ptr::null_mut(),Ordering::Release);
    arm(&mut g);
    assert!(m.writes.is_empty() && m.reads.is_empty());
    for arch in [ArchFamily::Turing,ArchFamily::Blackwell2] {
        let mut m=Model::default();
        let mut g=setup(&mut m,3,arch);
        arm(&mut g);
        m.words.insert(GSP_IRQSTAT,0x40);
        arm(&mut g);
        assert_eq!(m.pulses,0);
    }
    let mut m=Model::default();
    let mut g=setup(&mut m,3,ArchFamily::Blackwell2);
    m.rc=-5;
    m.words.insert(GSP_IRQSTAT,0x40);
    arm(&mut g);
    assert!(!g.ev.on.load(Ordering::Acquire) && !m.ready && m.pulses==0);
    m.rc=0;
    arm(&mut g);
    assert!(g.ev.armed.load(Ordering::Acquire) && m.pulses==1);
    assert_eq!(g.ev.unhandled_gsp.load(Ordering::Relaxed),0);
    println!("pending, HALT, mixed, clear, unrelated, no vector, all ones, policy off, failed, second and null arm passed");
}
fn healthy(){
    let mut m=Model::default();
    m.words.insert(GSP_IRQSTAT,0);
    let mut g=setup(&mut m,3,ArchFamily::Blackwell2);
    arm(&mut g);
    let mut want=vec![(0xb81000,104),(0xb81200,104),(0xb81608,1),(0x611f34,1)];
    assert_eq!(m.writes,want);
    m.words.insert(GSP_IRQSTAT,0x40);
    m.words.insert(GA10X_INTR_LEAF0,0x68);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE,2);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE+4,2);
    assert_eq!(service(&mut g),GA10X_IRQ_WAKE_THREAD);
    want.extend([(0xb81000,0x68),(0x110004,0x40),(0x1103e8,1),
                 (0x611800,2),(0x611804,2),(0x611f34,1),(0xb81610,1),(0xb81608,1)]);
    assert_eq!(m.writes,want);
    assert_eq!(g.ev.vblank_pending.load(Ordering::Relaxed),3);
    assert!(m.logs.is_empty());
    println!("healthy {:?}",m.writes);
    let mut expected=Vec::new();
    m.writes.clear();
    for h in 0..2 {
        set_vblank_intr(&mut g,h,true);
        expected.extend([(0x611800+4*h,2),(0x611ef0+4*h,2),
                         (0xb81000,32),(0xb81200,32),(0x611f34,1)]);
    }
    set_vblank_intr(&mut g,0,false);
    expected.push((0x611ef0,0));
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE,0);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE+4,0);
    m.words.insert(PDISP_EVT_DISPATCH,0x300);
    m.words.insert(PDISP_EVT_STAT_AWAKEN_WIN,4);
    m.words.insert(PDISP_EVT_STAT_AWAKEN_OTHER,1);
    m.words.insert(PDISP_EVT_EN_OTHER,0x04000000);
    m.words.insert(PDISP_EVT_STAT_WIN_SEM,2);
    m.words.insert(GA10X_INTR_LEAF0,32);
    service(&mut g);
    expected.extend([(0xb81000,32),(0x611858,4),(0x61185c,1),(0x611868,2),
                     (0x611f34,1),(0xb81610,1),(0xb81608,1)]);
    assert_eq!(m.writes,expected);
    assert!(m.logs.is_empty());
    println!("heads and awaken {:?}",m.writes);
}

fn storm() {
    // IRQ leaf seen, but source no longer asserted at this register read.
    let mut m=Model::default();
    let mut g=setup(&mut m,3,ArchFamily::Blackwell2);
    arm(&mut g);
    m.words.insert(GSP_IRQSTAT,u32::MAX);
    for _ in 0..10 { m.words.insert(GA10X_INTR_LEAF0,8); service(&mut g); }
    assert!(m.logs.is_empty());
    assert_eq!(g.ev.unhandled_gsp.load(Ordering::Relaxed),0);
    for _ in 0..7 {
        m.words.insert(GSP_IRQSTAT,2);
        m.words.insert(GA10X_INTR_LEAF0,8);
        service(&mut g);
    }
    assert!(m.logs.is_empty());
    m.words.insert(GSP_IRQSTAT,0x40);
    m.words.insert(GA10X_INTR_LEAF0,8);
    service(&mut g);
    assert_eq!(g.ev.unhandled_gsp.load(Ordering::Relaxed),0);
    m.words.insert(GSP_IRQSTAT,2);
    for i in 1..=12 {
        m.words.insert(GA10X_INTR_LEAF0,8);
        service(&mut g);
        assert_eq!(m.logs.len(),usize::from(i>=8),"GSP miss {i}");
        assert_eq!(m.writes.iter().filter(|w|**w==(0xb81400,8)).count(),if i<8 {0}else{i-7});
    }
    assert_eq!(m.logs,vec![[11,8,2,3]]);
    arm(&mut g);
    assert_eq!(m.writes.iter().filter(|w|**w==(0xb81200,104)).count(),1);
    // Two heads share DISP. A recognized second-head tick breaks the streak.
    m.words.insert(PDISP_EVT_DISPATCH,0x20);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE,0x100);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE+4,0x800);
    for _ in 0..7 { m.words.insert(GA10X_INTR_LEAF0,32); service(&mut g); }
    assert_eq!(m.logs.len(),1);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE+4,2);
    m.words.insert(GA10X_INTR_LEAF0,32);
    service(&mut g);
    assert_eq!(g.ev.unhandled_disp.load(Ordering::Relaxed),0);
    m.words.insert(PDISP_HEAD_TIMING_STAT_BASE+4,0x800);
    for round in 0..2 {
        let start=m.writes.len();
        for i in 1..=8 {
            m.words.insert(GA10X_INTR_LEAF0,32);
            service(&mut g);
            assert_eq!(m.logs.len(),if round==0 && i<8 {1}else{2},"display miss {i}");
        }
        let writes=&m.writes[start..];
        assert_eq!(writes.iter().filter(|w|**w==(0xb81400,32)).count(),1);
        assert_eq!(writes.iter().filter(|w|**w==(0x611f34,1)).count(),7);
        if round==0 {
            set_vblank_intr(&mut g,1,true);
            assert!(m.writes.ends_with(&[(0xb81000,32),(0xb81200,32),(0x611f34,1)]));
        }
    }
    assert_eq!(m.logs[1],[12,8,0x20,0x80000000100]);
    // The mask holds even if attempts continue. One budget per device.
    let mut other=Model::default();
    let mut second=setup(&mut other,3,ArchFamily::Blackwell2);
    arm(&mut second);
    for _ in 1..=8 {other.words.insert(GA10X_INTR_LEAF0,8);service(&mut second);}
    assert_eq!(other.logs,vec![[11,8,0,3]]);
    println!("mask slot, misses, raw status, detail: {:?}. No duplicate on re-enable",m.logs);
}
fn main(){
    ga10x_events_take_msix_then_msi_then_intx();
    table_guard();
    ga10x_thread_dispatches_modeset_before_on_retry_and_after_post();
    disp_low_engine_idx_resolves_r580_and_gmcapi_r620();
    println!("existing E IRQ dispatch, adapter lock and display routing assertions passed");
    healthy();
    if std::env::args().nth(1).as_deref()!=Some("trace"){boot();storm();}
}
"""


def replay(src,case="all"):
    with tempfile.TemporaryDirectory() as name:
        tmp=Path(name)
        (tmp/"events.rs").write_text(src,encoding="utf8")
        (tmp/"adapter.c").write_bytes((ROOT/"kernel-open/nvidia/irq_adapter.c").read_bytes())
        out=tmp/("irq.exe" if os.name=="nt" else "irq")
        cmd=[os.environ.get("RUSTC","rustc"),"--edition=2024","-C","opt-level=0","-C","codegen-units=1"]
        if os.name=="nt":cmd+=["--target","x86_64-pc-windows-gnu","-C","linker=gcc"]
        (tmp/"host.rs").write_text(host(src),encoding="utf-8")
        subprocess.run(cmd+["host.rs","-o",str(out)],cwd=tmp,check=True,timeout=60)
        result=subprocess.run([out,case],capture_output=True,text=True,timeout=5)
        if result.returncode:
            raise AssertionError(result.stdout+result.stderr)
        print(result.stdout,end="")


def test_irq_delivery():
    replay(EVENTS.read_text(encoding="utf-8"))


if __name__=="__main__":
    import sys
    replay(EVENTS.read_text(encoding="utf8"),*sys.argv[1:])
