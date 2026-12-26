"""Offline PRIME test. Exercise driver callbacks, model only the kernel edges."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("W4_ROOT", Path(__file__).resolve().parents[2]))
SOURCE = ROOT / "kernel-open/nvidia-drm/nvidia_rs_drm.c"


def function(text, name):
    m = re.search(r"^static [^;{\n]*\b" + name + r"\([^;{]*?\n\{.*?^\}", text, re.S | re.M)
    if not m:
        raise AssertionError("missing " + name)
    return m.group()


HEADER = r"""
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %s\n",#x); exit(1); } } while(0)
#define ERR_PTR(n) ((void *)(intptr_t)(n))
#define BAD(x) ((uintptr_t)(x) >= (uintptr_t)-4095)
#define READ_ONCE(x) (x)
#define IS_ERR_OR_NULL(x) (!(x) || BAD(x))
#define xchg(p,x) __atomic_exchange_n(p,x,__ATOMIC_SEQ_CST)
static int sleep_refs;
static bool nv_rs_sleep_get(void) { sleep_refs++; return true; }
static void nv_rs_sleep_put(void) { CHECK(sleep_refs>0); sleep_refs--; }
#define GFP_KERNEL 0
#define DMA_ATTR_SKIP_CPU_SYNC 0
#define DEFINE_DMA_BUF_EXPORT_INFO(x) struct dma_buf x = {0}
#define kzalloc(n,g) calloc(1,n)
#define kfree(p) free(p)
#define kvfree(p) free(p)
#define dma_unmap_sgtable(...) ((void)0)
#define mutex_destroy(...) ((void)0)
#define unpin_user_pages(...) ((void)0)
#define atomic64_sub(...) ((void)0)
#define mmdrop(...) ((void)0)
#define nv_rs_prime_fence_unmap_bar1(...) ((void)0)
enum dma_data_direction { DMA_BIDIRECTIONAL };
typedef unsigned long dma_addr_t;
struct scatterlist { dma_addr_t addr; unsigned int len; };
struct sg_table { struct scatterlist *sgl; };
#define sg_set_page(...) ((void)0)
#define sg_dma_address(s) ((s)->addr)
#define sg_dma_len(s) ((s)->len)
#define sg_alloc_table(s,n,g) (((s)->sgl=calloc(n,sizeof(struct scatterlist)))?0:-ENOMEM)
#define sg_free_table(s) free((s)->sgl)
static int maps, unmaps, foreign_calls, frees, detaches, devrefs, active;
static int dma_mapping_error(void *dev, dma_addr_t p) { return !dev || !p; }
#define dma_map_resource(dev,p,n,d,a) (maps++, (p))
#define dma_unmap_resource(dev,p,n,d,a) do { CHECK((n)==8192); unmaps++; } while(0)
struct drm_device { void *dev_private; int dead; };
struct nv_rs_drm_device { struct drm_device *dev; void *kms_dev, *pdev; bool removing; };
struct nv_rs_kms_memory {
    bool is_vidmem, bar1_revoked;
    unsigned long bar1_phys;
    int bar1_lock, block_linear, compressible;
};
struct dma_buf { const void *ops; size_t size; int flags; void *resv,*priv; };
struct dma_buf_attachment { struct dma_buf *dmabuf; void *dev; };
struct drm_gem_object {
    struct drm_device *dev; const void *funcs; size_t size; int refs;
    void *resv; struct dma_buf_attachment *import_attach;
};
enum { NV_RS_GEM_NVKMS, NV_RS_GEM_DMABUF, NV_RS_GEM_USERMEMORY,
       NV_RS_GEM_FENCE_CTX, NV_RS_GEM_PRIME_FENCE_CTX };
struct nv_rs_gem_object {
    struct drm_gem_object base; struct nv_rs_drm_device *nv_dev; int kind;
    struct nv_rs_kms_memory *kms_mem; bool fbdev_vram_vmap, sleep_import;
    struct sg_table *import_sgt, *fbdev_sgt;
    void *semsurf,*user_pages,*pinned_mm;
};
static const int nv_rs_gem_object_funcs=1,nv_rs_vidmem_dmabuf_ops=2,other_ops=3;
#define to_nv_gem(obj) ((struct nv_rs_gem_object *)(obj))
#define to_nv_drm_dev(dev) ((struct nv_rs_drm_device *)(dev)->dev_private)
static void mutex_lock(int *p){CHECK((*p)++==0);}
static void mutex_unlock(int *p){CHECK(--(*p)==0);}
static bool drm_dev_enter(struct drm_device *d,int *i){if(d->dead)return false;*i=7;active++;return true;}
static void drm_dev_exit(int i){CHECK(i==7 && --active==0);}
static void drm_dev_get(struct drm_device *d){CHECK(d);devrefs++;}
static void drm_dev_put(struct drm_device *d){CHECK(d && --devrefs>=0);}
static void drm_gem_object_get(struct drm_gem_object *o){CHECK(o->refs>0);o->refs++;}
static int drm_gem_object_init(struct drm_device *d,struct drm_gem_object *o,size_t n)
{ o->dev=d; o->size=n; o->refs=1; return 0; }
static void drm_gem_object_release(struct drm_gem_object *o){CHECK(!o->refs);}
static void nv_rs_gem_detach_bar1_revoker(struct nv_rs_gem_object *g){CHECK(g->kms_mem);detaches++;}
static void release_mem(void *d,struct nv_rs_kms_memory *m){CHECK(d && m && !m->bar1_lock); frees++;}
static struct { void (*free_memory)(void *,struct nv_rs_kms_memory *); void (*semsurf_destroy)(void *,void *); } nv_kms={release_mem,NULL};
static struct dma_buf *drm_gem_dmabuf_export(struct drm_device *d,struct dma_buf *info)
{
    struct dma_buf *b=malloc(sizeof(*b)); *b=*info;
    drm_gem_object_get(b->priv); drm_dev_get(d); return b;
}
static struct dma_buf *drm_gem_prime_export(struct drm_gem_object *o,int flags)
{
    struct dma_buf info={&other_ops,o->size,flags,o->resv,o};
    return drm_gem_dmabuf_export(o->dev,&info);
}
static struct drm_gem_object *drm_gem_prime_import(struct drm_device *,struct dma_buf *);
static void drm_prime_gem_destroy(struct drm_gem_object *,struct sg_table *);
"""
CASES = r"""
static void put(struct drm_gem_object *o)
{ CHECK(o->refs>0); if (!--o->refs) nv_rs_gem_free_object(o); }
static void close_buf(struct dma_buf *b)
{
    struct drm_gem_object *o=b->priv; struct drm_device *dev=o->dev;
    put(o); drm_dev_put(dev); free(b);
}
static struct drm_gem_object *drm_gem_prime_import(struct drm_device *dev,struct dma_buf *b)
{
    struct dma_buf_attachment *a=calloc(1,sizeof(*a));
    struct sg_table *sgt=NULL;
    foreign_calls++; a->dmabuf=b; a->dev=dev;
    if (b->ops==&nv_rs_vidmem_dmabuf_ops) {
        sgt=nv_rs_vidmem_map_dma_buf(a,DMA_BIDIRECTIONAL);
        if (BAD(sgt)) {free(a);return (void *)sgt;}
    }
    struct drm_gem_object *o=nv_rs_gem_prime_import_sg_table(dev,a,sgt);
    CHECK(!BAD(o)); o->import_attach=a; return o;
}
static void drm_prime_gem_destroy(struct drm_gem_object *o,struct sg_table *sgt)
{
    if(sgt) nv_rs_vidmem_unmap_dma_buf(o->import_attach,sgt,DMA_BIDIRECTIONAL);
    free(o->import_attach);
}
int main(void)
{
    struct drm_device dev={0},other={0};
    struct nv_rs_drm_device owner={&dev,&dev,NULL,false}, peer={&other,&other,NULL,false};
    dev.dev_private=&owner; other.dev_private=&peer;
    struct nv_rs_kms_memory mem={true,false,4096,0,1,1};
    struct nv_rs_gem_object *g=calloc(1,sizeof(*g));
    struct drm_gem_object *o=&g->base;
    drm_gem_object_init(&dev,o,8192); drm_dev_get(&dev);
    g->kind=NV_RS_GEM_NVKMS; g->kms_mem=&mem; g->nv_dev=&owner;
    o->funcs=&nv_rs_gem_object_funcs; o->resv=&mem;
    struct dma_buf *b=nv_rs_gem_prime_export(o,3);
    CHECK(!BAD(b) && b->size==8192 && b->flags==3 && b->resv==o->resv);
    put(o); /* Exporting client's last handle. DMA-BUF still owns a ref. */
    struct drm_gem_object *local=IMPORT(&dev,b);
    CHECK(local==o);
    CHECK(o->refs==2 && !o->import_attach && !maps && !foreign_calls);
    CHECK(to_nv_gem(local)->kind==NV_RS_GEM_NVKMS && local->size==8192);
    CHECK(to_nv_gem(local)->kms_mem==&mem && mem.block_linear==1 && mem.compressible==1);
    struct drm_gem_object *twice=IMPORT(&dev,b);
    CHECK(twice==local && o->refs==3);
    CHECK(sleep_refs==1);
    put(twice);
    struct drm_gem_object *far=IMPORT(&other,b);
    CHECK(!BAD(far) && far!=o && far->dev==&other && to_nv_gem(far)->kind==NV_RS_GEM_DMABUF);
    CHECK(foreign_calls==1 && maps==1 && far->size==8192 && !to_nv_gem(far)->kms_mem);
    CHECK(sleep_refs==2);
    put(far); CHECK(unmaps==1);
    struct dma_buf unknown={&other_ops,8192,0,NULL,NULL};
    far=IMPORT(&dev,&unknown);
    CHECK(!BAD(far) && to_nv_gem(far)->kind==NV_RS_GEM_DMABUF && foreign_calls==2);
    put(far);
    dev.dead=true; CHECK(BAD(IMPORT(&dev,b))); dev.dead=false;
    owner.removing=true; CHECK(BAD(IMPORT(&dev,b))); owner.removing=false;
    owner.kms_dev=NULL; CHECK(BAD(IMPORT(&dev,b))); owner.kms_dev=&dev;
    dev.dev_private=&peer; CHECK(BAD(IMPORT(&dev,b))); dev.dev_private=&owner;
    g->fbdev_vram_vmap=true; CHECK(BAD(nv_rs_gem_prime_export(o,0)));
    CHECK(BAD(IMPORT(&dev,b))); g->fbdev_vram_vmap=false;
    b->size--; CHECK(BAD(IMPORT(&dev,b))); b->size++;
    o->funcs=NULL; CHECK(BAD(IMPORT(&dev,b))); o->funcs=&nv_rs_gem_object_funcs;
    mem.bar1_phys=0; CHECK(BAD(IMPORT(&dev,b))); mem.bar1_phys=4096;
    mem.bar1_revoked=true;
    CHECK(BAD(IMPORT(&dev,b)));
    CHECK(BAD(IMPORT(&other,b)) && maps==1);
    CHECK(BAD(nv_rs_gem_prime_export(o,0)));
    mem.bar1_phys=0; CHECK(BAD(nv_rs_gem_prime_export(o,0)));
    CHECK(!active && !mem.bar1_lock && !frees && o->refs==2);
    close_buf(b); CHECK(!frees && local->refs==1);
    put(local); CHECK(frees==1 && detaches==1 && !devrefs);
    CHECK(!sleep_refs);
    puts("PASS local identity, layout, lifetime, foreign mapping, teardown and revoke");
    return 0;
}
"""


def probe(text):
    hook = re.search(r"^\s*\.gem_prime_import\s*=\s*(\w+)", text, re.M)
    names = ["nv_rs_gem_free_object", "nv_rs_vidmem_map_dma_buf",
             "nv_rs_vidmem_unmap_dma_buf", "nv_rs_gem_prime_export",
             "nv_rs_gem_prime_import_sg_table"]
    for field, name in zip(("free", "map_dma_buf", "unmap_dma_buf", "export",
                            "gem_prime_import_sg_table"), names):
        assert re.search(r"\." + field + r"\s*=\s*" + name + r"\b", text), field
    assert re.search(r"\.release\s*=\s*drm_gem_dmabuf_release", text)
    if hook:
        names.append(hook[1])
    program = "\n".join([HEADER, *(function(text, n) for n in names),
                         "#define IMPORT " + (hook[1] if hook else "drm_gem_prime_import"), CASES])
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "prime"
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                        "-x", "c", "-", "-o", str(exe)], input=program, text=True,
                       check=True, timeout=30)
        return subprocess.run([exe], capture_output=True, text=True, timeout=10)


class Prime(unittest.TestCase):
    def test_round_trip(self):
        result = probe(SOURCE.read_text())
        self.assertEqual(result.returncode, 0, result.stderr)
        print(result.stdout.strip())


if __name__ == "__main__":
    unittest.main()
