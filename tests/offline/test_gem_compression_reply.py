"""Run each KMS compression assignment and the DRM handle path with mock GEM objects."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2] / "kernel-open"


def extract(source, start):
    pos = source.index(start)
    return source[pos:source.index("\n}", pos) + 2]


class Compression(unittest.TestCase):
    def test_allocation(self):
        kms = (ROOT / "nvidia-modeset/nvidia_rs_modeset.c").read_text()
        drm = (ROOT / "nvidia-drm/nvidia_rs_drm.c").read_text()
        alloc = extract(kms, "static struct nv_rs_kms_memory *kms_alloc_memory(")
        stores = re.findall(r"entry->mem\.compressible\s*=\s*[^;]+;", alloc)
        self.assertEqual(len(stores), 3)
        ioctl = extract(drm, "static int nv_rs_ioctl_gem_alloc_nvkms_memory(")
        request = extract(drm, "struct drm_nvidia_gem_alloc_nvkms_memory_params {")
        self.assertIn("DRM_IOWR(DRM_COMMAND_BASE + DRM_NVIDIA_GEM_ALLOC_NVKMS_MEMORY,", drm)
        harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
struct drm_device { int id; };
struct drm_file { int id; };
struct nv_rs_drm_device { bool kms_dev; };
struct nv_rs_kms_memory { u8 compressible; };
struct entry { struct nv_rs_kms_memory mem; };
struct nv_rs_gem_object { int base; struct nv_rs_kms_memory *kms_mem; };
static struct nv_rs_drm_device card = {true};
static struct nv_rs_gem_object gem;
static struct entry store;
static int modeset = 1, failure, path, puts_count;
#define PAGE_SIZE 4096
#define to_nv_drm_dev(dev) (&card)
#define IS_ERR(g) (!(g))
#define PTR_ERR(g) (-ENOMEM)
static bool drm_dev_enter(struct drm_device *dev, int *i) { *i = 5; return true; }
static void drm_dev_exit(int i) { assert(i == 5); }
static int nv_rs_drm_validate_gem_alloc_nvkms(int on, u16 a, u32 b, u64 n, int pg, u64 *len)
{ *len = n; return 0; }
static int drm_gem_handle_create(struct drm_file *file, int *base, u32 *out)
{ *out = 42; return failure; }
static void drm_gem_object_put(int *base) { store.mem.compressible = 99; puts_count++; }
static void nv_rs_trace_layout_gem(struct nv_rs_kms_memory *m) { (void)m; }
static struct nv_rs_gem_object *nv_rs_gem_create_nvkms(struct nv_rs_drm_device *dev,
    u64 size, u8 blocks, u8 compressible, u32 flags)
{
    struct entry *entry = &store;
    store.mem.compressible = 99;
    switch (path) {
    STORES
    default: return NULL;
    }
    gem.kms_mem = &entry->mem;
    return &gem;
}
"""
        paths = "\n".join(f"case {i}: {stmt} break;" for i, stmt in enumerate(stores))
        cases = r"""
int main(void)
{
    struct drm_file file = {0};
    struct drm_device dev = {0};
    for (path = 0; path < 3; path++) {
        for (int request = 1; request >= 0; request--) {
            for (int fail = 0; fail <= 1; fail++) {
                struct drm_nvidia_gem_alloc_nvkms_memory_params p = {
                    .memory_size = 4096, .block_linear = 1, .compressible = request
                };
                puts_count = 0;
                failure = fail ? -ENOSPC : 0;
                assert(nv_rs_ioctl_gem_alloc_nvkms_memory(&dev, &p, &file) == failure);
                assert(puts_count == 1 && p.block_linear == 1);
                assert(p.compressible == (fail ? request : 0));
                if (!fail) assert(p.handle == 42);
            }
        }
        assert(nv_rs_gem_create_nvkms(&card, 4096, 1, 1, 0)->kms_mem->compressible == 0);
    }
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "reply"
            subprocess.run(["cc", "-std=c11", "-x", "c", "-", "-o", exe],
                           input=harness.replace("STORES", paths) + request + ";\n" + ioctl + cases,
                           text=True, check=True, timeout=30)
            subprocess.run([exe], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
