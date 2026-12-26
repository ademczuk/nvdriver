#!/usr/bin/env python3
"""Host contract for C9+ Window scanout backing.

Blackwell C9/CA Window channels use a 64-bit physical surface descriptor.  The
GB202 Window channel rejects PCI/PCI_COHERENT system-memory targets, so fbdev
and same-device GBM reimports must retain resolved VRAM provenance and the
Window path must refuse every other backing before it emits 0x0670.
"""
import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
DRM = ROOT / "kernel-open/nvidia-drm/nvidia_rs_drm.c"
MODESET = ROOT / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
PUSHBUF = ROOT / "src/nvidia/src/gpu/nvdisp_pushbuf.rs"


def section(source, start, end):
    begin = source.find(start)
    assert begin >= 0, f"{start!r} not found"
    finish = source.find(end, begin)
    assert finish >= 0, f"{end!r} after {start!r} not found"
    return source[begin:finish]


class C9ScanoutVram(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.drm = DRM.read_text()
        cls.modeset = MODESET.read_text()
        cls.pushbuf = PUSHBUF.read_text()
        cls.dumb_create = section(
            cls.drm,
            "static int nv_rs_dumb_create(",
            "/*\n * The helper callbacks below receive the atomic state container,",
        )
        cls.vmap = section(
            cls.drm,
            "static int nv_rs_gem_vmap(",
            "static void nv_rs_gem_vunmap(",
        )
        cls.commit = section(
            cls.modeset,
            "static int kms_hw_commit_head(",
            "static int kms_move_cursor(",
        )

    def test_c9_internal_fbdev_allocates_vram_not_forced_sysmem(self):
        self.assertRegex(
            self.dumb_create,
            r"c9_fbdev = in_kernel_client &&\s*"
            r"nv_dev->caps\.window_channel_class >= 0xc97eU;",
        )
        self.assertRegex(
            self.dumb_create,
            r"alloc_flags = in_kernel_client && !c9_fbdev \?\s*"
            r"NV_RS_KMS_ALLOC_FORCE_SYSMEM : 0U;",
        )
        self.assertIn("!nv_gem->kms_mem->is_vidmem || !nv_gem->kms_mem->bar1_phys",
                      self.dumb_create)
        self.assertIn("refusing C9+ fbdev sysmem fallback", self.dumb_create)
        self.assertIn("nv_gem->fbdev_vram_vmap = true;", self.dumb_create)

    def test_only_c9_fbdev_can_vmap_vidmem_and_it_observes_revocation(self):
        narrow = self.vmap.find("if (!nv_gem->fbdev_vram_vmap)")
        map_call = self.vmap.find("ioremap_wc(mem->bar1_phys, mem->size)")
        self.assertGreaterEqual(narrow, 0)
        self.assertGreater(map_call, narrow)
        self.assertIn("mutex_lock(&mem->bar1_lock);", self.vmap)
        self.assertIn("mem->bar1_revoked || !mem->bar1_phys", self.vmap)
        self.assertIn("iosys_map_set_vaddr_iomem", self.vmap)

    def test_c9_window_rejects_non_vram_before_surface_methods(self):
        guard = self.commit.find("c9_vram_surface =")
        lo_method = self.commit.find("NVDISP_WIN_SET_SURF_LO_ISO0")
        self.assertGreaterEqual(guard, 0)
        self.assertGreater(lo_method, guard)
        self.assertIn("scanout_vram_valid", self.commit[guard:lo_method])
        self.assertIn("pr_err_ratelimited", self.commit[guard:lo_method])
        self.assertIn("TARGET_PHYSICAL_NVM is required", self.commit[guard:lo_method])
        self.assertNotIn("addr == 0ULL", self.commit[guard:lo_method])

        window_emit = section(
            self.commit,
            "if (c9_window) {",
            "} else if (commit->primary_mem && commit->primary_mem->rm_ctxdma_handle != 0)",
        )
        self.assertIn("NVDISP_C9_ADDR_APERTURE_VIDMEM", window_emit)
        self.assertNotIn("NVDISP_C9_ADDR_APERTURE_SYSMEM_COH", window_emit)

    def test_c9_sysmem_aperture_remains_limited_to_core_notifier(self):
        window_emit = section(
            self.commit,
            "if (c9_window) {",
            "} else if (commit->primary_mem && commit->primary_mem->rm_ctxdma_handle != 0)",
        )
        self.assertNotIn("NVDISP_C9_ADDR_APERTURE_SYSMEM_COH", window_emit)
        notifier = section(
            self.modeset,
            "NVDISP_CORE_SET_NOTIFIER_ADDR_HI",
            "NVDISP_CORE_WIN_ROTATED_FMT_BOUNDS_OFF",
        )
        self.assertIn("NVDISP_C9_ADDR_APERTURE_SYSMEM_COH", notifier)

    def test_rust_window_encoder_refuses_c9_system_memory_targets(self):
        encoder = section(
            self.pushbuf,
            "pub fn set_iso_surface_addr_0(",
            "    /// Encodes `WIN_UPDATE`",
        )
        self.assertIn("C9_ADDR_LO_APERTURE_VIDMEM", encoder)
        self.assertIn("PushBufError::UnsupportedC9WindowAperture", encoder)

    def test_same_device_vidmem_dma_buf_returns_to_primary_mem(self):
        self.assertIn("static const struct dma_buf_ops nv_rs_vidmem_dmabuf_ops", self.drm)
        self.assertRegex(
            self.drm,
            r"nv_fb->nv_gem->base\.import_attach->dmabuf->ops ==\s*"
            r"&nv_rs_vidmem_dmabuf_ops",
        )
        self.assertIn("commit.primary_mem = src_gem->kms_mem;", self.drm)


if __name__ == "__main__":
    unittest.main()
