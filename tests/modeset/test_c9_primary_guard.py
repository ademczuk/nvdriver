#!/usr/bin/env python3
"""C9+ primary source contracts for both fbdev=0 and the VRAM console.

These host checks use the shipped source and descriptor constants. They do
not drive DRM ioctls, exercise kernel concurrency or emulate a GPU.
"""
import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def source(path):
    text = (ROOT / path).read_text(encoding="utf-8")
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


D = source("kernel-open/nvidia-drm/nvidia_rs_drm.c")
M = source("kernel-open/nvidia-modeset/nvidia_rs_modeset.c")
R = source("src/nvidia/src/gpu/nvdisp_pushbuf.rs")


def fn(src, name):
    match = re.search(rf"^[^;{{}}\n]*\b{name}\([^;{{}}]*\)\n\{{.*?^\}}", src, re.M | re.S)
    if not match:
        raise AssertionError(f"missing definition of {name}")
    return " ".join(match.group().split())


def ordered(body, *parts):
    pos = 0
    for part in parts:
        pos = body.index(part, pos) + len(part)


class PrimaryAdmission(unittest.TestCase):
    def test_test_only_rejects_before_swap_even_without_crtc_state(self):
        self.assertRegex(D, r"\.atomic_check\s*=\s*drm_atomic_helper_check,")
        self.assertRegex(D, r"\.atomic_check\s*=\s*nv_rs_plane_atomic_check,")
        plane = fn(D, "nv_rs_plane_atomic_check")
        ordered(plane, "DRM_PLANE_TYPE_PRIMARY", "window_channel_class >= 0xc97eU",
                "!new_state->crtc && !new_state->fb", "return 0;",
                "!new_state->crtc || !new_state->fb ||",
                "!nv_rs_c9_primary(nv_dev, to_nv_fb(new_state->fb), true)",
                "return -EINVAL;", "drm_atomic_get_new_crtc_state")
        self.assertNotIn("commit_head(", plane)

    def test_foreign_single_segment_is_not_vram(self):
        resolve = fn(D, "nv_rs_primary_source")
        ordered(resolve, "!src || src->nv_dev != nv_dev", "NV_RS_GEM_DMABUF",
                "dmabuf->ops == &nv_rs_vidmem_dmabuf_ops", "dmabuf->priv",
                "!obj || obj->dev != nv_dev->dev", "obj->funcs != &nv_rs_gem_object_funcs",
                "src = to_nv_gem(obj)", "src->kind != NV_RS_GEM_NVKMS",
                "src->nv_dev != nv_dev || !src->kms_mem", "return NULL;", "return src;")
        self.assertNotIn("sg_dma_address", resolve)

    def test_async_and_flush_recheck_the_checked_source(self):
        common = fn(D, "nv_rs_c9_primary")
        ordered(common, "smp_load_acquire", "!src && resolve", "nv_rs_primary_source(",
                "smp_store_release", "!nv_kms.scanout_vram_valid(")
        async_check = fn(D, "nv_rs_async_flip_fb_programmable")
        self.assertIn("nv_rs_c9_primary(nv_dev, afb, false)", async_check)
        self.assertNotIn("sg_dma_address", async_check)
        flush = fn(D, "nv_rs_crtc_atomic_flush")
        c9 = flush.split("window_channel_class >= 0xc97eU) {")[1].split("} else if")[0]
        ordered(c9, "nv_rs_c9_primary(nv_dev, nv_fb, false)", "commit_rc = -EINVAL;",
                "commit.primary_mem = src_gem->kms_mem;")
        self.assertNotIn("primary_dma_addr", c9)
        ordered(flush, "if (!commit_rc)", "nv_kms.commit_head(")

    def test_missing_sysmem_hint_revoke_and_unaligned_address_fail(self):
        predicate = fn(M, "kms_scanout_vram_valid")
        ordered(predicate, "mem && mem->is_vidmem && !mem->no_scanout &&",
                "->scanout_vram_valid &&", "!READ_ONCE(mem->bar1_revoked)",
                "offset < mem->size", "mem->vram_offset <= U64_MAX - (mem->size - 1)",
                "!((mem->vram_offset + offset) & 0xfULL)")
        self.assertNotRegex(predicate, r"(vram_offset|offset)\s*(?:!=|>)\s*0\b")
        commit = fn(M, "kms_hw_commit_head")
        ordered(commit, "!commit->primary_dma_addr &&", "kms_scanout_vram_valid(",
                "commit->fb_width || commit->fb_height", "!have_surface || !c9_vram_surface",
                "return -EINVAL;", "nvdisp_pb_make_room(win_ctrl")

    def test_bar_visibility_cannot_substitute_for_rm_resolution(self):
        ordered(fn(M, "kms_alloc_memory"), "query_rc = nv_rs_modeset_query_rm_mem(",
                "vram_off = qinfo.vram_offset;", "vram_size = qinfo.size;",
                "query_rc || vram_size < aligned_size", "bar1_ok = false;",
                "if (!bar1_ok)", "kms_rm_free_confirmed(", "entry->scanout_vram_valid = 1;")

    def test_enabled_descriptor_including_zero(self):
        def constant(name):
            return int(re.search(rf"#define\s+{name}\s+(0x[\da-fA-F]+)U", M)[1], 16)

        commit = fn(M, "kms_hw_commit_head")
        ordered(commit, "c9_window ? commit->primary_mem->vram_offset + commit->fb_offset",
                "kms_c9_pin_primary(", "NVDISP_WIN_SET_SIZE, wh", "if (c9_window) {",
                "((u32)(addr & ~0xfULL)) | (is_bl ? 0x2U : 0x0U) |",
                "NVDISP_C9_ADDR_APERTURE_VIDMEM | NVDISP_C9_ADDR_VALID;",
                "NVDISP_WIN_SET_SURF_HI_ISO0", "NVDISP_WIN_SET_SURF_LO_ISO0, lo")
        self.assertNotIn("NVDISP_C9_ADDR_APERTURE_SYSMEM_COH", commit)
        bits = constant("NVDISP_C9_ADDR_APERTURE_VIDMEM") | constant("NVDISP_C9_ADDR_VALID")
        for addr in (0, 0x10, 0xf8000000, 0x100000000, 0x212345600):
            for layout, nibble in ((0, 5), (2, 7)):
                lo = (addr & 0xfffffff0) | layout | bits
                self.assertEqual(lo & 15, nibble)
                self.assertEqual((addr >> 32) << 32 | (lo & ~15), addr)

    def test_rust_window_zero_does_not_disable_optional_surfaces(self):
        flip = R.split("pub fn encode_window_flip(")[1].split("\n}")[0]
        ordered(flip, "validate_c9_window_addr(", "WindowEncoder::set_control(")
        window = R.split("pub fn set_iso_surface_addr_0(")[1].split("pub fn update(")[0]
        ordered(window, "validate_c9_window_addr(", "pack_c9_enabled_addr(",
                "WIN_SET_SURFACE_ADDR_LO_ISO_0", "aperture != C9_ADDR_LO_APERTURE_VIDMEM")
        pack = R.split("const fn pack_c9_enabled_addr(")[1].split("\n}")[0]
        self.assertNotIn("addr == 0", pack)
        ordered(pack, "C9_ADDR_LO_BLOCKLINEAR", "C9_ADDR_LO_VALID")
        optional = R.split("pub const fn pack_c9_surface_addr(")[1].split("\n}")[0]
        ordered(optional, "addr == 0", "return (0, 0)", "pack_c9_enabled_addr(")


class PrimaryLifetime(unittest.TestCase):
    def test_unconfirmed_flip_cannot_lose_or_overwrite_a_pin(self):
        ordered(fn(M, "kms_c9_pin_primary"), "!s->pending && !s->blanking",
                "kms_scanout_vram_valid(", "mem->refcount++", "s->pending = mem")
        ordered(fn(M, "kms_hw_commit_head"), "hs->c9.waiting", "return kms_route_failure(",
                '"window-waiter", -EBUSY);',
                "!kms_c9_finish_primary(", "return -EBUSY;", "kms_c9_pin_primary(",
                "hs->c9.put =", "nvdisp_pb_kickoff(win_ctrl")
        ordered(fn(M, "kms_commit_head"), "kms_hw_commit_head(", "kms_c9_wait_primary(",
                "ret = kms_route_failure(", '"window latch", -ETIMEDOUT);',
                "if (ret == 0)", "hs->flip_seq++")
        self.assertIn("return rc;", fn(M, "kms_route_failure"))
        self.assertNotIn("kms_free_memory(", fn(M, "kms_c9_wait_primary"))

    def test_get_alone_cannot_retire_old_memory(self):
        ordered(fn(M, "kms_c9_armed"), "NVDISP_C9_WIN_ARMED", "!= s->put",
                "NVDISP_WIN_SET_SURF_HI_ISO0", "NVDISP_WIN_SET_SURF_LO_ISO0",
                "hi != s->hi || lo != s->lo", "return false;", "== s->put")
        finish = fn(M, "kms_c9_finish_primary")
        ordered(finish, "if (!kms_c9_armed(ctrl, s)) return false;",
                "s->latched = s->blanking ? NULL : next;", "s->pending = NULL;",
                "if (s->blanking && next) kms_free_memory(dev, next);",
                "if (old) kms_free_memory(dev, old);")
        self.assertEqual(finish.count("kms_free_memory("), 2)

    def test_disable_and_last_close_require_retirement(self):
        ordered(fn(M, "kms_c9_blank_primary"), "NVDISP_WIN_SET_SURF_HI_ISO0, 0U",
                "NVDISP_WIN_SET_SURF_LO_ISO0, 0U", "s->blanking = true;",
                "nvdisp_pb_kickoff(", "kms_c9_wait_primary(")
        ordered(fn(M, "kms_hw_detach_head_core"), "!kms_c9_blank_primary(",
                "return false;", "kms_route_update(dev, false, 0U)")
        ordered(fn(M, "kms_close_device"), "!kms_c9_blank_primary(", "kms_c9_pinned_on_close(",
                "kms_retain_memory_entry(", "else { kms_free_memory_entry(",
                "root_st = kms_rm_free_status(", "if (root_freed) {",
                "kms_release_retained_mem_list(", "&ret->retained_mem_list")
        ordered(fn(M, "kms_release_retained_mem_list"), "mem.is_vidmem", "mem.vram_token",
                "nv_rs_modeset_vram_free(", "kfree(entry)")

    def test_console_cannot_escape_through_either_export(self):
        ordered(fn(D, "nv_rs_gem_prime_export"), "fbdev_vram_vmap",
                "return ERR_PTR(-EOPNOTSUPP);", "drm_gem_dmabuf_export(",
                "drm_gem_prime_export(")
        ordered(fn(D, "nv_rs_ioctl_gem_export_nvkms_memory"), "fbdev_vram_vmap",
                "-EOPNOTSUPP", "goto out;", "nv_kms.export_memory_fd", "nv_kms.export_memory(")

    def test_static_only_and_drain_before_iounmap(self):
        ordered(fn(D, "nv_rs_dumb_create"), "bar1_cookie", "scanout_vram_valid(",
                "return -ENODEV;", "fbdev_vram_vmap = true;", "drm_gem_handle_create(")
        ordered(fn(D, "nv_rs_gem_vmap"), "mutex_lock(&mem->bar1_lock)",
                "mem->bar1_revoked || !mem->bar1_phys || mem->bar1_cookie",
                "ioremap_wc(", "atomic_inc(&mem->bar1_local_maps)",
                "iosys_map_set_vaddr_iomem", "mutex_unlock(&mem->bar1_lock)")
        ordered(fn(D, "nv_rs_gem_vunmap"), "iosys_map_clear(",
                "atomic_dec_and_test(&mem->bar1_local_maps)", "wake_up_all(&mem->bar1_drain)")
        ordered(fn(M, "kms_zap_mem_bar1_revokers"), "WRITE_ONCE(mem->bar1_revoked, true)",
                "mem->kmap_addr = NULL", "mutex_unlock(&mem->bar1_lock)",
                "wait_event(mem->bar1_drain", "atomic_read(&mem->bar1_local_maps) == 0",
                "iounmap(unmap_io)")


if __name__ == "__main__":
    unittest.main()
