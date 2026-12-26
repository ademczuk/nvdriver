"""C9+ output routing contracts. Static only, no DRM, RM or MMIO."""
import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2] / "kernel-open"
M = (ROOT / "nvidia-modeset/nvidia_rs_modeset.c").read_text(encoding="utf-8")
D = (ROOT / "nvidia-drm/nvidia_rs_drm.c").read_text(encoding="utf-8")


def function(name, src=M):
    src = re.sub(r"/\*.*?\*/|//[^\n]*", "", src, flags=re.S)
    match = re.search(rf"^[^;{{}}\n]*\b{name}\([^;{{}}]*\)\n\{{.*?^\}}[ \t]*$", src, re.M | re.S)
    if not match:
        raise AssertionError(f"missing definition of {name}")
    return " ".join(match.group().split())


def ordered(body, *parts):
    pos = 0
    for part in parts:
        next_pos = body.find(part, pos)
        if next_pos < 0:
            raise AssertionError(f"missing or misplaced {part!r} in {body[:65]} after offset {pos}")
        pos = next_pos + len(part)


COMMIT = function("kms_hw_commit_head")
DETACH = function("kms_hw_detach_head_core")
READ = function("kms_c9_read_routes")
WAIT = function("kms_c9_wait_route")
ASSIGN = function("kms_assign_sor_gsp")


class OutputRoute(unittest.TestCase):
    def test_core_window_and_rm_constants(self):
        for name, value in {
            "NV_UDISP_NVDISP_CORE_BASE": 0x680000, "NVDISP_CORE_ARMED": 0x8000,
            "NVDISP_CORE_SOR_SET_CTRL_BASE": 0x300, "NVDISP_CORE_SOR_STRIDE": 0x20,
            "NVDISP_CORE_HEAD_BASE": 0x2000, "NVDISP_HEAD_SET_DISPLAY_ID0": 0x20,
            "NVDISP_HEAD_SET_CONTROL_OR": 0x4, "NVDISP_HEAD_SET_PCLK_FREQ": 0xc,
            "NVDISP_HEAD_SET_PCLK_FREQ_HI": 0xc0, "NVDISP_HEAD_SET_RASTER_SIZE": 0x64,
            "NVDISP_HEAD_SET_RASTER_SYNC": 0x68, "NVDISP_HEAD_SET_RASTER_BLK_END": 0x6c,
            "NVDISP_HEAD_SET_RASTER_BLK_ST": 0x70,
            "NVDISP_SOR_OWNER_MASK": 0xff, "NVDISP_SOR_ROUTE_MASK": 0xfff,
            "NV0073_MAX_SORS": 4, "NVDISP_CORE_WIN_SET_CTRL_BASE": 0x1000,
            "NVDISP_C9_WIN_ARMED": 0x800, "NVDISP_WIN_SET_SURF_LO_ISO0": 0x670,
            "NV0073_CMD_DFP_ASSIGN_SOR": 0x731152, "NV0073_CMD_SPECIFIC_OR_GET_INFO": 0x73028b,
            "NV0073_CMD_SPECIFIC_SET_MONITOR_POWER": 0x730295,
            "NV0073_CMD_SYSTEM_GET_ACTIVE": 0x73010c,
            "NVDISP_CORE_NOTIFY_CTRL": 0x20c, "NVDISP_CORE_NOTIFY_ENABLE": 0x1000,
            "NVDISP_CORE_INTERLOCK": 0x218, "NVDISP_CORE_WIN_LOCK": 0x21c,
            "NVDISP_CA_WIN_PHYSICAL_OFF": 0x14, "NVDISP_CA_HEAD_TILE_MASK": 0x60,
            "NVDISP_CA_TILE_SIZE_BASE": 0x6000, "NVDISP_CA_TILE_STRIDE": 0x200,
            "NVDISP_CA_WIN_POINT_IN0": 0x290, "NVDISP_C9_WIN_INTERLOCK": 0x370,
            "NVDISP_C9_WIN_WIN_LOCK": 0x374, "NVDISP_C9_ADDR_APERTURE_SYSMEM_COH": 12,
        }.items():
            match = re.search(rf"^#define\s+{name}\s+(0x[0-9a-fA-F]+|\d+)U?\b", M, re.M)
            self.assertIsNotNone(match, name)
            self.assertEqual(int(match[1], 0), value, name)

    def test_head_drives_window_and_tag_drives_sor(self):
        ordered(function("nv_rs_crtc_atomic_flush", D), "commit.head = to_nv_crtc(crtc)->head",
                "commit.dpy_id = nv_conn->info.dpy_id", "commit.connector_type = nv_conn->info.type",
                "commit.sor_index = nv_conn->info.sor_index")
        ordered(COMMIT, "u32 win = nvdisp_primary_window(dev, head)", "win * NV_UDISP_CHANNEL_STRIDE",
                "assigned = kms_assign_sor_gsp(", "if (assigned < 0)", "sor = (u32)assigned",
                "NVDISP_CORE_WIN_SET_CTRL_BASE + win * 0x80U, head & 0xfU",
                "NVDISP_CORE_SOR_SET_CTRL_BASE + sor * NVDISP_CORE_SOR_STRIDE",
                "kms_sor_ctrl(head, sor_proto)", "NVDISP_HEAD_SET_DISPLAY_ID0, commit->dpy_id")
        self.assertIn("((proto & 0xfU) << 8) | (1U << head)", function("kms_sor_ctrl"))

    def test_both_mirrors_and_software_reservation(self):
        ordered(READ, "readl(id)", "readl(id + NVDISP_CORE_ARMED)", "readl(ctrl)",
                "readl(ctrl + NVDISP_CORE_ARMED)", "(asy | arm) & NVDISP_SOR_OWNER_MASK",
                "owners & ~bit", "owners & bit", "other->hw_detach_pending",
                "state->busy |= 1U << kms_route_sor(other)", "!(state->owned & state->busy)")
        ordered(function("kms_sor_word_valid"), "word != U32_MAX", "0xbadf0000U")

    def test_quiesce_before_assign_and_link(self):
        ordered(COMMIT, "needs_modeset =", "hs->hw_detach_pending", "hs->hw_dpy_id != commit->dpy_id",
                "commit->dpy_id & (commit->dpy_id - 1U)", "kms_validate_mode_locked(",
                "kms_hw_quiesce_heads_for_enable(", "nvdisp_pb_make_room(win_ctrl",
                "kms_assign_sor_gsp(", "kms_query_or_protocol_gsp(", "c9_core ? &or_index : NULL",
                "if (sor_proto == U32_MAX)", "kms_train_dp_link_gsp(", "kms_c9_read_routes(",
                "now.busy & (1U << sor)", "NVDISP_CORE_SOR_SET_CTRL_BASE")
        ordered(function("kms_hw_quiesce_heads_for_enable"), "h != head && old != new_dpy_id",
                "nvdisp_core_is_c9_plus(dev) && (h == head || oh->hw_active)", "oh->c9.waiting",
                "kms_hw_detach_head_core(", "oh->hw_detach_pending = true", "oh->hw_active = false")

    def test_detach_is_a_separate_confirmed_update(self):
        ordered(DETACH, "nvdisp_pb_wait_idle(core_ctrl", "kms_c9_read_routes(dev, head, &state, true)",
                "detach = state.owned", "kms_c9_blank_primary(", "kms_c9_read_routes(dev, head, &now, false)",
                "now.busy & detach", "now.busy & (1U << sor)", "detach |= 1U << sor",
                "nvdisp_pb_make_room(", "28U * 8U", "detach & (1U << s)",
                "NVDISP_CORE_SOR_SET_CTRL_BASE + s * NVDISP_CORE_SOR_STRIDE, 0U",
                "NVDISP_HEAD_SET_DISPLAY_ID0, 0U", "kms_route_update(dev, false, 0U)",
                "nvdisp_pb_kickoff(", "kms_c9_wait_route(dev, head, U32_MAX, 0U, 0U, NULL)")

    def test_admit_only_unique_available_rm_primary(self):
        ordered(ASSIGN, "u8 params[80]", "kms_c9_read_routes(", "state.foreign_heads",
                "params[8] = (u8)state.busy", "params + 4, &dpy_id", "NV0073_CMD_DFP_ASSIGN_SOR",
                "params + 0x28 + sor * 8U", "params + 0x2c + sor * 8U", "(dpy_mask & dpy_id) != dpy_id",
                "sor_type != 1U && sor_type != 2U", "selected != U32_MAX || sor >= kms_sor_count(dev)",
                "state.busy & (1U << sor)", "selected = sor", "if (strict) return -EIO;")
        ordered(function("kms_read_or_gsp"), "u8 params[56]", "NV0073_CMD_SPECIFIC_OR_GET_INFO",
                "params + 0x08", "params + 0x0c", "params + 0x10")
        ordered(function("kms_query_or_protocol_gsp"), "kms_read_or_gsp(", "type == 2U",
                "if (!index) return fallback;", "return U32_MAX;")

    def test_core_get_is_insufficient_for_publication(self):
        ordered(WAIT, "kms_route_complete(", "kms_c9_read_routes(", "state.owned == mask",
                "state.display == dpy", "state.armed_display == dpy", "state.asy & NVDISP_SOR_ROUTE_MASK",
                "state.arm & NVDISP_SOR_ROUTE_MASK", "++matches == 2U", "get == dev->core_put")
        ordered(COMMIT, "kms_route_update(dev, true, 0U)", "nvdisp_pb_kickoff(",
                "hs->submitted_dpy_id = commit->dpy_id", "hs->submitted_sor = sor",
                "hs->hw_active = false", "hs->hw_detach_pending = true", "kms_c9_wait_route(",
                "return kms_route_failure(",
                '"attach core", -ETIMEDOUT)', "kms_c9_pin_primary(", "nvdisp_pb_kickoff(win_ctrl",
                "kms_c9_wait_route(", "kms_c9_wait_primary(", "if (publish)", "hs->hw_sor = sor",
                "hs->hw_sor_proto = sor_proto", "hs->hw_dpy_id = commit->dpy_id", "hs->hw_active = true")

        kicked = COMMIT[COMMIT.index("kms_route_update(dev, true, 0U)"):COMMIT.index('"attach core", -ETIMEDOUT)')]
        self.assertNotRegex(kicked, r"hs->hw_(?:sor|sor_proto|dpy_id|mode)\s*=(?!=)|hs->hw_active\s*=\s*true")
        self.assertNotIn("nvdisp_pb_kickoff(win_ctrl", kicked)
        ordered(function("kms_commit_head"), "ret = kms_hw_commit_head(", "if (!ret && hs->c9.pending",
                "if (ret == 0)", "hs->active = commit->enable", "hs->flip_seq++")

    def test_confirm_actual_output_resource_and_both_rasters(self):
        check = function("kms_c9_raster_matches")
        ordered(WAIT, "i < 200U", "kms_c9_raster_matches(base, 0U, raster, false)",
                "kms_c9_raster_matches(base, NVDISP_CORE_ARMED, raster, false)",
                "++matches == 2U", "get == dev->core_put", "return true", "matches = 0",
                "usleep_range(", "route unconfirmed", "return false")
        ordered(function("nvdisp_pb_wait_idle"), "tries < 200U", "get == target_put",
                "usleep_range(", "return false")
        for method, member in (("CONTROL_OR", "ctrl_or"), ("PCLK_FREQ", "pclk_lo"),
                               ("PCLK_FREQ_HI", "pclk_hi"), ("RASTER_SIZE", "size"),
                               ("RASTER_SYNC", "sync"), ("RASTER_BLK_END", "blank_end"),
                               ("RASTER_BLK_ST", "blank_start")):
            name = "NVDISP_HEAD_SET_" + method
            self.assertIn("readl(reg + " + name + ")", check)
            self.assertIn("== want->" + member, check)
            self.assertIn("hbase + " + name + ", raster." + member, COMMIT)

    def test_unconfirmed_cleanup_separate_from_public_state(self):
        for what, member in (("dpy", "submitted_dpy_id"), ("sor", "submitted_sor"),
                             ("proto", "submitted_proto"), ("dsc", "pending_dsc_plan.dsc_enabled")):
            self.assertIn("hs->submitted_dpy_id ? hs->" + member, function("kms_route_" + what))
        ordered(COMMIT, "prev_dpy = kms_route_dpy(hs)", "prev_dsc = kms_route_dsc(hs)",
                "kms_hw_detach_head_core(", "kms_route_detached(hs)", "hs->submitted_dpy_id = 0",
                "kms_hw_quiesce_heads_for_enable(", "memset(&hs->pending_dsc_plan")
        ordered(function("kms_hw_quiesce_heads_for_enable"), "old = kms_route_dpy(oh)",
                "dsc = kms_route_dsc(oh)", "kms_hw_detach_head_core(", "kms_route_detached(oh)",
                "kms_dp_mark_dsc_cleanup(", "oh->submitted_dpy_id = 0")
        self.assertIn("kms_route_dpy(oh) == dpy", function("kms_dp_drain_head_pending_mask"))

    def test_rm_control_and_disable_log_fields(self):
        ordered(function("kms_rm_control"), "nv_rs_modeset_op(NULL, &cmd)", "if (cmd.status)",
                "RM_CONTROL cmd=%#x st=%#x size=%u", "ctrl_cmd, cmd.status, params_size", "return cmd.status")
        ordered(COMMIT, "route selected head=%u win=%u sor=%u proto=%#x dpy=%#x",
                "ASSIGN_SOR fallback_sor=%u", "head, win, sor, sor_proto, commit->dpy_id",
                "or_index, commit->sor_index, fallback_sor")
        ordered(function("kms_enable_hdmi_gsp"), "NV0073_CMD_SPECIFIC_SET_HDMI_ENABLE", "if (st)",
                "st=%#x SET_HDMI_ENABLE")
        ordered(function("kms_commit_head"), "if (!commit->enable || ret)", "route result head=%u",
                "core_put=%#x core_get=%#x", "dev->disp_bar0 ? readl(dev->disp_bar0 + 4U) : U32_MAX")
        log = function("kms_route_failure")
        for field in ("rc=", "hw_active=", "hw_detach_pending=", "hw_dpy_id=", "prev_dpy=",
                      "c9_waiting=", "c9_blanking=", "core_put=", "core_get=", "pending=", "submitted_dpy="):
            self.assertIn(field, log)
        disable = COMMIT[COMMIT.index("if (!commit->enable) {"):COMMIT.index("cur_handle_id =")]
        self.assertNotIn("return -", disable)
        self.assertEqual(disable.count("return kms_route_failure("), 4)

    def test_disable_and_power_retry_have_evidence(self):
        ordered(function("nv_rs_crtc_atomic_disable", D), "tries < 30", "nv_kms.commit_head",
                "rc != -EBUSY", "disable commit failed")
        ordered(function("kms_set_head_power_gsp"), "u8 params[20]", "params + 4, &dpy_id",
                "params + 8, &pwr", "params + 12, &head", "NV0073_CMD_SPECIFIC_SET_MONITOR_POWER",
                "route power head=%u dpy=%#x on=%u st=%#x")
        ordered(function("kms_dp_finish_detached_power_off"),
                "kms_set_head_power_gsp(dev, hs->head, dpy, false)", "rc && rc != -EIO",
                "kms_dp_clear_pending_power_off(dev, dpy)", "hw_pending_cleanup_dpy_mask &= ~dpy")
        ordered(function("kms_dp_drain_head_pending_mask"), "owned_elsewhere",
                "kms_dp_teardown_dsc_gsp(", "kms_dp_finish_detached_power_off(dev, hs, dpy)")
        ordered(COMMIT, "kms_hw_detach_head_core(", "disable detach", "disable dsc",
                "kms_dp_finish_detached_power_off(dev, hs, prev_dpy)",
                "kms_dp_finish_detached_power_off(dev, hs, old_dpy)",
                "kms_set_head_power_gsp(dev, head, commit->dpy_id, true)")
        for stage in ("window-waiter", "disable retry-drain", "disable detach", "disable dsc",
                      "disable post-detach power", "disable post-detach drain", "disable post-detach power+drain",
                      "selected head=", "%s head=%u sor=%#x proto=%#x dpy=%#x"):
            self.assertIn(stage, COMMIT)
        for stage in ("window-get", "window-room", "window-latch"):
            self.assertIn("route blank " + stage, function("kms_c9_blank_primary"))
        self.assertIn("route core-complete", WAIT)
        self.assertIn("route unconfirmed", WAIT)


class CA7DTransactions(unittest.TestCase):
    def test_channel_layout_and_gop_mapping(self):
        layout = re.search(r"struct nvdisp_dma_ch_alloc_params \{([^}]*)\};", M)[1]
        self.assertEqual(re.findall(r"u(32|64) (\w+);", layout), [
            ("32", "channel_instance"), ("32", "h_object_buffer"), ("32", "h_object_notify"),
            ("32", "offset"), ("64", "p_control"), ("32", "flags"), ("32", "channel_pb_size"),
            ("32", "sub_device_id"), ("32", "pad")])
        self.assertIn("== 0xca7dU", function("nvdisp_core_is_ca7d"))
        self.assertIn("nvdisp_core_is_ca7d(dev) ? 2U * head : head", function("nvdisp_primary_window"))
        init = function("kms_init_rm_display_session")
        self.assertEqual(init.count("ch_p.sub_device_id = nvdisp_core_is_ca7d(dev) ? 1U : 0U"), 2)
        ordered(init, "ch_p.channel_instance = 0", "nvdisp_primary_window(dev, h)",
                "ch_p.channel_instance = win", "dev->win_pb[h].dma_addr", "win * NV_UDISP_CHANNEL_STRIDE")
        for fn in ("kms_c9_finish_primary", "kms_c9_blank_primary", "kms_head_base_idle",
                   "kms_close_device", "kms_hw_detach_head_core", "kms_hw_commit_head"):
            self.assertIn("nvdisp_primary_window(", function(fn), fn)
        # CursorImm (+0x58000) uses the head. Window and WindowImm use win.
        self.assertFalse(re.findall(r"0x(?:10000|38000)U\s*\+\s*(?:h|head|i)\s*\*\s*NV_UDISP_CHANNEL_STRIDE", M))
        self.assertIn("0x38000U + nvdisp_primary_window(kms_dev, h) * NV_UDISP_CHANNEL_STRIDE",
                      " ".join(M.split()))
        self.assertIn("CA class mismatch", COMMIT)

    def test_bound_init_separately_from_owner_update(self):
        init = function("kms_init_rm_display_session")
        ordered(init, "ca_boot_checked = false", "ca_mapped_pairs = 0", "ca_notify_offset = 0",
                "26U * 8U", "NVDISP_CORE_SET_NOTIFIER_ADDR_HI", "NVDISP_CORE_SET_NOTIFIER_ADDR_LO",
                "b < 8U", "nvdisp_pb_kickoff(", "core_init_ok = nvdisp_pb_wait_idle(")
        loop = init.split("b < 8U", 1)[1].split("nvdisp_pb_kickoff(", 1)[0]
        self.assertEqual(loop.count("nvdisp_pb_push1("), 3)
        self.assertNotIn("NVDISP_CA_WIN_PHYSICAL_OFF", init)
        layout = function("kms_ca_layout")
        ordered(layout, "head >= dev->num_heads", "dev->num_heads > NV_RS_KMS_MAX_HEADS",
                "foreign & ~((1U << dev->num_heads) - 1U)", "view < 2U",
                "for (h = 0; h < dev->num_heads; h++)", "readl(reg + NVDISP_CA_HEAD_TILE_MASK)",
                "readl(reg + NVDISP_HEAD_SET_DISPLAY_ID0)", "!kms_sor_word_valid(tiles)",
                "w < NVDISP_CA_NUM_WINDOWS", "readl(reg + NVDISP_CA_WIN_PHYSICAL_OFF)")
        mapping = function("kms_ca_prepare_map")
        ordered(mapping, "nvdisp_pb_wait_idle(", "kms_c9_read_routes(", "kms_ca_notify_ready(",
                "kms_ca_layout(dev, head, dpy, foreign, dev->ca_mapped_pairs)",
                "missing =", "~(dev->ca_mapped_pairs | foreign)", "if (!missing)", "nvdisp_pb_make_room(",
                "(4U * NVDISP_CA_NUM_WINDOWS + 2U * dev->num_heads + 7U) * 8U",
                "!(missing & (1U << (w >> 1)))", "owner = nvdisp_ca_window_owner(dev, w)",
                "reg, owner", "owner == NVDISP_CA_OWNER_NONE", "NVDISP_CORE_WIN_FMT_BOUNDS_OFF, 0U",
                "NVDISP_CORE_WIN_USAGE_BOUNDS_OFF, NVDISP_CA_UNUSED_USAGE", "reg + NVDISP_CA_WIN_PHYSICAL_OFF, 0U",
                "for (h = 0; h < dev->num_heads; h++)", "!(missing & (1U << h))",
                "NVDISP_HEAD_SET_USAGE_BOUNDS, 0x1014U",
                "NVDISP_CA_HEAD_TILE_MASK, 0U", "kms_route_update(dev, true, 0U)",
                "nvdisp_pb_kickoff(", "kms_route_complete(", "state.foreign_heads != foreign",
                "kms_ca_layout(dev, head, dpy, foreign, U32_MAX)", "matches == 2U",
                "ca_mapped_pairs |= missing")

    def test_ca7d_unallocated_layers_have_no_owner(self):
        ordered(function("nvdisp_ca_window_owner"), "head = win >> 1", "win & 1U",
                "head >= dev->num_heads", "!dev->win_ready[head]", "return NVDISP_CA_OWNER_NONE", "return head")
        ordered(function("kms_ca_layout"), "view < 2U", "if (busy)", "owner != (w >> 1)",
                "owner == NVDISP_CA_OWNER_NONE && !phys", "nvdisp_ca_window_owner(dev, w)",
                "foreign & (1U << owner)", "mapped && owner != expected",
                "NVDISP_CORE_WIN_FMT_BOUNDS_OFF", "NVDISP_CORE_WIN_USAGE_BOUNDS_OFF",
                "NVDISP_CA_UNUSED_USAGE", "phys & (1U << win)")
        self.assertIn("pair_owner=%#x", function("kms_ca_trace"))

    def test_boot_probe_and_takeover_precede_map(self):
        ordered(function("kms_ca_check_boot"), "h < dev->num_heads", "params + 4U, &h",
                "NV0073_CMD_SYSTEM_GET_ACTIVE", "kms_system_get_active_param_size(dev)",
                "params + 12U", "ca_boot_dpy[h] = dpy", "kms_read_or_gsp(",
                "kms_c9_read_routes(", "!state.owned", "state.armed_display != dpy",
                "type != 2U", "!(state.owned & (1U << index))", "ca_boot_checked = true")
        ordered(DETACH, "kms_ca_check_boot(", "kms_ca_can_blank(", "kms_c9_blank_primary(",
                "kms_ca_can_blank(", "hbase + NVDISP_CA_HEAD_TILE_MASK, 0U", "phys, 0U",
                "phys + 0x80U, 0U", "kms_route_update(", "kms_c9_wait_route(")
        ordered(COMMIT, "kms_hw_quiesce_heads_for_enable(", "kms_ca_prepare_map(",
                "kms_assign_sor_gsp(", "kms_ca_layout(", "kms_route_update(")

    def test_notify_slot_bounded_and_quarantined_on_timeout(self):
        ordered(function("kms_ca_notify_ready"), "0xca7eU", "dev->notify_ready", "dev->notify_pb.cpu_va",
                "dev->notify_pb.dma_addr & 0xfU", "dev->ca_notify_offset < NVDISP_NOTIFIER_SIZE",
                "dev->notify_pb.size >= dev->ca_notify_offset + 16U")
        update = function("kms_route_update")
        ordered(update, "dev->ca_notify_offset >> 2", "dev->notify_pb.dma_addr + dev->ca_notify_offset",
                "WRITE_ONCE(words[slot], 0U)", "WRITE_ONCE(words[slot + 3U], 0U)", "dma_wmb()",
                "NVDISP_CORE_SET_NOTIFIER_ADDR_HI", "NVDISP_CORE_SET_NOTIFIER_ADDR_LO",
                "NVDISP_C9_ADDR_APERTURE_SYSMEM_COH", "NVDISP_C9_ADDR_VALID",
                "NVDISP_CORE_NOTIFY_CTRL, NVDISP_CORE_NOTIFY_ENABLE", "nvdisp_core_update(",
                "NVDISP_CORE_NOTIFY_CTRL, 0U")
        ordered(function("kms_route_complete"), "nvdisp_pb_wait_idle(", "if (consumed)", "i < 400U",
                "READ_ONCE(words[dev->ca_notify_offset >> 2])", "(status >> 30) == 2U",
                "dma_rmb()", "return true", "usleep_range(", "notifier-timeout",
                "dev->ca_notify_offset += 16U", "return false")
        ordered(WAIT, "if (!kms_route_complete(", "kms_c9_read_routes(", "kms_ca_route_matches(",
                "kms_ca_route_matches(dev, head, NVDISP_CORE_ARMED", "++matches == 2U",
                "get == dev->core_put", "dev->ca_boot_dpy[head] = 0")

    def test_tile_and_physical_confirmation(self):
        ordered(COMMIT, "raster.tile_size = (u32)m->hdisplay << 16",
                "NVDISP_CA_HEAD_TILE_MASK, 1U << head", "NVDISP_CA_WIN_PHYSICAL_OFF, 1U << win",
                "NVDISP_CA_TILE_SIZE_BASE + head * NVDISP_CA_TILE_STRIDE, raster.tile_size",
                "kms_route_update(dev, true, 0U)")
        ordered(function("kms_ca_route_matches"), "nvdisp_primary_window(",
                "NVDISP_CA_HEAD_TILE_MASK", "NVDISP_CA_WIN_PHYSICAL_OFF",
                "want ? 1U << head : 0U", "want ? 1U << win : 0U", "0x80U + NVDISP_CA_WIN_PHYSICAL_OFF",
                "if (!want)", "NVDISP_CA_TILE_SIZE_BASE + head * NVDISP_CA_TILE_STRIDE",
                "(owner & 0xfU) == head", "(pair & 0xfU) == NVDISP_CA_OWNER_NONE", "== want->tile_size")
        trace = function("kms_ca_trace")
        for reg in ("NVDISP_CORE_INTERLOCK", "NVDISP_CORE_WIN_LOCK", "NVDISP_CA_HEAD_TILE_MASK",
                    "NVDISP_CA_WIN_PHYSICAL_OFF", "NVDISP_CA_TILE_SIZE_BASE", "NVDISP_CORE_ARMED"):
            self.assertIn(reg, trace)

    def test_paired_kicks_have_no_intervening_wait(self):
        ordered(COMMIT, "kms_c9_wait_route(", "paired = nvdisp_core_is_ca7d(dev) && will_flip",
                "7U * 8U", "kms_c9_pin_primary(", "NVDISP_CA_WIN_POINT_IN0, 0U",
                "!paired && commit->tearing", "NVDISP_C9_WIN_INTERLOCK, paired ? 1U : 0U",
                "NVDISP_C9_WIN_WIN_LOCK, paired ? 1U << win : 0U", "NVDISP_WIN_UPDATE, 0x1U",
                "kms_route_update(dev, true, 1U << win)",
                "nvdisp_pb_kickoff(win_ctrl, dev->win_put[head]); if (paired) { "
                "nvdisp_pb_kickoff(core_ctrl, dev->core_put);", "if (!kms_c9_wait_route(",
                "if (!kms_c9_wait_primary(dev, head, false))", "if (publish)", "hs->hw_sor = sor",
                "hs->hw_dpy_id = commit->dpy_id", "hs->hw_active = true")

    def test_release_and_fast_path_completion(self):
        ordered(function("nvdisp_core_update"), "nvdisp_core_is_c9_plus(dev)", "NVDISP_CORE_INTERLOCK, 0U",
                "NVDISP_CORE_WIN_LOCK, windows", "release = true", "NVDISP_CORE_UPDATE, release ? 1U : 0U")
        ordered(function("kms_c9_blank_primary"), "6U * 8U", "NVDISP_WIN_SET_SURF_LO_ISO0, 0U",
                "NVDISP_C9_WIN_INTERLOCK, 0U", "NVDISP_C9_WIN_WIN_LOCK, 0U", "NVDISP_WIN_UPDATE,",
                "|| dev->route_release_elv ? 1U : 0U")
        for body in (COMMIT.split("if (cursor_changed)", 1)[1],
                     function("nv_rs_modeset_set_cursor_image"), function("nv_rs_modeset_set_lut")):
            ordered(body, "kms_ca_notify_ready(", "nvdisp_pb_make_room(", "kms_route_update(",
                    "nvdisp_pb_kickoff(", "if (!kms_route_complete(", "-ETIMEDOUT")

    def test_close_cannot_submit_after_frontend_stop(self):
        close = function("kms_close_device")
        ordered(close, "cancel_delayed_work_sync(", "nvdisp_core_is_ca7d(dev) && hs->hw_active",
                "kms_hw_detach_head_core(", "unquiesced_mask |= dpy", "kms_c9_blank_primary(",
                "kms_c9_pinned_on_close(", "kms_retain_memory_entry(", "writel(0U, dev->disp_fe",
                "nv_rs_modeset_gsp_detach_pushbuf(", "nvdisp_primary_window(dev, i)",
                "kms_dma_release(&dev->notify_pb")
        after = close.split("writel(0U, dev->disp_fe", 1)[1]
        for op in ("kms_hw_detach_head_core(", "kms_c9_blank_primary(", "nvdisp_pb_kickoff("):
            self.assertNotIn(op, after)

    def test_preserve_c9_valid_zero_and_legacy_fbdev(self):
        ordered(" ".join(D.split()), "c9_fbdev = in_kernel_client &&",
                "nv_dev->caps.window_channel_class >= 0xc97eU", "in_kernel_client && !c9_fbdev ?",
                "NV_RS_KMS_ALLOC_FORCE_SYSMEM : 0U", "if (c9_fbdev)", "!nv_gem->kms_mem->is_vidmem",
                "!nv_kms.scanout_vram_valid(nv_gem->kms_mem, 0)", "nv_gem->fbdev_vram_vmap = true")
        ordered(COMMIT, "kms_scanout_vram_valid(", "NVDISP_C9_ADDR_APERTURE_VIDMEM | NVDISP_C9_ADDR_VALID",
                "NVDISP_WIN_SET_SURF_LO_ISO0, lo")
        self.assertNotIn("addr != 0ULL", COMMIT)

    def test_variants_latched_at_session_init(self):
        init = function("kms_init_rm_display_session")
        for name in ("route_takeover", "route_tiles", "route_interlocks",
                     "route_completion", "route_release_elv", "trace_updates"):
            default = "" if name == "trace_updates" else " = true"
            self.assertIn(f"static bool {name}{default};", M)
            self.assertIn(f"module_param({name}, bool, 0644);", M)
            ordered(init, f"dev->{name} = READ_ONCE({name});", "route session gpu=",
                    f"{name}=%u", "kms_rm_alloc_root(")
            self.assertEqual(M.count(f"READ_ONCE({name})"), 1)
            self.assertEqual(M.count(f"dev->{name} = "), 1)

    def test_switches_do_not_bypass_ownership_or_completion(self):
        ordered(function("kms_ca_check_boot"), "!dev->route_takeover", "NV0073_CMD_SYSTEM_GET_ACTIVE")
        ordered(function("kms_ca_can_blank"), "!dev->route_tiles && (head || state->foreign_heads)",
                "!dev->route_takeover && live", "state->owned & ~(1U << sor)",
                "state->armed_display != dpy", "*inherited && !dev->route_takeover")
        ordered(function("kms_ca_prepare_map"), "if (dev->route_tiles)", "NVDISP_CA_WIN_PHYSICAL_OFF",
                "if (dev->route_tiles)", "NVDISP_CA_HEAD_TILE_MASK", "kms_route_complete(",
                "if (!dev->route_completion) break;")
        ordered(function("kms_route_complete"), "!dev->route_completion", "get == dev->core_put",
                "return consumed", "nvdisp_pb_wait_idle(", "status >> 30")
        ordered(COMMIT, "&& dev->route_tiles", "NVDISP_CA_TILE_SIZE_BASE", "kms_c9_wait_route(",
                "&& will_flip && dev->route_interlocks", "|| dev->route_interlocks",
                "if (publish && nvdisp_core_is_ca7d(dev))", "kms_c9_wait_primary(", "if (publish)")

    def test_updates_have_counter_traces(self):
        ordered(function("kms_trace_update"), "!dev->trace_updates", "nvdisp_primary_window(",
                "0x10000U", "NV_UDISP_CHANNEL_STRIDE", "UPDATE %s", "target=%#x put=%#x get=%#x",
                "readl(ctrl)", "readl(ctrl + 4U)")
        ordered(function("kms_route_complete"), 'false, "before"', '"after-immediate"', '"after-lag"',
                'nvdisp_pb_wait_idle(', '"after-get"', '"after-finished"', '"after-notifier-timeout"')
        ordered(COMMIT, "nvdisp_pb_kickoff(win_ctrl", "nvdisp_pb_kickoff(core_ctrl",
                '"before-pair"', "kms_c9_wait_route(", '"after-core-error"', 'true, "before"',
                "kms_c9_wait_primary(", '"after-no-wait"')
        ordered(function("kms_c9_blank_primary"), "nvdisp_pb_kickoff(", '"before-blank"', "kms_c9_wait_primary(")
        ordered(function("kms_c9_wait_primary"), "kms_c9_finish_primary(", '"after-armed"', '"after-window-timeout"')
        ordered(function("kms_commit_head"), "mutex_unlock(&dev->commit_lock)", "nvdisp_pb_wait_idle(",
                '"after-get"', '"after-get-timeout"')
        self.assertEqual(M.count("NVDISP_CORE_UPDATE,"), 1)
        self.assertEqual(M.count("NVDISP_WIN_UPDATE,"), 2)

    def test_idle_looking_heads_must_have_idle_primary(self):
        ordered(function("kms_ca_primary_armed_lo"), "nvdisp_primary_window(",
                "win * NV_UDISP_CHANNEL_STRIDE", "NVDISP_C9_WIN_ARMED", "NVDISP_WIN_SET_SURF_LO_ISO0")
        ordered(function("kms_ca_can_blank"), "if (dev->win_ready[head] &&", "kms_ca_primary_armed_lo(",
                "!kms_sor_word_valid(lo)", "NVDISP_C9_ADDR_VALID", "if (*inherited && !live)", "return false")
        ordered(function("kms_ca_layout"), "dev->num_heads > NV_RS_KMS_MAX_HEADS",
                "(foreign & (1U << h)) || !dev->win_ready[h]", "kms_ca_primary_armed_lo(",
                "!kms_sor_word_valid(lo) || (lo & NVDISP_C9_ADDR_VALID)", "return false")
        ordered(COMMIT, "kms_ca_prepare_map(", "kms_assign_sor_gsp(", "kms_ca_layout(", "kms_route_update(")


if __name__ == "__main__":
    unittest.main()
