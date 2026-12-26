#!/usr/bin/env python3
"""Build-free contracts for the NV0073 link-training and error-copy boundaries.

The mock-RM case in tests/vm/test_modeset_dp_dsc.py checks the C call sequence.
These checks read the C and Rust sources without executing kernel code.
"""
from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[2]


def source(path):
    text = (ROOT / path).read_text(encoding="utf-8")
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


def function(text, name):
    match = re.search(rf"^[^;{{}}\n]*\b{name}\([^;{{}}]*\)[^;{{}}]*\{{.*?^\}}",
                      text, re.M | re.S)
    if not match:
        raise AssertionError(f"missing definition of {name}")
    return " ".join(match.group().split())


def ordered(body, *fragments):
    start = 0
    for part in fragments:
        start = body.index(part, start) + len(part)


M = source("kernel-open/nvidia-modeset/nvidia_rs_modeset.c")
G = source("src/nvidia/kernel/ga10x.rs")
R = source("src/nvidia/kernel/gsp_route.rs")
FW = source("src/nvidia/src/gpu/ga10x_gsp.rs")


class DpTraining(unittest.TestCase):
    def test_returned_generic_ffff_is_distinct_from_initial_status(self):
        generic = source("src/nvidia/src/gpu/display_channels.rs")
        self.assertIn("NV_ERR_GENERIC: u32 = 0xffff;", generic)
        marker = re.search(r"#define NV0073_DP_CTRL_UNSET\s+(0x[\da-f]+)U", M)
        self.assertEqual(int(marker[1], 16), 0xffffffff)
        ordered(function(M, "kms_rm_control"), "ctrl_cmd == NV0073_CMD_DP_CTRL",
                "ctrl_cmd == NV0073_CMD_DP2X_LINK_TRAINING_CTRL",
                "? NV0073_DP_CTRL_UNSET : 0xffffU;", "nv_rs_modeset_op(", "return cmd.status;")
        attempt = function(M, "kms_dp_ctrl_attempt_gsp")
        self.assertIn("return lt->st == 0U &&", attempt)
        self.assertIn("!(lt->err & NV0073_DP_ERR_ENABLE_FEC)", attempt)
        self.assertNotIn("0xffff", attempt)

    def test_extended_caps_failure_precedes_base_reads_in_both_consumers(self):
        rx = function(M, "kms_dp_read_rx_link_caps_gsp")
        ordered(rx, "NV_DPCD14_TRAINING_AUX_RD_INTERVAL", "return KMS_DP_RX_CAPS_UNAVAILABLE;",
                "NV_DPCD14_EXTENDED_RX_CAP_BIT", "NV_DPCD14_EXTENDED_MAX_LINK_RATE, rx_caps, 2U",
                "NV_DPCD14_EXTENDED_MAX_LINK_RATE, &rx_caps[0], 1U",
                "NV_DPCD14_EXTENDED_MAX_LINK_RATE + 1U, &rx_caps[1], 1U",
                "return KMS_DP_RX_CAPS_OK;", "return KMS_DP_RX_CAPS_EXT_FAILED; }",
                "NV_DPCD_MAX_LINK_RATE, rx_caps, 2U")
        self.assertNotIn("NV_DPCD_MAX_LINK_RATE", rx.split("return KMS_DP_RX_CAPS_EXT_FAILED;")[0])
        for fn, failure in [("kms_validate_mode_locked", "-EINVAL"),
                            ("kms_train_dp_link_gsp", "false")]:
            self.assertRegex(function(M, fn),
                             r"rx_st = kms_dp_read_rx_link_caps_gsp\(.*?"
                             r"if \(rx_st == KMS_DP_RX_CAPS_EXT_FAILED"
                             r"(?: \|\| \(deadline && rx_st != KMS_DP_RX_CAPS_OK\))?"
                             rf"\) return {failure};")

    def test_fresh_parameters_and_complete_trace_before_each_verdict(self):
        f = function(M, "kms_dp_ctrl_attempt_gsp")
        ordered(f, "u32 params[7] = { 0U, dpy_id, cmd, data };", "lt->st = kms_rm_control(",
                "NV0073_CMD_DP_CTRL, params, sizeof(params)", "lt->data = params[3];",
                "lt->err = params[4];", "lt->retry_ms = params[5];",
                "kms_dp_trace_attempt_gsp(", "return lt->st == 0U")
        self.assertEqual(M.count("NV0073_CMD_DP_CTRL, params,"), 1)
        tr = function(M, "kms_dp_trace_attempt_gsp")
        for field in ("attempt=", "cmd=", "rate=", "lanes=", "st=", "err=", "retry_ms=",
                      "data_raw=", "lane0123=", "sample=", "aux_st=", "reply=", "bytes="):
            self.assertIn(field, tr)

    def test_retry_bound_real_fallback_and_flush_exit(self):
        f = function(M, "kms_dp_ctrl_train_gsp")
        self.assertEqual(f.count("kms_dp_ctrl_attempt_gsp("), 3)
        ordered(f, '"initial"', "if (lt->st == NV0073_DP_CTRL_UNSET) return false;",
                "lt->st && lt->retry_ms", "msleep(lt->retry_ms > 50U ? 50U : lt->retry_ms);",
                '"retry"', "if (lt->st == NV0073_DP_CTRL_UNSET) return false;",
                "return kms_dp_ctrl_attempt_gsp(", '"fallback"',
                "cmd | NV0073_DP_CMD_FALLBACK_CONFIG_TRUE")
        train = function(M, "kms_train_dp_link_gsp")
        ordered(train, "lt_ok = kms_dp_ctrl_train_gsp(", "kms_dp_teardown_dsc_gsp(",
                "trained = kms_dp_ctrl_train_gsp(", "if (!trained)", "lt.st, lt.err, lt.retry_ms",
                "if (flush_entered)", "kms_set_sor_flush_mode_gsp(dev, sor, head, false)",
                "if (!trained || !flush_ok) return false;")

    def test_single_diagnostic_read_outside_retry_loop(self):
        self.assertRegex(M, r"#define NV_DPCD14_LANE0_1_STATUS\s+0x0*202U")
        tr = function(M, "kms_dp_trace_attempt_gsp")
        ordered(tr, "u8 status[2];", 'char lanes[] = "????";', "!lt->retry_ms",
                "kms_dp_aux_once_gsp(", "NV_DPCD14_LANE0_1_STATUS, status, sizeof(status), false",
                "aux.size == sizeof(status)", "status[i / 2U]", "4U * (i & 1U)")
        self.assertEqual(tr.count("kms_dp_aux_once_gsp("), 1)
        self.assertNotIn("kms_dp_aux_transfer_gsp(", tr)
        self.assertNotIn("msleep(", tr + function(M, "kms_dp_aux_once_gsp"))
        uhbr = function(M, "kms_train_dp2x_uhbr_gsp")
        ordered(uhbr, "NV0073_CMD_DP2X_LINK_TRAINING_CTRL", "stage_ok = false; break; } }",
                "kms_dp_trace_attempt_gsp(", "if (stage_ok)")

    def test_firmware_error_copy_is_private_and_narrow(self):
        route = function(R, "pre")
        ordered(route, "let kernel_caller = owner == KERNEL_MODESET_OWNER;",
                "if kernel_caller && m.class ==", "NV04_DISPLAY_COMMON",
                "cmd == nv_rs_core::gpu::dp_dsc::NV0073_CMD_DP_CTRL", "params.len() == 28",
                "g.rm_modeset_dp_control_staged(", "g.rm_control_with_copyback_staged(",
                "fw::route_control_copyback(")
        helper = function(G, "modeset_dp_error_fields")
        ordered(helper, "res != 0 || params.len() != 28", "RmControlHeader::decode(reply)",
                "hdr.client != client", "hdr.object != object", "hdr.cmd != NV0073_CMD_DP_CTRL",
                "hdr.status == 0", "hdr.status == NOT_SUPPORTED.0", "body.len() != params.len()",
                "!nv_rs_core::le::idx::eq(&body[..12], &params[..12])", "return false;",
                "fw::copy(&mut params[0x10..0x18], &body[0x10..0x18]);")
        self.assertEqual(helper.count("fw::copy("), 1)
        self.assertIn("assert!(!control_copies_params_on_error(0x0073_1343, busy))", FW)


    def test_probe_reply_keeps_the_request_and_status(self):
        ordered(function(R, "pre"), "else if kernel_caller && m.class ==",
                "NV04_DISPLAY_COMMON", "matches!(cmd, 0x0073_0108 | 0x0073_1383)",
                "g.rm_modeset_probe_staged(", "g.rm_control_with_copyback_staged(")
        ordered(function(G, "rm_modeset_probe_staged"), "self.rm_control_with_reply(",
                "ControlHeader::ModesetProbe")
        ordered(function(G, "rm_control_with_reply"), "rpc?;", "let result = rm_control_reply(",
                "ControlHeader::ModesetProbe", "matches!(result, Ok((_, false)))",
                "modeset_probe_error_fields(", "result }")
        probe = function(G, "modeset_probe_error_fields")
        ordered(probe, "res != 0", "RmControlHeader::decode(reply)",
                "hdr.client != client", "hdr.object != object", "hdr.cmd != cmd",
                "hdr.status == 0", "hdr.status == NOT_SUPPORTED.0", "body.len() != params.len()",
                "(0x0073_0108, 16) if hdr.status == NOT_READY.0",
                "eq(&body[..8], &params[..8])", "fw::copy(&mut params[12..16], &body[12..16]);",
                "(0x0073_1383, 24)", "eq(&body[..12], &params[..12])",
                "fw::copy(&mut params[12..16], &body[12..16]);",
                "fw::copy(&mut params[20..24], &body[20..24]);")
        self.assertEqual(probe.count("fw::copy("), 3)

if __name__ == "__main__":
    unittest.main()
