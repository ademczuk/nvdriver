"""Check which RM operations the two Rust slow paths actually dispatch."""
from pathlib import Path
import unittest

RM = Path(__file__).resolve().parents[2] / "src/nvidia/src/rmapi"


class Fallback(unittest.TestCase):
    def test_registration_poll_and_set(self):
        node = (RM / "node.rs").read_text()
        gpu = (RM / "gpu.rs").read_text()
        reg, rest = node.split("0x00da_0003 => {", 1)[1].split("0x00da_0004 => {", 1)
        self.assertIn(".raise_semsurf_value(", reg)
        self.assertNotIn(".write_semsurf_value(", reg)
        self.assertIn(".write_semsurf_value(", rest.split("0x00da_0005 => {", 1)[0])
        poll = gpu.split("pub fn poll_semsurf_waiters(", 1)[1].split("\n    }", 1)[0]
        self.assertIn("self.poll_semsurf_waiters_checked(", poll)
        poll = gpu.split("pub fn poll_semsurf_waiters_checked(", 1)[1].split("\n    }", 1)[0]
        self.assertIn("Self::raise_semsurf_value_in(", poll)
        self.assertNotIn("Self::write_semsurf_value_in(", poll)
        raise_body = gpu.split("fn raise_semsurf_value_in(", 1)[1].split("\n    }", 1)[0]
        self.assertIn("kernel_cmpxchg_u64(", raise_body)
        self.assertIn("kernel_cmpxchg_u32(", raise_body)
        self.assertNotIn("kernel_write(", raise_body)


if __name__ == "__main__":
    unittest.main()
