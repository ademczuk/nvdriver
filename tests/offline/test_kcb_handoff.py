"""Model the empty-ring handoff using the barriers in KcbQueue (Rust source only)."""
from itertools import permutations
from pathlib import Path
import re
import unittest

SOURCE = Path(__file__).resolve().parents[2] / "src/nvidia/kernel/ga10x_events.rs"


class KcbHandoff(unittest.TestCase):
    def test_empty_recheck(self):
        src = re.sub(r"//[^\n]*", "", SOURCE.read_text())
        for name in ("queue_reserved", "queue_with_reserve"):
            queue = src.split("fn " + name + "(", 1)[1].split("\n    }", 1)[0]
            self.assertIn("self.tail.store(tail.wrapping_add(1), Ordering::Release)", queue)
        pending = src.split("fn has_pending(", 1)[1].split("\n    }", 1)[0]
        self.assertIn("self.head.load(Ordering::Acquire) != self.tail.load(Ordering::Acquire)", pending)
        dispatch = src.split("fn dispatch(&self)", 1)[1].split("\n    }", 1)[0]
        before, _ = dispatch.split("self.draining.swap(true, Ordering::AcqRel)")
        _, after = dispatch.split("self.draining.store(false, Ordering::Release);")
        recheck, _ = after.split("if !self.has_pending()")
        fence = "core::sync::atomic::fence(Ordering::SeqCst);"
        # One publication after the last locked empty check. Allow either
        # store to become visible after the other-location read absent a
        # full fence. This explores store buffering, not all Rust executions.
        for order in permutations(("publish", "claim", "clear", "check")):
            pos = order.index
            if fence in before and pos("publish") > pos("claim"):
                continue
            if fence in recheck and pos("clear") > pos("check"):
                continue
            saw_busy = pos("claim") < pos("clear")
            saw_empty = pos("check") < pos("publish")
            self.assertFalse(saw_busy and saw_empty, order)


if __name__ == "__main__":
    unittest.main()
