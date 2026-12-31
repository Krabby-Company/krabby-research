#!/usr/bin/env python3
"""Step 2: does the stand's 40 s memory running out cause its slow sink? P6c's long hold, with the memory handled differently.

  drift.py --arm as_is|slow|kept --out DIR --seed N --ckpt PATH --hold-s 60 [net_checks.py's options]   (Isaac's python)
  drift.py --self-test

``as_is``: the contract's memory, which slides every tick. ``slow``: 50 snapshots, one added every 0.8 s, the oldest dropped.
``kept``: the same, but once full it drops the oldest snapshot that is NOT from the rise. ``slow`` and ``kept`` are the same
until the first rise snapshot would be dropped, 40 s after the start, so their two runs must match to there.
"""
import sys
from pathlib import Path

import torch

NET_CHECKS = Path(__file__).resolve().parents[2] / "2026-12-22_p6c_stand_net/scripts/net_checks.py"


class Snapshots:
    """The network's memory ``(N, count * width)``, oldest first, refreshed every ``every`` ticks."""

    def __init__(self, count, every, keep_rise):
        self.count, self.every, self.keep, self.k, self.mem = count, every, keep_rise, 0, None

    def step(self, contract_memory, phase, restarted):
        """``restarted``: the robot's own builder starts afresh this tick (its memory is then all one row)."""
        new = contract_memory.view(contract_memory.shape[0], self.count, -1)
        if self.mem is None:
            self.mem, self.rise = new.clone(), torch.zeros(new.shape[:2], dtype=torch.bool, device=new.device)
            self.row_in_rise = phase == 0
        elif self.k % self.every == 0:
            # drop one: the oldest that isn't kept (argmin finds the first False), or simply the oldest
            drop = self.rise.int().argmin(1) if self.keep else torch.zeros(len(new), dtype=torch.long, device=new.device)
            at = torch.arange(self.count, device=new.device)[None].expand(len(new), -1)
            take = (at + (at >= drop[:, None])).clamp_max(self.count - 1)
            self.mem = self.mem.gather(1, take[..., None].expand_as(self.mem)).clone()
            self.rise = self.rise.gather(1, take).clone()
            self.mem[:, -1], self.rise[:, -1] = new[:, -1], self.row_in_rise
            self.row_in_rise = phase == 0                          # the row the next refresh adds is this tick's
        if bool(restarted.any()):
            self.mem = torch.where(restarted[:, None, None], new, self.mem)
            self.rise = self.rise & ~restarted[:, None]
        self.k += 1
        return self.mem.flatten(1)


def self_test():
    """On made-up rows that hold their own tick number, against the contract's sliding memory."""
    N, C, EV, ramp = 3, 50, 40, torch.tensor([600, 750, 1000])
    tick = lambda t: torch.full((N, 1), float(max(t, 0)))
    window = lambda t: torch.cat([tick(t - EV * j) for j in range(C, 0, -1)], 1)
    slow, kept, none = Snapshots(C, EV, False), Snapshots(C, EV, True), torch.zeros(N, dtype=torch.bool)
    for t in range(3600):
        phase = (t >= ramp).int()
        a, b = slow.step(window(t), phase, none), kept.step(window(t), phase, none)
        assert torch.equal(a, window(t - t % EV)), t                 # the contract's own memory, held for 0.8 s
        if t < 2000 + EV:
            assert torch.equal(a, b), t
    for n in range(N):
        rise = torch.arange(0, float(ramp[n]), EV)
        want = torch.cat([rise, window(3560)[n][-(C - len(rise)):]])
        assert torch.equal(b[n], want), (n, b[n], want)
    print("self-test passed: slow is the contract's memory held 0.8 s; kept differs only after 40 s and holds the whole rise")


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        self_test()
        sys.exit()
    i = sys.argv.index("--arm")
    arm = sys.argv[i + 1]
    assert arm in ("as_is", "slow", "kept"), arm
    del sys.argv[i:i + 2]

    def arm_driver(drive, CR):
        if arm == "as_is":
            return drive
        mem = CR.CONTRACT["layout"]["memory"]["stand"]
        n = {f["name"]: int(f["n"]) for f in CR.CONTRACT["layout"]["frame"] + CR.CONTRACT["layout"]["command"]["stand"]}
        count, size = int(mem["snapshots"]), int(mem["snapshots"]) * sum(n[f] for f in mem["fields"])
        snaps, stopped = Snapshots(count, int(mem["every_ticks"]), arm == "kept"), torch.zeros(CR.N, dtype=torch.bool, device=CR.dev)

        def step(obs, s):
            held = snaps.step(obs[:, -size:], s["phase"], stopped)
            stopped[:] = s["bits"] != 0
            return drive(torch.cat([obs[:, :-size], held], 1), s)
        return step

    # the network was trained before 12-28, when the simulated hip sensor's play started at 2 mm, not 0: the scorer's own
    # switch for exactly that. Everything else must still match.
    text, line, label = NET_CHECKS.read_text(), "drive, servo_cfg = CR.scoring_driver()\n", '"--unwind-s", "4")'
    assert text.count(line) == 1 and text.count(label) == 1, "net_checks.py changed: the memory can't be put in"
    text = text.replace(label, label[:-1] + ', "--hip-play-before-12-28")')
    print("ARM", arm, flush=True)
    exec(compile(text.replace(line, line + "drive = arm_driver(drive, CR)\n"), str(NET_CHECKS), "exec"),
         {"__name__": "__main__", "__file__": str(NET_CHECKS), "arm_driver": arm_driver})
