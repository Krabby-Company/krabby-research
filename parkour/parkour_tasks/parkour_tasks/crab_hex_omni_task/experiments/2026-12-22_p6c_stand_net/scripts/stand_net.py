"""P6c's stand network and its checkpoint, apart from Isaac (``train.py`` trains it, ``check_rise.py --servo net``
scores it, ``tests/unit/test_p6c_stand_net.py`` tests the refusal).

The input is the contract's stand observation and nothing else; the output is 12 duties, in the checkpoint's order. The
input's standardisation (fixed after the first training round) is part of the network.
"""
from __future__ import annotations

import json

import torch

N_OBS, HIDDEN, N_OUT = 2635, (512, 256, 128), 12
#: a standardised reading further out than this is cut to it, as in the memory test
INPUT_CLAMP = 6.0
#: what a checkpoint was trained with and a run must share: scoring refuses any difference
MUST_MATCH = ("contract_version", "action_mode", "bands", "label_gain", "label_unwind_s", "outputs")


class StandNet(torch.nn.Module):
    def __init__(self):
        super().__init__()
        sizes, layers = (N_OBS, *HIDDEN), []
        for a, b in zip(sizes, sizes[1:]):
            layers += [torch.nn.Linear(a, b), torch.nn.ELU()]
        self.layers = torch.nn.Sequential(*layers, torch.nn.Linear(sizes[-1], N_OUT))
        self.register_buffer("mean", torch.zeros(N_OBS))
        self.register_buffer("spread", torch.ones(N_OBS))

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.layers(((obs - self.mean) / self.spread).clamp(-INPUT_CLAMP, INPUT_CLAMP))


def capped(duty: torch.Tensor, cap_h: torch.Tensor, cap_k: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    """The network's ``(N, 12)`` as the hips' and the knees' duties, each cut to its robot's cap ``(N, 1)`` as the
    actuator cuts it (``DutyActuator.on_actions``)."""
    return tuple(torch.maximum(torch.minimum(d, cap), -cap) for d, cap in ((duty[:, :6], cap_h), (duty[:, 6:], cap_k)))


def _difference(a, b, name: str) -> str | None:
    """The first place two JSON values differ, or None."""
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            d = _difference(a.get(k), b.get(k), f"{name}.{k}")
            if d:
                return d
        return None
    return None if a == b else f"{name} is {a!r}, this run's {b!r}"


def _plain(config: dict) -> dict:
    """The :data:`MUST_MATCH` values as JSON has them (a tuple and a list are the same)."""
    return json.loads(json.dumps({k: config[k] for k in MUST_MATCH}))


def save(path, net: StandNet, config: dict, **extra) -> None:
    """``config``: the run's own :data:`MUST_MATCH` values; ``extra``: the round, the arguments."""
    torch.save({"net": net.state_dict(), **_plain(config), **extra}, path)


def load(path, config: dict, device="cpu") -> tuple[StandNet, dict]:
    """The network at ``path`` and its checkpoint; refuses one trained with anything in :data:`MUST_MATCH` other than
    this run's ``config``."""
    ck = torch.load(path, map_location=device, weights_only=True)
    for key, value in _plain(config).items():
        diff = _difference(ck.get(key), value, key)
        if diff:
            raise ValueError(f"{path} doesn't match this run: its {diff}")
    net = StandNet().to(device)
    net.load_state_dict(ck.pop("net"))
    return net.eval(), ck
