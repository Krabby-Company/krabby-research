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
#: the differences :func:`load` can be told to allow: the knee's bands widened on 12-27 (``2026-12-27_p6c_knee_range``), and
#: the hip pot's play reaches 0 since 12-28 (``2026-12-28_p6_hip_ends``)
HIP_PLAY_12_28 = ("bands.contract.hip_pot.play_mm",)
KNEE_BANDS_12_27 = ("bands.contract.knee_hall.home_error_mm", "bands.contract.knee_hall.limit_lo_inset_mm",
                    "bands.law.knee.f_hold", "bands.law.knee.i_idle")
#: the inputs :func:`switch_off` takes from the network (Nick 12-27): each knee's limits, and the limit flags that never
#: came on in P6c's first round, whose spread is so small that one coming on reads as the largest value an input can have
SWITCHED_OFF = ("knee_limit_lo_rod", "knee_limit_hi_rod", "knee_limit_lo_angle", "knee_limit_hi_angle",
                "hip_at_upper", "knee_at_lower", "knee_at_upper")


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


def readings(contract: dict) -> tuple[dict, list]:
    """Each field's columns in the observation now, and for every column of the whole observation, history and memory
    included, the column its reading has now."""
    lay = contract["layout"]
    column, n = {}, 0
    for f in lay["frame"] + lay["limits"] + lay["command"]["stand"]:
        column[f["name"]] = list(range(n, n + f["n"]))
        n += f["n"]
    frame = [c for f in lay["frame"] for c in column[f["name"]]]
    memory = [c for name in lay["memory"]["stand"]["fields"] for c in column[name]]
    return column, list(range(n)) + frame * contract["history_ticks"] + memory * lay["memory"]["stand"]["snapshots"]


def switch_off(net: StandNet, contract: dict) -> list:
    """Take :data:`SWITCHED_OFF` from the network, now and in the past it is shown: their weights are 0, and training
    leaves them at 0. Returns their columns."""
    column, reading = readings(contract)
    off = {c for name in SWITCHED_OFF for c in column[name]}
    cols = [i for i, c in enumerate(reading) if c in off]
    weight = net.layers[0].weight
    weight.data[:, cols] = 0.0
    weight.register_hook(lambda g: g.index_fill(1, torch.tensor(cols, device=g.device), 0.0))
    return cols


def capped(duty: torch.Tensor, cap_h: torch.Tensor, cap_k: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    """The network's ``(N, 12)`` as the hips' and the knees' duties, each cut to its robot's cap ``(N, 1)`` as the
    actuator cuts it (``DutyActuator.on_actions``)."""
    return tuple(torch.maximum(torch.minimum(d, cap), -cap) for d, cap in ((duty[:, :6], cap_h), (duty[:, 6:], cap_k)))


def _difference(a, b, name: str, allow=()) -> str | None:
    """The first place two JSON values differ, those named in ``allow`` aside, or None."""
    if name in allow:
        return None
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            d = _difference(a.get(k), b.get(k), f"{name}.{k}", allow)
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


def load(path, config: dict, device="cpu", knee_bands_before_12_27: bool = False,
         hip_play_before_12_28: bool = False) -> tuple[StandNet, dict]:
    """The network at ``path`` and its checkpoint; refuses one trained with anything in :data:`MUST_MATCH` other than
    this run's ``config``, except, if told so, :data:`KNEE_BANDS_12_27` and :data:`HIP_PLAY_12_28`."""
    allow = (KNEE_BANDS_12_27 if knee_bands_before_12_27 else ()) + (HIP_PLAY_12_28 if hip_play_before_12_28 else ())
    ck = torch.load(path, map_location=device, weights_only=True)
    for key, value in _plain(config).items():
        diff = _difference(ck.get(key), value, key, allow)
        if diff:
            raise ValueError(f"{path} doesn't match this run: its {diff}")
    net = StandNet().to(device)
    net.load_state_dict(ck.pop("net"))
    return net.eval(), ck
