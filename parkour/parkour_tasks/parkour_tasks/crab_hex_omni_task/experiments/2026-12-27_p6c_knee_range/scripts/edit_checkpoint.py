#!/usr/bin/env python3
"""Writes P6c's network with its knee-limit inputs switched off (``stand_net.SWITCHED_OFF``) and nothing trained: the
fine-tune's starting point, scored as a baseline. ``train.py --start`` makes the same edit itself.

  python edit_checkpoint.py OUT.pt        (needs torch, not Isaac)
"""
import importlib.util
import json
import sys
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
P6C, REPO = HERE.parents[1] / "2026-12-22_p6c_stand_net", HERE.parents[6]
spec = importlib.util.spec_from_file_location("stand_net", P6C / "scripts/stand_net.py")
stand_net = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stand_net)

ckpt = P6C / "head/model_150.pt"
config = {k: v for k, v in torch.load(ckpt, weights_only=True, map_location="cpu").items() if k in stand_net.MUST_MATCH}
net, ck = stand_net.load(ckpt, config)
off = stand_net.switch_off(net, json.loads((REPO / "firmware/stm/obs_contract.json").read_text()))
stand_net.save(sys.argv[1], net, config, round=ck["round"], args={**ck["args"], "switched_off": list(stand_net.SWITCHED_OFF)})
print(f"{sys.argv[1]}: {len(off)} of {stand_net.N_OBS} inputs switched off")
