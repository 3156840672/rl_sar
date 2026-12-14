#!/usr/bin/env python3
"""Export the actor of an rsl_rl training checkpoint to TorchScript / ONNX.

The ``model_*.pt`` files saved by rsl_rl during training are dictionaries
(``actor_state_dict``, ``critic_state_dict``, ``optimizer_state_dict``, ``iter``),
which cannot be loaded by rl_sar. This script rebuilds the actor MLP from the
``actor_state_dict`` shapes, loads the weights and writes

    <checkpoint_dir>/exported/policy.pt     (TorchScript, loaded by rl_sar default)
    <checkpoint_dir>/exported/policy.onnx   (opset 18, input "obs" -> output "actions")

Usage:
    python tools/export_rsl_checkpoint.py path/to/model_700.pt [--out DIR] [--onnx]
"""

import argparse
import os

import torch
import torch.nn as nn


class ExportPolicy(nn.Module):
    """Same layout as rsl_rl's _TorchMLPModel / _OnnxMLPModel for MLP policies."""

    def __init__(self, mlp: nn.Module) -> None:
        super().__init__()
        self.obs_normalizer = nn.Identity()  # obs_normalization=false in this run
        self.mlp = mlp
        self.deterministic_output = nn.Identity()  # Gaussian scalar std -> mean = mlp output

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.deterministic_output(self.mlp(self.obs_normalizer(obs)))

    @torch.jit.export
    def reset(self) -> None:
        pass


def build_mlp(state_dict: dict) -> nn.Module:
    """Rebuild the MLP from ``mlp.<i>.weight`` keys (Linear/ELU alternating)."""
    linears = []
    for key in state_dict:
        if key.startswith("mlp.") and key.endswith(".weight"):
            idx = int(key.split(".")[1])
            linears.append(idx)
    linears.sort()

    layers = []
    for i, idx in enumerate(linears):
        nxt = linears[i + 1] if i + 1 < len(linears) else None
        w = state_dict[f"mlp.{idx}.weight"]
        b = state_dict[f"mlp.{idx}.bias"]
        layers.append(nn.Linear(w.shape[1], w.shape[0]))
        if nxt is not None:
            if nxt != idx + 2:
                raise ValueError(f"unexpected layer gap: mlp.{idx} -> mlp.{nxt}")
            layers.append(nn.ELU())  # rsl_rl MLPModel activation for this run
    return nn.Sequential(*layers)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("checkpoint", help="path to model_XXXX.pt")
    parser.add_argument("--out", default=None, help="output dir (default: <ckpt_dir>/exported)")
    parser.add_argument("--onnx", action="store_true", help="also export ONNX")
    args = parser.parse_args()

    ckpt_path = os.path.abspath(args.checkpoint)
    out_dir = args.out or os.path.join(os.path.dirname(ckpt_path), "exported")
    os.makedirs(out_dir, exist_ok=True)

    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    actor = ckpt["actor_state_dict"]
    if any(k.startswith("obs_normalizer.") for k in actor):
        raise SystemExit(
            "checkpoint has observation normalization (actor_obs_normalizer) - "
            "export with robot_lab play.py instead"
        )

    mlp = build_mlp(actor)
    policy = ExportPolicy(mlp)
    # the distribution std is a training-only parameter; the deterministic export drops it
    weights = {k: v for k, v in actor.items() if not k.startswith("distribution.")}
    missing, unexpected = policy.load_state_dict(weights, strict=False)
    if missing or unexpected:
        raise SystemExit(f"state_dict mismatch: missing={missing} unexpected={unexpected}")
    policy.eval()

    obs_dim = mlp[0].in_features
    act_dim = mlp[-1].out_features
    print(f"checkpoint : {ckpt_path}  (iter={ckpt.get('iter')})")
    print(f"actor      : obs {obs_dim} -> actions {act_dim}, hidden {[l.out_features for l in mlp if isinstance(l, nn.Linear)][1:-1]}")

    jit_path = os.path.join(out_dir, "policy.pt")
    with torch.no_grad():
        scripted = torch.jit.script(policy)
    scripted.save(jit_path)
    print(f"[OK] TorchScript -> {jit_path} ({os.path.getsize(jit_path)} bytes)")

    if args.onnx:
        onnx_path = os.path.join(out_dir, "policy.onnx")
        dummy = torch.zeros(1, obs_dim)
        torch.onnx.export(
            policy,
            (dummy,),
            onnx_path,
            export_params=True,
            opset_version=18,
            input_names=["obs"],
            output_names=["actions"],
            dynamic_axes=None,  # batch = 1, fixed
        )
        try:  # torch may split weights into an external .data file
            import onnx

            model = onnx.load(onnx_path)
            onnx.save_model(model, onnx_path, save_as_external_data=False)
            data_file = onnx_path + ".data"
            if os.path.exists(data_file):
                os.remove(data_file)
        except ImportError:
            pass
        print(f"[OK] ONNX        -> {onnx_path} ({os.path.getsize(onnx_path)} bytes)")

    # sanity check: TorchScript vs eager on a random observation
    with torch.no_grad():
        x = torch.randn(1, obs_dim)
        eager = policy(x)
        loaded = torch.jit.load(jit_path)
        traced = loaded(x)
    print(f"[check] max|eager - jit| = {(eager - traced).abs().max().item():.3e}")


if __name__ == "__main__":
    main()
