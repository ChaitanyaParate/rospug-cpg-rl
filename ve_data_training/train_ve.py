#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
train_ve.py -- SYNLOCO-VE Neural Velocity Estimator Training
=============================================================
Trains a 3-layer MLP with ELU activations to estimate trunk linear velocity
from a proprioceptive history, as described in Section 4.2 of the SYNLOCO-VE
paper (Zhang et al., 2024). Updated for the PMTG 16-dim Isaac Lab policy.

Architecture (per paper):
  Input  : hist_len x 50 (default: 50 x 50 = 2500-dim flattened)
  Hidden : 512 -> 256 -> 128  (all ELU)
  Output : 3-dim  (vx, vy, vz)
  Loss   : MSE (equation 13 in paper)

Per-step proprioceptive features (54-dim, obs[6:60]):
  obs[6:9]   = angular velocity (3)
  obs[9:12]  = projected gravity in body frame (3)
  obs[12:24] = joint positions rel to default (12)
  obs[24:36] = joint velocities (12)
  obs[36:52] = previous PMTG action (16)
  obs[52:60] = CPG phase sin/cos x 4 thighs (8)

Usage:
  # 50-step history (default, ~2.2s at 23 Hz)
  python3 pug_rl/train_ve.py

  # 30-step history (~1.3s at 23 Hz) - use with ve_dataset_h30/
  python3 pug_rl/train_ve.py --hist_len 30 --data_dir pug_rl/ve_dataset_h30

  # Evaluate saved checkpoint:
  python3 pug_rl/train_ve.py --eval
"""

import os
import sys
import argparse
import numpy as np

import torch
import torch.nn as nn
from torch.utils.data import Dataset, DataLoader, random_split
from torch.optim.lr_scheduler import CosineAnnealingLR

# Speedup: Enable TensorFloat-32 (TF32) on Ampere+ GPUs
torch.set_float32_matmul_precision("high")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ── Config ───────────────────────────────────────────────────────────────────────────────────
DEFAULT_HIST_LEN = 50  # steps of history (50 steps * 20 Hz ≈ 2.5s; or 30 steps ≈ 1.5s)
OBS_DIM = 54  # 54-dim proprioception per step (obs[6:60] from Isaac Lab env)
# = ang_vel(3) + gravity(3) + joint_pos(12) + joint_vel(12)
#   + prev_action(16) + cpg_phase(8)
OUTPUT_DIM = 3  # vx, vy, vz

DEFAULT_EPOCHS = 600
DEFAULT_LR = 2e-3  # Scaled up for larger batch size
DEFAULT_BATCH = 8192  # Increased for much faster throughput
DEFAULT_VAL_SPLIT = 0.2
HIDDEN_DIMS = [512, 256, 128]

DEFAULT_DATA_DIR = os.path.join(SCRIPT_DIR, "ve_dataset")
OUT_DIR = os.path.join(SCRIPT_DIR, "runs", "ve_estimator")
os.makedirs(OUT_DIR, exist_ok=True)

X_FILENAME = "X_train.npy"
Y_FILENAME = "Y_train.npy"


# ── Dataset ───────────────────────────────────────────────────────────────────


class VelocityDataset(Dataset):
    def __init__(self, X_path: str, Y_path: str):
        print(f"Loading X into memory: {X_path}")
        self.X = torch.from_numpy(np.load(X_path)).float()
        print(f"Loading Y into memory: {Y_path}")
        self.Y = torch.from_numpy(np.load(Y_path)).float()
        assert (
            self.X.shape[0] == self.Y.shape[0]
        ), f"X/Y length mismatch: {self.X.shape[0]} vs {self.Y.shape[0]}"
        print(
            f"Dataset: {self.X.shape[0]:,} samples | "
            f"X={self.X.shape} | Y={self.Y.shape}"
        )

    def __len__(self):
        return self.X.shape[0]

    def __getitem__(self, idx):
        return self.X[idx], self.Y[idx]


# ── Model ─────────────────────────────────────────────────────────────────────


class VelocityEstimatorMLP(nn.Module):
    """
    SYNLOCO-VE velocity estimator: 3-layer MLP with ELU (Section 4.2).
    Hidden dims: 512 -> 256 -> 128.
    Input: hist_len * obs_dim  (default: 50 * 54 = 2700)
    """

    def __init__(
        self,
        input_dim,
        hidden_dims=None,
        output_dim=OUTPUT_DIM,
        dropout=0.0,
    ):
        super(VelocityEstimatorMLP, self).__init__()
        if hidden_dims is None:
            hidden_dims = HIDDEN_DIMS

        layers = []
        in_d = input_dim
        for h in hidden_dims:
            layers += [nn.Linear(in_d, h), nn.ELU()]
            if dropout > 0.0:
                layers.append(nn.Dropout(p=dropout))
            in_d = h
        layers.append(nn.Linear(in_d, output_dim))
        self.net = nn.Sequential(*layers)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)


# ── Training ──────────────────────────────────────────────────────────────────


def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Device: {device}")

    hist_len = args.hist_len
    input_dim = hist_len * OBS_DIM
    data_dir = args.data_dir

    print(f"hist_len={hist_len}  obs_dim={OBS_DIM}  input_dim={input_dim}")
    print(f"data_dir={data_dir}")

    # Load dataset
    x_file = os.path.join(data_dir, X_FILENAME)
    y_file = os.path.join(data_dir, Y_FILENAME)
    if not os.path.exists(x_file):
        print(f"ERROR: No dataset found at {x_file}")
        print("Run collect_ve_data_isaac.py first.")
        sys.exit(1)

    dataset = VelocityDataset(x_file, y_file)

    # Validate that loaded data matches expected input_dim
    sample_x, _ = dataset[0]
    if sample_x.shape[0] != input_dim:
        print(f"ERROR: Dataset input_dim={sample_x.shape[0]} but expected {input_dim}")
        print(f"  hist_len={hist_len}, obs_dim={OBS_DIM}")
        print(
            f"  Use matching --hist_len and --data_dir (ve_dataset/ or ve_dataset_h30/)"
        )
        sys.exit(1)

    n_val = int(len(dataset) * args.val_split)
    n_train = len(dataset) - n_val
    train_ds, val_ds = random_split(dataset, [n_train, n_val])

    # PyTorch DataLoader with batch=8192 calls __getitem__ 8,192 times and stacks in Python.
    # We bypass this entirely with a direct tensor slicer.
    def fast_dataloader(ds, subset_indices, batch_size, shuffle=True):
        idx = torch.tensor(subset_indices, dtype=torch.long)
        n = len(idx)
        while True:
            if shuffle:
                idx = idx[torch.randperm(n)]
            for i in range(0, n, batch_size):
                batch_idx = idx[i : i + batch_size]
                # Slice directly from the pre-loaded RAM tensor and send to GPU
                yield ds.X[batch_idx], ds.Y[batch_idx]
            break

    train_indices = train_ds.indices
    val_indices = val_ds.indices

    # Model
    model = VelocityEstimatorMLP(input_dim=input_dim, dropout=args.dropout).to(device)
    print(f"Model params: {sum(p.numel() for p in model.parameters()):,}")

    if args.resume:
        ckpt_path = os.path.join(OUT_DIR, "ve_best.pt")
        if os.path.exists(ckpt_path):
            ckpt = torch.load(ckpt_path, map_location=device, weights_only=True)
            if "model_state_dict" in ckpt:
                model.load_state_dict(ckpt["model_state_dict"])
            else:
                model.load_state_dict(ckpt)
            print(f"Resumed weights from {ckpt_path}")
        else:
            print(
                f"WARNING: --resume specified but {ckpt_path} not found. Starting from scratch."
            )

    optimizer = torch.optim.Adam(
        model.parameters(), lr=args.lr, weight_decay=args.weight_decay
    )
    scheduler = CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=1e-6)
    loss_fn = nn.MSELoss()

    best_val = float("inf")

    for epoch in range(1, args.epochs + 1):
        # ── Train ──
        model.train()
        train_loss = 0.0
        for X_batch, Y_batch in fast_dataloader(
            dataset, train_indices, args.batch, shuffle=True
        ):
            X_batch, Y_batch = X_batch.to(device, non_blocking=True), Y_batch.to(
                device, non_blocking=True
            )
            pred = model(X_batch)
            loss = loss_fn(pred, Y_batch)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            train_loss += loss.item() * X_batch.shape[0]
        train_loss /= n_train

        # ── Validate ──
        model.eval()
        val_loss = 0.0
        with torch.no_grad():
            for X_batch, Y_batch in fast_dataloader(
                dataset, val_indices, args.batch * 2, shuffle=False
            ):
                X_batch, Y_batch = X_batch.to(device, non_blocking=True), Y_batch.to(
                    device, non_blocking=True
                )
                pred = model(X_batch)
                val_loss += loss_fn(pred, Y_batch).item() * X_batch.shape[0]
        val_loss /= n_val

        scheduler.step()

        if epoch % 10 == 0 or epoch == 1:
            print(
                f"Epoch {epoch:4d}/{args.epochs}  "
                f"train_loss={train_loss:.6f}  val_loss={val_loss:.6f}  "
                f"lr={scheduler.get_last_lr()[0]:.2e}"
            )

        # Save best
        if val_loss < best_val:
            best_val = val_loss
            ckpt_path = os.path.join(OUT_DIR, "ve_best.pt")
            torch.save(
                {
                    "epoch": epoch,
                    "model_state_dict": model.state_dict(),
                    "val_loss": best_val,
                    "input_dim": input_dim,
                    "hidden_dims": HIDDEN_DIMS,
                    "output_dim": OUTPUT_DIM,
                    "hist_len": hist_len,
                    "obs_dim": OBS_DIM,
                },
                ckpt_path,
            )

    print(f"\nTraining complete. Best val_loss={best_val:.6f}")
    print(f"Model saved to {OUT_DIR}/ve_best.pt")
    print(f"hist_len={hist_len}  obs_dim={OBS_DIM}  input_dim={input_dim}")

    # Also export a TorchScript version for deployment
    model.eval()
    scripted = torch.jit.script(model.cpu())
    ts_path = os.path.join(OUT_DIR, "ve_best_scripted.pt")
    scripted.save(ts_path)
    print(f"TorchScript model saved to {ts_path}")

    # Also export an ONNX version for ORT inference on hardware
    onnx_path = os.path.join(OUT_DIR, "ve_best_scripted.onnx")
    dummy_input = torch.randn(1, input_dim)
    torch.onnx.export(
        model, dummy_input, onnx_path, input_names=["input"], output_names=["output"]
    )
    print(f"ONNX model saved to {onnx_path}")


# ── Evaluation ────────────────────────────────────────────────────────────────


def evaluate(args):
    """Quick inference benchmark on validation set."""
    ckpt_path = os.path.join(OUT_DIR, "ve_best.pt")
    if not os.path.exists(ckpt_path):
        print("No checkpoint found. Train first.")
        sys.exit(1)

    ckpt = torch.load(ckpt_path, map_location="cpu")
    model = VelocityEstimatorMLP(
        input_dim=ckpt["input_dim"],
        hidden_dims=ckpt["hidden_dims"],
        output_dim=ckpt["output_dim"],
    )
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()
    print(
        f"Loaded checkpoint from epoch {ckpt['epoch']}, val_loss={ckpt['val_loss']:.6f}"
    )

    x_file = os.path.join(args.data_dir, X_FILENAME)
    y_file = os.path.join(args.data_dir, Y_FILENAME)
    if not os.path.exists(x_file):
        print("No dataset found for evaluation. Run collect_ve_data.py first.")
        return

    X = torch.from_numpy(np.load(x_file)).float()
    Y = torch.from_numpy(np.load(y_file)).float()

    with torch.no_grad():
        pred = model(X[:10_000])
    mae_vx = (pred[:, 0] - Y[:10_000, 0]).abs().mean().item()
    mae_vy = (pred[:, 1] - Y[:10_000, 1]).abs().mean().item()
    mae_vz = (pred[:, 2] - Y[:10_000, 2]).abs().mean().item()
    print(
        f"MAE on 10k samples | vx={mae_vx:.4f} m/s | vy={mae_vy:.4f} m/s | vz={mae_vz:.4f} m/s"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Train SYNLOCO-VE Velocity Estimator")
    parser.add_argument(
        "--hist_len",
        type=int,
        default=DEFAULT_HIST_LEN,
        help="History window length (50=~2.2s at 23Hz, 30=~1.3s at 23Hz)",
    )
    parser.add_argument(
        "--data_dir",
        type=str,
        default=DEFAULT_DATA_DIR,
        help="Dataset directory (contains X_train.npy + Y_train.npy)",
    )
    parser.add_argument("--epochs", type=int, default=DEFAULT_EPOCHS)
    parser.add_argument("--lr", type=float, default=DEFAULT_LR)
    parser.add_argument("--batch", type=int, default=DEFAULT_BATCH)
    parser.add_argument("--val_split", type=float, default=DEFAULT_VAL_SPLIT)
    parser.add_argument(
        "--dropout",
        type=float,
        default=0.2,
        help="Dropout probability for regularization",
    )
    parser.add_argument(
        "--weight_decay", type=float, default=1e-4, help="L2 regularization penalty"
    )
    parser.add_argument(
        "--eval",
        action="store_true",
        help="Run evaluation on saved checkpoint instead of training",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help="Resume training from ve_best.pt if it exists",
    )
    args = parser.parse_args()

    if args.eval:
        evaluate(args)
    else:
        train(args)
