#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
train_ve.py -- SYNLOCO-VE Neural Velocity Estimator Training
=============================================================
Trains a 3-layer MLP with ELU activations to estimate trunk linear velocity
from a 50-step proprioceptive history, exactly as described in Section 4.2
of the SYNLOCO-VE paper (Zhang et al., 2024).

Architecture (per paper):
  Input  : 50 x 42 = 2100-dim flattened history
  Hidden : 512 -> 256 -> 128  (all ELU)
  Output : 3-dim  (vx, vy, vz)
  Loss   : MSE (equation 13 in paper)

Usage:
  python3 pug_rl/train_ve.py                     # train from ve_dataset/
  python3 pug_rl/train_ve.py --epochs 100 --lr 3e-4
"""

import os
import sys
import argparse
import numpy as np

import torch
import torch.nn as nn
from torch.utils.data import Dataset, DataLoader, random_split
from torch.optim.lr_scheduler import CosineAnnealingLR

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ── Config ────────────────────────────────────────────────────────────────────
HIST_LEN  = 50
OBS_DIM   = 42          # 42-dim proprioception per step (see collect_ve_data.py)
INPUT_DIM = HIST_LEN * OBS_DIM   # 2100
OUTPUT_DIM = 3

DEFAULT_EPOCHS    = 200
DEFAULT_LR        = 3e-4
DEFAULT_BATCH     = 1024
DEFAULT_VAL_SPLIT = 0.1
HIDDEN_DIMS       = [512, 256, 128]

DATA_DIR = os.path.join(SCRIPT_DIR, "ve_dataset")
OUT_DIR  = os.path.join(SCRIPT_DIR, "runs", "ve_estimator")
os.makedirs(OUT_DIR, exist_ok=True)

X_FILENAME = "X_train.npy"
Y_FILENAME = "Y_train.npy"


# ── Dataset ───────────────────────────────────────────────────────────────────

class VelocityDataset(Dataset):
    def __init__(self, X_path: str, Y_path: str):
        print(f"Loading X: {X_path}")
        self.X = np.load(X_path, mmap_mode='r')
        print(f"Loading Y: {Y_path}")
        self.Y = np.load(Y_path, mmap_mode='r')
        assert self.X.shape[0] == self.Y.shape[0], \
            f"X/Y length mismatch: {self.X.shape[0]} vs {self.Y.shape[0]}"
        print(f"Dataset: {self.X.shape[0]:,} samples | "
              f"X={self.X.shape} | Y={self.Y.shape}")

    def __len__(self):
        return self.X.shape[0]

    def __getitem__(self, idx):
        return torch.from_numpy(self.X[idx].copy()).float(), torch.from_numpy(self.Y[idx].copy()).float()


# ── Model ─────────────────────────────────────────────────────────────────────

class VelocityEstimatorMLP(nn.Module):
    """
    SYNLOCO-VE velocity estimator: 3-layer MLP with ELU (Section 4.2).
    Hidden dims: 512 -> 256 -> 128.
    """
    def __init__(self, input_dim: int = INPUT_DIM,
                 hidden_dims: list = None,
                 output_dim: int = OUTPUT_DIM):
        super().__init__()
        if hidden_dims is None:
            hidden_dims = HIDDEN_DIMS

        layers = []
        in_d = input_dim
        for h in hidden_dims:
            layers += [nn.Linear(in_d, h), nn.ELU()]
            in_d = h
        layers.append(nn.Linear(in_d, output_dim))
        self.net = nn.Sequential(*layers)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)


# ── Training ──────────────────────────────────────────────────────────────────

def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Device: {device}")

    # Load dataset
    x_file = os.path.join(DATA_DIR, X_FILENAME)
    y_file = os.path.join(DATA_DIR, Y_FILENAME)
    if not os.path.exists(x_file):
        print(f"ERROR: No dataset found at {x_file}")
        print("Run collect_ve_data.py first.")
        sys.exit(1)

    dataset = VelocityDataset(x_file, y_file)

    n_val = int(len(dataset) * args.val_split)
    n_train = len(dataset) - n_val
    train_ds, val_ds = random_split(dataset, [n_train, n_val])

    train_loader = DataLoader(train_ds, batch_size=args.batch,
                              shuffle=True, num_workers=2, pin_memory=False)
    val_loader   = DataLoader(val_ds, batch_size=args.batch * 2,
                              shuffle=False, num_workers=2, pin_memory=False)

    # Model
    model = VelocityEstimatorMLP().to(device)
    print(f"Model params: {sum(p.numel() for p in model.parameters()):,}")

    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr)
    scheduler = CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=1e-6)
    loss_fn   = nn.MSELoss()

    best_val = float('inf')

    for epoch in range(1, args.epochs + 1):
        # ── Train ──
        model.train()
        train_loss = 0.0
        for X_batch, Y_batch in train_loader:
            X_batch, Y_batch = X_batch.to(device), Y_batch.to(device)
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
            for X_batch, Y_batch in val_loader:
                X_batch, Y_batch = X_batch.to(device), Y_batch.to(device)
                pred = model(X_batch)
                val_loss += loss_fn(pred, Y_batch).item() * X_batch.shape[0]
        val_loss /= n_val

        scheduler.step()

        if epoch % 10 == 0 or epoch == 1:
            print(f"Epoch {epoch:4d}/{args.epochs}  "
                  f"train_loss={train_loss:.6f}  val_loss={val_loss:.6f}  "
                  f"lr={scheduler.get_last_lr()[0]:.2e}")

        # Save best
        if val_loss < best_val:
            best_val = val_loss
            ckpt_path = os.path.join(OUT_DIR, "ve_best.pt")
            torch.save({
                'epoch': epoch,
                'model_state_dict': model.state_dict(),
                'val_loss': best_val,
                'input_dim': INPUT_DIM,
                'hidden_dims': HIDDEN_DIMS,
                'output_dim': OUTPUT_DIM,
                'hist_len': HIST_LEN,
                'obs_dim': OBS_DIM,
            }, ckpt_path)

    print(f"\nTraining complete. Best val_loss={best_val:.6f}")
    print(f"Model saved to {OUT_DIR}/ve_best.pt")

    # Also export a TorchScript version for deployment
    model.eval()
    scripted = torch.jit.script(model.cpu())
    ts_path  = os.path.join(OUT_DIR, "ve_best_scripted.pt")
    scripted.save(ts_path)
    print(f"TorchScript model saved to {ts_path}")


# ── Evaluation ────────────────────────────────────────────────────────────────

def evaluate(args):
    """Quick inference benchmark on validation set."""
    ckpt_path = os.path.join(OUT_DIR, "ve_best.pt")
    if not os.path.exists(ckpt_path):
        print("No checkpoint found. Train first.")
        sys.exit(1)

    ckpt = torch.load(ckpt_path, map_location='cpu')
    model = VelocityEstimatorMLP(
        input_dim=ckpt['input_dim'],
        hidden_dims=ckpt['hidden_dims'],
        output_dim=ckpt['output_dim']
    )
    model.load_state_dict(ckpt['model_state_dict'])
    model.eval()
    print(f"Loaded checkpoint from epoch {ckpt['epoch']}, val_loss={ckpt['val_loss']:.6f}")

    x_file = os.path.join(DATA_DIR, X_FILENAME)
    y_file = os.path.join(DATA_DIR, Y_FILENAME)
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
    print(f"MAE on 10k samples | vx={mae_vx:.4f} m/s | vy={mae_vy:.4f} m/s | vz={mae_vz:.4f} m/s")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Train SYNLOCO-VE Velocity Estimator")
    parser.add_argument("--epochs",    type=int,   default=DEFAULT_EPOCHS)
    parser.add_argument("--lr",        type=float, default=DEFAULT_LR)
    parser.add_argument("--batch",     type=int,   default=DEFAULT_BATCH)
    parser.add_argument("--val_split", type=float, default=DEFAULT_VAL_SPLIT)
    parser.add_argument("--eval",      action="store_true",
                        help="Run evaluation on saved checkpoint instead of training")
    args = parser.parse_args()

    if args.eval:
        evaluate(args)
    else:
        train(args)
