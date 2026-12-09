"""
train_model.py - PHASE 2: behavioural cloning

Trains a small CNN that looks at a camera frame and predicts which key a
human would be pressing (STOP, FORWARD, FORWARD_LEFT, FORWARD_RIGHT, LEFT,
RIGHT). REVERSE frames are ignored: backing up is an ESP32 safety reflex.

Usage:
    python train_model.py --data ../WVI_Recordings --epochs 15

Output: rover_model.pt  (weights + class list)

Honest expectations: a few thousand frames from one room gives a model that
works in THAT room under THAT light. Check the validation numbers and test
slowly. The ultrasonic safety layer on the ESP32 does not depend on this model.
"""

import argparse
import csv
import random
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn

from rover_common import TRAIN_CLASSES, build_model, prep_image


def load_sessions(root, val_fraction):
    """Time-ordered split per session (last part = validation) so that
    near-identical neighbouring frames do not leak into validation."""
    xs_tr, ys_tr, xs_va, ys_va = [], [], [], []
    sessions = sorted(Path(root).glob("session_*/labels.csv"))
    if not sessions:
        raise SystemExit(f"No session_*/labels.csv found under {root}")
    for labels in sessions:
        sess = labels.parent
        xs, ys = [], []
        with open(labels, newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                action = row["action"]
                if action not in TRAIN_CLASSES:
                    continue
                img = cv2.imread(str(sess / "frames" / row["frame"]))
                if img is None:
                    continue
                xs.append(prep_image(img))
                ys.append(TRAIN_CLASSES.index(action))
        cut = int(len(xs) * (1.0 - val_fraction))
        xs_tr += xs[:cut]; ys_tr += ys[:cut]
        xs_va += xs[cut:]; ys_va += ys[cut:]
        print(f"  {sess.name}: {len(xs)} usable frames")
    return xs_tr, ys_tr, xs_va, ys_va


def to_tensor(xs):
    arr = np.stack(xs).astype(np.float32) / 255.0          # N,H,W,3
    return torch.from_numpy(arr).permute(0, 3, 1, 2).contiguous()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(Path(__file__).resolve().parent.parent / "WVI_Recordings"))
    ap.add_argument("--epochs", type=int, default=15)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--val", type=float, default=0.2)
    ap.add_argument("--out", default="rover_model.pt")
    args = ap.parse_args()

    random.seed(0); np.random.seed(0); torch.manual_seed(0)
    print("Loading frames ...")
    xs_tr, ys_tr, xs_va, ys_va = load_sessions(args.data, args.val)
    if len(xs_tr) < 200:
        print(f"WARNING: only {len(xs_tr)} training frames. Record more before trusting this model.")
    Xtr, ytr = to_tensor(xs_tr), torch.tensor(ys_tr)
    Xva, yva = (to_tensor(xs_va), torch.tensor(ys_va)) if xs_va else (None, None)

    n_cls = len(TRAIN_CLASSES)
    counts = torch.bincount(ytr, minlength=n_cls).float()
    print("Class counts:", dict(zip(TRAIN_CLASSES, counts.int().tolist())))
    weights = (counts.sum() / (counts + 1.0)) / n_cls
    # horizontal flip swaps left and right classes
    flip_map = torch.tensor([TRAIN_CLASSES.index(c) for c in
                             ["STOP", "FORWARD", "FORWARD_RIGHT", "FORWARD_LEFT", "RIGHT", "LEFT"]])

    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = build_model(n_cls).to(dev)
    opt = torch.optim.Adam(model.parameters(), lr=args.lr)
    loss_fn = nn.CrossEntropyLoss(weight=weights.to(dev))

    def evaluate():
        if Xva is None or len(Xva) == 0:
            return None, None
        model.eval()
        correct, conf = 0, torch.zeros(n_cls, n_cls, dtype=torch.int64)
        with torch.no_grad():
            for i in range(0, len(Xva), 128):
                pred = model(Xva[i:i + 128].to(dev)).argmax(1).cpu()
                correct += (pred == yva[i:i + 128]).sum().item()
                for t, p in zip(yva[i:i + 128], pred):
                    conf[t, p] += 1
        return correct / len(Xva), conf

    best = -1.0
    for epoch in range(1, args.epochs + 1):
        model.train()
        perm = torch.randperm(len(Xtr))
        total = 0.0
        for i in range(0, len(perm), args.batch):
            idx = perm[i:i + args.batch]
            xb, yb = Xtr[idx].clone(), ytr[idx].clone()
            # augmentation: brightness, noise, mirror (with label swap)
            xb = xb * (0.7 + 0.6 * torch.rand(len(xb), 1, 1, 1))
            xb = (xb + 0.02 * torch.randn_like(xb)).clamp(0, 1)
            flip = torch.rand(len(xb)) < 0.5
            xb[flip] = xb[flip].flip(3)
            yb[flip] = flip_map[yb[flip]]
            xb, yb = xb.to(dev), yb.to(dev)
            opt.zero_grad()
            loss = loss_fn(model(xb), yb)
            loss.backward()
            opt.step()
            total += loss.item() * len(idx)
        acc, conf = evaluate()
        msg = f"epoch {epoch:2d}  train loss {total / len(Xtr):.3f}"
        if acc is not None:
            msg += f"  val accuracy {acc * 100:.1f}%"
        print(msg)
        score = acc if acc is not None else -total
        if score > best:
            best = score
            torch.save({"state": model.state_dict(), "classes": TRAIN_CLASSES}, args.out)

    acc, conf = evaluate()
    print(f"\nSaved best model to {args.out}")
    if conf is not None:
        print("Confusion matrix (rows = human, columns = model):")
        print("            " + " ".join(f"{c[:6]:>7}" for c in TRAIN_CLASSES))
        for i, c in enumerate(TRAIN_CLASSES):
            print(f"{c:>12}" + " ".join(f"{int(v):7d}" for v in conf[i]))


if __name__ == "__main__":
    main()
