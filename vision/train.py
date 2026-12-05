"""Train a lane segmentation model on the recorded pairs (#25).

pixi run -e vision-cuda python vision/train.py cnn|segformer [--epochs N] [--overfit N]

Data: data/lane/<run>/rgb_*.png + mask_*.png (record_node.py). Runs with seed
`VAL_SEED` are validation, the rest training (split by run: 5 Hz neighbours are
near-duplicates). No augmentation: a horizontal flip would turn the left bends
into the held-out right bend. Class-weighted cross-entropy (lane pixels ~1 %),
lane-class IoU on validation every epoch; the best epoch is saved to
data/models/<kind>.pt with its history.

--overfit N: train and "validate" on the first N training pairs (pipeline check,
IoU should approach 1).
"""

import argparse
import re
import time
from pathlib import Path

import numpy as np
import torch
from models import build, save_checkpoint
from PIL import Image
from torch.nn import functional as F

ROOT = Path(__file__).resolve().parents[1]
DATA, OUT = ROOT / "data" / "lane", ROOT / "data" / "models"
VAL_SEED = 4
LANE_WEIGHT = 10.0  # cross-entropy weight of the lane class
LR = {"cnn": 1e-3, "segformer": 6e-4}
BATCH = 16
DEV = torch.device("cuda" if torch.cuda.is_available() else "cpu")


def load_runs(runs):
    x, y = [], []
    for run in runs:
        for rgb in sorted(run.glob("rgb_*.png")):
            mask = rgb.with_name(rgb.name.replace("rgb_", "mask_"))
            if not mask.exists():  # run stopped between the two saves
                print(f"skip {rgb.relative_to(DATA)}: no mask", flush=True)
                continue
            x.append(np.array(Image.open(rgb)))
            y.append(np.array(Image.open(mask)))
    return torch.from_numpy(np.stack(x)).permute(0, 3, 1, 2), torch.from_numpy(np.stack(y)).long()


def lane_iou(model, x, y) -> float:
    model.eval()
    inter = union = 0
    with torch.no_grad():
        for i in range(0, len(x), BATCH):
            pred = model(x[i : i + BATCH].to(DEV).float() / 255.0).argmax(1) == 1
            true = y[i : i + BATCH].to(DEV) == 1
            inter += (pred & true).sum().item()
            union += (pred | true).sum().item()
    return inter / max(union, 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=["cnn", "segformer"])
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--overfit", type=int, default=0)
    ap.add_argument("--threads", type=int, default=8)
    a = ap.parse_args()
    torch.manual_seed(0)
    torch.set_num_threads(a.threads)

    runs = sorted(
        d for d in DATA.iterdir() if (d / "meta.csv").exists() and re.search(r"-s\d+$", d.name)
    )
    val_runs = [d for d in runs if d.name.endswith(f"-s{VAL_SEED}")]
    train_runs = [d for d in runs if d not in val_runs]
    xt, yt = load_runs(train_runs)
    if a.overfit:
        xt, yt = xt[: a.overfit], yt[: a.overfit]
        xv, yv = xt, yt
    else:
        xv, yv = load_runs(val_runs)
    print(
        f"train {len(xt)} pairs ({len(train_runs)} runs), val {len(xv)} pairs ({len(val_runs)} runs), "
        f"lane pixels {100 * (yt == 1).float().mean():.2f} %",
        flush=True,
    )

    model = build(a.kind).to(DEV)
    print(
        f"{a.kind}: {sum(p.numel() for p in model.parameters()) / 1e6:.2f} M parameters on {DEV}",
        flush=True,
    )
    opt = torch.optim.AdamW(model.parameters(), lr=LR[a.kind], weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    weight = torch.tensor([1.0, LANE_WEIGHT], device=DEV)
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{a.kind}{'-overfit' if a.overfit else ''}.pt"
    best, history = -1.0, []
    for epoch in range(a.epochs):
        model.train()
        t0, losses = time.time(), []
        for idx in torch.randperm(len(xt)).split(BATCH):
            loss = F.cross_entropy(
                model(xt[idx].to(DEV).float() / 255.0), yt[idx].to(DEV), weight=weight
            )
            opt.zero_grad()
            loss.backward()
            opt.step()
            losses.append(loss.item())
        sched.step()
        iou = lane_iou(model, xv, yv)
        history.append({"epoch": epoch, "loss": float(np.mean(losses)), "val_iou": iou})
        print(
            f"epoch {epoch:3d} loss {np.mean(losses):.4f} val lane IoU {iou:.3f} ({time.time() - t0:.0f} s)",
            flush=True,
        )
        if iou > best:
            best = iou
            save_checkpoint(path, a.kind, model, val_iou=iou, epoch=epoch, history=history)
    print(f"best val lane IoU {best:.3f} -> {path}")


if __name__ == "__main__":
    main()
