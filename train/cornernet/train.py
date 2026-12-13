"""Train the corner network and export it for the car (python/corner_net.onnx).

Input: the bottom ROI_FRAC of the camera frame (where the floor is), resized to W x H, BGR 0..1.
Output (one vector per image): [none, left, right] logits, distance/100 cm, offset/20 cm, heading/0.5 rad.
Distance, offset and heading are only trained on frames that have that label.

  python train.py                 train on the "train" split, report on "val", export
  python train.py --all           train on everything (after the val numbers look right)
  python train.py --epochs 60 --out ../../python/corner_net.onnx
"""
import argparse
import csv
import os
import random
import time

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
ROI_FRAC = 0.60         # keep the bottom 60 % of the frame (rows 96..240 of 240): the floor
W, H = 160, 72          # network input (320x144 halved)
DIST_SCALE, OFF_SCALE, HDG_SCALE = 100.0, 20.0, 0.5


def roi(frame):
    h = frame.shape[0]
    top = int(round(h * (1 - ROI_FRAC)))
    return cv2.resize(frame[top:], (W, H), interpolation=cv2.INTER_AREA)


class Net(nn.Module):
    """~250k parameters, ~4 ms on a Pi 4 through cv2.dnn."""
    def __init__(self):
        super().__init__()
        def block(i, o, k, s):
            return nn.Sequential(nn.Conv2d(i, o, k, s, k // 2, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))
        self.features = nn.Sequential(
            block(3, 16, 5, 2),    # 80x36
            block(16, 32, 3, 2),   # 40x18
            block(32, 48, 3, 2),   # 20x9
            block(48, 64, 3, 2),   # 10x5
        )
        self.head = nn.Sequential(nn.Flatten(), nn.Dropout(0.3), nn.Linear(64 * 5 * 10, 128), nn.ReLU(inplace=True),
                                  nn.Dropout(0.2), nn.Linear(128, 6))

    def forward(self, x):
        return self.head(self.features(x))


def load_index(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["cls"] = int(r["cls"]); r["weight"] = float(r["weight"])
        for k in ("dist_cm", "offset_cm", "heading_rad"):
            r[k] = float(r[k]) if r[k] != "" else None
    return rows


class Data(torch.utils.data.Dataset):
    def __init__(self, rows, train):
        self.rows, self.train = rows, train
        self.cache = {}

    def __len__(self):
        return len(self.rows)

    def _img(self, path):
        im = self.cache.get(path)
        if im is None:
            fr = cv2.imread(path)
            im = roi(fr)
            self.cache[path] = im
        return im

    def __getitem__(self, i):
        r = self.rows[i]
        im = self._img(r["file"]).copy()
        cls, dist, off, hdg = r["cls"], r["dist_cm"], r["offset_cm"], r["heading_rad"]
        if self.train:
            if random.random() < 0.5:                  # mirror: a left corner becomes a right one
                im = im[:, ::-1].copy()
                cls = {0: 0, 1: 2, 2: 1}[cls]
                off = None if off is None else -off
                hdg = None if hdg is None else -hdg
            im = augment(im)
        x = torch.from_numpy(np.ascontiguousarray(im)).permute(2, 0, 1).float() / 255.0
        def t(v, s):
            return (0.0, 0.0) if v is None else (v / s, 1.0)
        d, dm = t(dist, DIST_SCALE); o, om = t(off, OFF_SCALE); g, gm = t(hdg, HDG_SCALE)
        return x, torch.tensor([cls]), torch.tensor([d, o, g]), torch.tensor([dm, om, gm]), torch.tensor([r["weight"]])


def augment(im):
    im = im.astype(np.float32)
    # exposure / white balance / contrast, as the webcam and the lights change
    gain = np.random.uniform(0.6, 1.4, size=3) * np.random.uniform(0.7, 1.3)
    im = (im - 128) * np.random.uniform(0.7, 1.3) + 128
    im = im * gain
    if random.random() < 0.3:
        hsv = cv2.cvtColor(np.clip(im, 0, 255).astype(np.uint8), cv2.COLOR_BGR2HSV).astype(np.int16)
        hsv[:, :, 0] = (hsv[:, :, 0] + random.randint(-6, 6)) % 180
        im = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR).astype(np.float32)
    if random.random() < 0.3:
        im = cv2.GaussianBlur(im, (0, 0), random.uniform(0.4, 1.5))
    if random.random() < 0.5:
        im = im + np.random.normal(0, random.uniform(2, 10), im.shape)
    if random.random() < 0.3:                          # small vertical/horizontal shake
        dx, dy = random.randint(-4, 4), random.randint(-2, 2)
        im = cv2.warpAffine(im, np.float32([[1, 0, dx], [0, 1, dy]]), (W, H), borderMode=cv2.BORDER_REPLICATE)
    for _ in range(random.randint(0, 2)):              # feet, chairs, boxes
        ew, eh = random.randint(8, 50), random.randint(6, 30)
        ex, ey = random.randint(0, W - ew), random.randint(0, H - eh)
        im[ey:ey + eh, ex:ex + ew] = np.random.uniform(0, 255, size=3)
    return np.clip(im, 0, 255).astype(np.uint8)


def losses(out, cls, tgt, mask, w):
    ce = F.cross_entropy(out[:, :3], cls[:, 0], reduction="none")
    reg = F.smooth_l1_loss(out[:, 3:], tgt, reduction="none", beta=0.05) * mask
    reg = reg[:, 0] * 4.0 + reg[:, 1] + reg[:, 2]      # distance matters most
    return ((ce + reg) * w[:, 0]).mean(), ce.mean().item(), (reg * 1).mean().item()


@torch.no_grad()
def evaluate(model, rows, device, tag):
    model.eval()
    ds = Data(rows, train=False)
    xs = torch.stack([ds[i][0] for i in range(len(ds))]).to(device)
    out = model(xs).cpu().numpy()
    pred = out[:, :3].argmax(1)
    acc = (pred == np.array([r["cls"] for r in rows])).mean()
    errs = [(abs(out[i, 3] * DIST_SCALE - r["dist_cm"]), r["dist_cm"], out[i, 3] * DIST_SCALE, r["source"], os.path.basename(r["file"]))
            for i, r in enumerate(rows) if r["dist_cm"] is not None]
    mae = np.mean([e[0] for e in errs]) if errs else float("nan")
    print(f"  {tag}: class acc {acc:.3f} on {len(rows)}, distance MAE {mae:.1f} cm on {len(errs)}")
    return acc, mae, out, errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", default=os.path.join(HERE, "dataset", "index.csv"))
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--out", default=os.path.join(HERE, "..", "..", "python", "corner_net.onnx"))
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    random.seed(a.seed); np.random.seed(a.seed); torch.manual_seed(a.seed)
    device = "mps" if torch.backends.mps.is_available() else "cpu"
    rows = load_index(a.index)
    train = [r for r in rows if r["split"] == "train" or a.all]
    val = [r for r in rows if r["split"] == "val"]
    print(f"train {len(train)}  val {len(val)}  device {device}")

    # sampler: positives with a distance are rare; draw them as often as the negatives
    src_count = {}
    for r in train:
        src_count[r["source"]] = src_count.get(r["source"], 0) + 1
    probs = np.array([1.0 / src_count[r["source"]] for r in train])
    probs /= probs.sum()
    sampler = torch.utils.data.WeightedRandomSampler(torch.from_numpy(probs), num_samples=3000, replacement=True)
    dl = torch.utils.data.DataLoader(Data(train, train=True), batch_size=64, sampler=sampler, num_workers=0)

    model = Net().to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=2e-3, weight_decay=1e-3)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=3e-3, total_steps=a.epochs * len(dl))
    t0 = time.time()
    for ep in range(a.epochs):
        model.train()
        tot = n = 0
        for x, cls, tgt, mask, w in dl:
            x, cls, tgt, mask, w = (v.to(device) for v in (x, cls, tgt, mask, w))
            loss, ce, reg = losses(model(x), cls, tgt, mask, w)
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
            tot += loss.item(); n += 1
        if ep % 5 == 4 or ep == a.epochs - 1:
            print(f"epoch {ep + 1}/{a.epochs} loss {tot / n:.3f} ({time.time() - t0:.0f} s)")
            if val:
                for src in sorted({r["source"] for r in val}):
                    evaluate(model, [r for r in val if r["source"] == src], device, src)

    if val:
        print("per-frame on the measured frames (true -> predicted cm):")
        _, _, out, errs = evaluate(model, [r for r in val if r["source"] == "cal"], device, "cal")
        calrows = [r for r in val if r["source"] == "cal"]
        for i, r in enumerate(calrows):
            p = out[i]; cls = ["none", "left", "right"][p[:3].argmax()]
            print(f"  {os.path.basename(r['file']):14s} true {['none','left','right'][r['cls']]:5s} "
                  f"{'' if r['dist_cm'] is None else f'{r['dist_cm']:5.1f}'} -> {cls:5s} {p[3] * DIST_SCALE:5.1f} cm")

    # export
    model.eval().cpu()
    dummy = torch.zeros(1, 3, H, W)
    out = os.path.abspath(a.out)
    torch.onnx.export(model, dummy, out, input_names=["image"], output_names=["out"], opset_version=11, dynamo=False)
    torch.save(model.state_dict(), os.path.join(HERE, "corner_net.pt"))
    # check with OpenCV's reader, which is what the Pi uses
    net = cv2.dnn.readNetFromONNX(out)
    blob = cv2.dnn.blobFromImage(roi(cv2.imread(val[0]["file"]) if val else np.zeros((240, 320, 3), np.uint8)), 1 / 255.0, (W, H))
    net.setInput(blob); o = net.forward()[0]
    with torch.no_grad():
        o2 = model(torch.from_numpy(blob)).numpy()[0]
    print(f"exported {out}  ({os.path.getsize(out) // 1024} kB); cv2 vs torch max diff {np.abs(o - o2).max():.5f}")


if __name__ == "__main__":
    main()
