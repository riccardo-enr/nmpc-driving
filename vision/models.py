"""Lane segmentation models (#25): input float (B, 3, H, W) in [0, 1], output
logits (B, 2, H, W) (class 1 = lane line)."""

from itertools import pairwise

import torch
from torch import nn
from torch.nn import functional as F

SEGFORMER = "nvidia/segformer-b0-finetuned-cityscapes-1024-1024"


def block(cin, cout):
    return nn.Sequential(
        nn.Conv2d(cin, cout, 3, padding=1, bias=False),
        nn.BatchNorm2d(cout),
        nn.ReLU(inplace=True),
        nn.Conv2d(cout, cout, 3, padding=1, bias=False),
        nn.BatchNorm2d(cout),
        nn.ReLU(inplace=True),
    )


class SmallCNN(nn.Module):
    """U-Net-style baseline: 3 downsamplings (16-32-64-128 channels), skip connections."""

    def __init__(self, ch=(16, 32, 64, 128)):
        super().__init__()
        self.down = nn.ModuleList(
            [block(3, ch[0])] + [block(a, b) for a, b in pairwise(ch)]
        )
        self.up = nn.ModuleList([block(b + a, a) for a, b in pairwise(ch)][::-1])
        self.head = nn.Conv2d(ch[0], 2, 1)

    def forward(self, x):
        skips = []
        for i, d in enumerate(self.down):
            x = d(x if i == 0 else F.max_pool2d(x, 2))
            skips.append(x)
        for u, s in zip(self.up, skips[-2::-1]):
            x = u(
                torch.cat(
                    [
                        F.interpolate(
                            x, size=s.shape[-2:], mode="bilinear", align_corners=False
                        ),
                        s,
                    ],
                    1,
                )
            )
        return self.head(x)


class SegFormer(nn.Module):
    """SegFormer-B0 with a 2-class head on a 2x upscaled input; logits upsampled to full size."""

    MEAN = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
    STD = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)

    def __init__(self, config: dict | None = None):
        super().__init__()
        from transformers import SegformerConfig, SegformerForSemanticSegmentation

        if config is None:  # fresh fine-tune: pretrained weights, new 2-class head
            self.net = SegformerForSemanticSegmentation.from_pretrained(
                SEGFORMER, num_labels=2, ignore_mismatched_sizes=True
            )
        else:  # from a checkpoint: architecture only, weights loaded after
            self.net = SegformerForSemanticSegmentation(
                SegformerConfig.from_dict(config)
            )

    def forward(self, x):
        # 2x upscale first: the 1/4-resolution output is then 1/2 of the label
        # size, else 1-3 px lane lines cap lane IoU near 0.5 (#25)
        up = F.interpolate(x, scale_factor=2, mode="bilinear", align_corners=False)
        logits = self.net(pixel_values=(up - self.MEAN) / self.STD).logits
        return F.interpolate(
            logits, size=x.shape[-2:], mode="bilinear", align_corners=False
        )


def build(kind: str, config=None) -> nn.Module:
    return SmallCNN() if kind == "cnn" else SegFormer(config)


def save_checkpoint(path, kind: str, model: nn.Module, **extra):
    config = model.net.config.to_dict() if kind == "segformer" else None
    torch.save(
        {"kind": kind, "config": config, "state_dict": model.state_dict(), **extra},
        path,
    )


def load_checkpoint(path) -> nn.Module:
    ck = torch.load(path, map_location="cpu", weights_only=False)
    model = build(ck["kind"], ck["config"])
    model.load_state_dict(ck["state_dict"])
    return model
