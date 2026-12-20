#!/usr/bin/env python3
"""Install the CPU EfficientDet-Lite1 model and its class-indexed vocabulary.

Google Coral's public, post-training-quantized TFLite model (not the Edge TPU
binary). The weights and vocabulary are checked independently; the appended ZIP
label file is read by our existing LiteRT backend, without another ML package.
"""
import hashlib
from pathlib import Path
import urllib.request
import zipfile

BASE = "https://raw.githubusercontent.com/google-coral/test_data/master/"
ASSETS = (
    ("efficientdet_lite1_384_ptq.tflite", "e60015fa3c7ae3c3d7f4eb438f8e975b575536cbc09d14755ef3e80da809e866"),
    ("coco_labels.txt", "dc183f003fc753c4c43fae6fdf7f387559449573f13fa32e517fb7453fd380f1"),
)


def main():
    content = []
    for name, digest in ASSETS:
        with urllib.request.urlopen(BASE+name, timeout=30) as response:
            data = response.read(10_000_001)
        if len(data) > 10_000_000 or hashlib.sha256(data).hexdigest() != digest:
            raise ValueError("unexpected model asset: "+name)
        content.append(data)
    model, labels = content
    if model[4:8] != b"TFL3" or len(labels.decode().splitlines()) != 90:
        raise ValueError("unexpected EfficientDet model/vocabulary")
    root = Path(__file__).resolve().parents[1]
    target = root/"models/efficientdet_lite1.tflite"
    target.parent.mkdir(exist_ok=True)
    temporary = target.with_suffix(".download")
    try:
        temporary.write_bytes(model)
        with zipfile.ZipFile(temporary, "a") as archive:
            entry = zipfile.ZipInfo("labelmap.txt", date_time=(1980, 1, 1, 0, 0, 0))
            archive.writestr(entry, labels)
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    print(target, hashlib.sha256(target.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
