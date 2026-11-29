"""Verify the MCAP snapshot, separately from canonical capture completeness."""
from pathlib import Path
from .reader import Capture


def verify(capture, *, source=None):
    capture = capture if isinstance(capture, Capture) else Capture.open(capture)
    capture._check_source(verify_hash=True)
    if source is not None:
        authority = Capture.open(source)
        if authority.summary["source"]["sha256"] != capture.summary["source"]["sha256"]:
            raise ValueError("MCAP source hash mismatch")
    return dict(capture.verification)
