"""Verify the MCAP snapshot, separately from canonical capture completeness."""
from pathlib import Path
from .reader import Capture, snapshot_sha256


def verify(capture, *, source=None):
    capture = capture if isinstance(capture, Capture) else Capture.open(capture)
    capture._check_source(verify_hash=True)
    if source is not None:
        authority = Path(source).expanduser()
        if authority.is_symlink() or not authority.is_file():
            raise ValueError("source must be a regular, non-symlink MCAP file")
        if snapshot_sha256(authority, capture.summary["source"]["snapshot_size"]) != capture.summary["source"]["sha256"]:
            raise ValueError("MCAP source hash mismatch")
    return {**capture.verification, "source_changed_since_snapshot": capture.integrity["source_changed_since_snapshot"],
            "source_size_now": capture.integrity["source_size_now"]}
