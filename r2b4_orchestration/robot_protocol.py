"""Bounded SDK wire contract; importing it never loads a robot provider."""
import hashlib
import os
from pathlib import Path
import tempfile

SCHEMA = "R2B4_PUBLIC_ROBOT_RUNTIME_V1"
MAX_REQUEST_BYTES = 65_536
MAX_REPLY_BYTES = 1_048_576


def socket_path_for(root: Path) -> Path:
    identity = hashlib.sha256(str(root.resolve()).encode()).hexdigest()[:16]
    return Path(tempfile.gettempdir()) / f"r2b4_robot_{os.getuid()}_{identity}.sock"
