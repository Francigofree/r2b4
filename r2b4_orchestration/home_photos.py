"""Incidental visit photographs; never an activity or motion outcome owner."""
from __future__ import annotations

import asyncio
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import threading
import time
import unicodedata


HOME_PHOTO_DIRECTORY = Path(os.environ.get("R2B4_HOME_PHOTO_DIRECTORY") or Path(__file__).resolve().parents[1] / "pic")
LIFE_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def _name(value, maximum=64):
    plain = unicodedata.normalize("NFKD", str(value or "unknown")).encode("ascii", "ignore").decode()
    return re.sub(r"[^a-zA-Z0-9_-]+", "-", plain).strip("-_").lower()[:maximum] or "unknown"


def _write_sidecar(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as handle:
        json.dump(document, handle, ensure_ascii=False, allow_nan=False, indent=2)
        handle.write("\n")


class HomeVisitPhotos:
    """One in-flight image, no backlog and no wait on activity/cleanup paths.

    The producer's calibrated metadata is preserved beside each JPEG. The
    target context describes why the photo was requested, not proof that the
    requested object is present in that independently captured camera frame.
    """

    def __init__(self, robot, run_id):
        self.robot, self.run_id = robot, run_id
        self.task = None
        self.writer = None
        self.closed = False
        self.attempts = []
        self.dropped = 0

    def request(self, choice):
        if (self.closed or choice.get("type") not in {"home_object_visit", "home_object_inspection"}
                or choice.get("skill") not in {"approach_object", "observe_objects"}):
            return
        if ((self.task is not None and not self.task.done())
                or (self.writer is not None and self.writer.is_alive()) or len(self.attempts) >= 32):
            self.dropped += 1
            return  # A delayed photograph of an old viewpoint has no value.
        phase = "approach" if choice["skill"] == "approach_object" else "inspect"
        target = choice.get("target_evidence") or {}
        now = datetime.now(timezone.utc)
        stem = (now.strftime("%Y%m%dT%H%M%S.%fZ") + "_" + _name(target.get("label"), 32)
                + "_" + phase + "_" + _name(choice.get("target"), 64) + "_" + secrets.token_hex(4))
        output = HOME_PHOTO_DIRECTORY / now.strftime("%Y-%m-%d") / _name(self.run_id) / (stem + ".jpg")
        row = dict(status="PENDING", phase=phase, label=str(target.get("label") or "unknown")[:64], output=str(output))
        context = dict(schema="R2B4_HOME_PHOTO_V1", run_id=self.run_id,
            activity_id=choice["activity_id"], target=choice.get("target"), phase=phase,
            requested_utc=now.isoformat(), requested_monotonic_ns=time.monotonic_ns(),
            target_context=target, target_presence_verified_by_photo=False)
        self.attempts.append(row)
        self.task = asyncio.create_task(self._save(output, row, context))

    async def _save(self, output, row, context):
        try:
            async with asyncio.timeout(3):
                receipt = await self.robot.skill.invoke("take_photo", output=str(output), stream="main", timeout_s=2)
            row["status"] = "SAVED"
            context["camera"] = receipt  # Original producer timestamps/geometry/lineage.
        except asyncio.CancelledError:
            row["status"] = "CANCELLED"
        except Exception as exc:
            row.update(status="FAILED", error=(type(exc).__name__ + ":" + str(exc))[:160])
        context["result"] = dict(row)
        row["sidecar_status"] = "PENDING"

        def save_sidecar():
            try:
                _write_sidecar(output.with_suffix(".json"), context)
                row["sidecar_status"] = "SAVED"
            except Exception as exc:
                row.update(sidecar_status="FAILED", sidecar_error=(type(exc).__name__ + ":" + str(exc))[:160])

        self.writer = threading.Thread(target=save_sidecar, name="r2b4-home-photo-metadata", daemon=True)
        self.writer.start()

    def close(self):
        self.closed = True
        if self.task is not None and not self.task.done():
            if self.attempts[-1]["status"] == "PENDING":
                self.attempts[-1]["status"] = "CANCELLED"
            self.task.cancel()  # No image or file-I/O join before STOP/release.

    def snapshot(self):
        return {"directory": str(HOME_PHOTO_DIRECTORY), "dropped": self.dropped,
                "attempts": [dict(row) for row in self.attempts]}
