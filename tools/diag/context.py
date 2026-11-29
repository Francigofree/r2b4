"""Evidence selection and verified evidence context for R2B4 DIAG."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from tools.mcap.reader import Capture, CaptureError
from tools.mcap.cli import latest_capture

from .contracts import DiagProducerFacts, EvidenceFacts
from .provenance import collect_producer_facts


class DiagEvidenceError(RuntimeError):
    pass


def _is_capture(path: Path) -> bool:
    return path.is_file() and not path.is_symlink()


def resolve_evidence(root: Path, value: str | Path | None) -> Path:
    """Resolve an explicit MCAP or the newest finalized local capture."""
    root = Path(root).resolve()
    if value is None or str(value) == "latest":
        try:
            return latest_capture(root)
        except ValueError as exc:
            raise DiagEvidenceError(str(exc)) from exc

    candidate = Path(value).expanduser()
    if not candidate.is_absolute():
        candidate = root / candidate
    if not _is_capture(candidate):
        raise DiagEvidenceError(f"not an MCAP file: {candidate}")
    return candidate.resolve()


@dataclass(frozen=True, slots=True)
class DiagContext:
    project_root: Path
    bundle: Capture
    facts: EvidenceFacts
    producer: DiagProducerFacts
    measurement_time_interval_ns: tuple[int, int] | None = None

    def __post_init__(self) -> None:
        interval = self.measurement_time_interval_ns
        if interval is not None and (
            not isinstance(interval, tuple) or len(interval) != 2
            or any(type(value) is not int or value < 0 for value in interval)
            or interval[0] > interval[1]
        ):
            raise ValueError("measurement_time_interval_ns requires ordered nonnegative source times")


def _int(mapping: dict[str, object], key: str, default: int = 0) -> int:
    value = mapping.get(key, default)
    return int(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else default


def _facts(bundle: Capture) -> EvidenceFacts:
    manifest = bundle.summary
    coverage = bundle.coverage
    messages = coverage.get("messages") if isinstance(coverage.get("messages"), dict) else {}
    source = manifest.get("source") if isinstance(manifest.get("source"), dict) else {}
    first_ns, last_ns = bundle.message_time_bounds()
    fields = bundle.field_census()
    verification = bundle.verification
    return EvidenceFacts(
        path=bundle.root,
        source_path=str(source.get("path")) if source.get("path") is not None else None,
        source_snapshot_size=int(source.get("snapshot_size")) if isinstance(source.get("snapshot_size"), int) else None,
        source_sha256=str(source.get("sha256")) if source.get("sha256") is not None else None,
        scan_status=str(manifest.get("scan_status")) if manifest.get("scan_status") is not None else None,
        source_integrity=str(manifest.get("source_integrity")) if manifest.get("source_integrity") is not None else None,
        message_count=bundle.message_count(),
        json_decoded_messages=_int(messages, "json_decoded"),
        quarantined_messages=_int(messages, "quarantined"),
        normalized_views=_int(coverage, "normalized_views"),
        topics=bundle.topic_counts(),
        view_counts=bundle.view_counts(),
        field_path_count=len(fields),
        message_start_time_ns=first_ns,
        message_end_time_ns=last_ns,
        tick_rate_hz_estimate=bundle.topic_rate_hz("/r2b4/tick"),
        verification_status=str(verification.get("status", "UNKNOWN")),
        verification_source_checked=bool(verification.get("source_checked", False)),
    )


def open_context(root: Path, evidence_value: str | Path | None, *, verification: str = "full") -> DiagContext:
    root = Path(root).resolve()
    path = resolve_evidence(root, evidence_value)
    try:
        bundle = Capture.open(path, verification=verification)
    except CaptureError as exc:
        raise DiagEvidenceError(str(exc)) from exc
    return DiagContext(
        project_root=root,
        bundle=bundle,
        facts=_facts(bundle),
        producer=collect_producer_facts(root),
    )


__all__ = ["DiagContext", "DiagEvidenceError", "open_context", "resolve_evidence"]
