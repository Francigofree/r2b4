"""Validated person-photo policy shared by vision config and legacy recorder."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


def _positive_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _relative_directory(value: object) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("directory must be a non-empty relative path")
    path = Path(value.strip())
    if path.is_absolute() or ".." in path.parts:
        raise ValueError("directory must stay below the R2B4 project root")
    return path.as_posix()


@dataclass(frozen=True, slots=True)
class PersonPhotoEvidenceConfig:
    """Bounded live-only evidence policy for EXPLORE/roomcruise acceptance."""

    enabled: bool = False
    directory: str = "pic"
    stream_name: str = "main"
    confirm_results: int = 3
    rearm_misses: int = 5
    minimum_interval_ns: int = 5_000_000_000

    def __post_init__(self) -> None:
        if type(self.enabled) is not bool:
            raise TypeError("enabled must be bool")
        _relative_directory(self.directory)
        if self.stream_name not in {"main", "lores"}:
            raise ValueError("stream_name must be 'main' or 'lores'")
        _positive_int(self.confirm_results, "confirm_results")
        _positive_int(self.rearm_misses, "rearm_misses")
        _positive_int(self.minimum_interval_ns, "minimum_interval_ns")


def person_photo_evidence_config_from_mapping(
    value: object,
) -> PersonPhotoEvidenceConfig:
    if not isinstance(value, dict):
        raise TypeError("person_detection.photo_evidence must be an object")
    allowed = {
        "enabled",
        "directory",
        "stream_name",
        "confirm_results",
        "rearm_misses",
        "minimum_interval_ns",
    }
    unknown = sorted(set(value) - allowed)
    if unknown:
        raise ValueError(
            "unknown person_detection.photo_evidence keys: " + ", ".join(unknown)
        )
    enabled = value.get("enabled", False)
    if type(enabled) is not bool:
        raise ValueError("person_detection.photo_evidence.enabled must be bool")
    return PersonPhotoEvidenceConfig(
        enabled=enabled,
        directory=_relative_directory(value.get("directory", "pic")),
        stream_name=str(value.get("stream_name", "main")),
        confirm_results=_positive_int(
            value.get("confirm_results", 3),
            "person_detection.photo_evidence.confirm_results",
        ),
        rearm_misses=_positive_int(
            value.get("rearm_misses", 5),
            "person_detection.photo_evidence.rearm_misses",
        ),
        minimum_interval_ns=_positive_int(
            value.get("minimum_interval_ns", 5_000_000_000),
            "person_detection.photo_evidence.minimum_interval_ns",
        ),
    )


