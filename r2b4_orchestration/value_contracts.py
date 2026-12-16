"""Existing scalar validation shared by independent robot component boundaries."""
from __future__ import annotations

import math
import re

_TOKEN_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$")


class ContractValidationError(ValueError):
    """Raised when a boundary value is unsafe or internally inconsistent."""


ScalarValue = None | bool | int | float | str


def require_token(value: str, field_name: str) -> None:
    if not isinstance(value, str) or not _TOKEN_RE.fullmatch(value):
        raise ContractValidationError(f"{field_name} must be a non-empty token")


def require_nonnegative(value: int, field_name: str) -> None:
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ContractValidationError(f"{field_name} must be a non-negative integer")


def require_finite(value: float, field_name: str) -> None:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
        raise ContractValidationError(f"{field_name} must be finite")


def require_unit_interval(value: float, field_name: str) -> None:
    require_finite(value, field_name)
    if not 0.0 <= float(value) <= 1.0:
        raise ContractValidationError(f"{field_name} must be in [0, 1]")


