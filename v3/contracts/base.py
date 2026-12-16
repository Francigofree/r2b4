"""Small shared building blocks for immutable V3 layer contracts."""

from __future__ import annotations

from dataclasses import dataclass


from r2b4_orchestration.value_contracts import (
    ContractValidationError, ScalarValue, require_token, require_nonnegative,
    require_finite, require_unit_interval,
)


@dataclass(frozen=True, slots=True)
class TickContext:
    """The only metadata shared by every value produced during one tick."""

    tick_id: int
    monotonic_ns: int

    def __post_init__(self) -> None:
        require_nonnegative(self.tick_id, "TickContext.tick_id")
        require_nonnegative(self.monotonic_ns, "TickContext.monotonic_ns")


@dataclass(frozen=True, slots=True)
class DataField:
    """A named immutable scalar for small, genuinely variable payloads."""

    key: str
    value: ScalarValue

    def __reduce__(self) -> tuple[object, tuple[str, ScalarValue]]:
        # Capture checkpoints contain thousands of these immutable leaves.
        # Avoid dataclasses.fields/list allocation for each IPC pickle leaf;
        # reconstruct and validate the same typed value in the consumer.
        return DataField, (self.key, self.value)

    def __post_init__(self) -> None:
        require_token(self.key, "DataField.key")
        if isinstance(self.value, float):
            require_finite(self.value, f"DataField[{self.key}]")
        elif self.value is not None and not isinstance(self.value, (bool, int, str)):
            raise ContractValidationError("DataField.value must be an immutable scalar")


def require_data_fields(values: tuple[DataField, ...], field_name: str) -> None:
    keys = tuple(field.key for field in values)
    if len(set(keys)) != len(keys):
        raise ContractValidationError(f"{field_name} keys must be unique")


__all__ = [
    "ContractValidationError",
    "DataField",
    "ScalarValue",
    "TickContext",
]
