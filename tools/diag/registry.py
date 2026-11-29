"""Explicit evidence-native analyzer registry for R2B4 DIAG."""
from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass
from contextlib import nullcontext

from .admission import evaluate_admission
from .contracts import AnalyzerContract, AnalyzerOutput, DiagnosticResult, FullDiagnosticReport
from .context import DiagContext

AnalyzerRunner = Callable[[DiagContext, "AnalyzerRegistry"], AnalyzerOutput]
_FORBIDDEN_DIAG_KEYS = frozenset({
    "recommendation", "recommendations", "suggestion", "suggestions", "advice",
    "next_steps", "proposed_fix", "fix",
})


@dataclass(frozen=True, slots=True)
class AnalyzerSpec:
    contract: AnalyzerContract
    runner: AnalyzerRunner


def _assert_descriptive_output(value: object, path: str = "result") -> None:
    """Keep DIAG's own output schema descriptive, not prescriptive."""
    if isinstance(value, dict):
        for key, child in value.items():
            name = str(key).lower()
            if name in _FORBIDDEN_DIAG_KEYS:
                raise RuntimeError(f"prescriptive DIAG output key is forbidden: {path}.{key}")
            _assert_descriptive_output(child, f"{path}.{key}")
    elif isinstance(value, (list, tuple)):
        for index, child in enumerate(value):
            _assert_descriptive_output(child, f"{path}[{index}]")


class AnalyzerRegistry:
    def __init__(self) -> None:
        self._items: dict[str, AnalyzerSpec] = {}
        self._order: list[str] = []

    def __iter__(self) -> Iterator[AnalyzerSpec]:
        for analyzer_id in self._order:
            yield self._items[analyzer_id]

    def __len__(self) -> int:
        return len(self._items)

    def register(self, contract: AnalyzerContract, runner: AnalyzerRunner) -> None:
        if contract.analyzer_id in self._items:
            raise ValueError(f"duplicate DIAG analyzer id: {contract.analyzer_id}")
        self._items[contract.analyzer_id] = AnalyzerSpec(contract=contract, runner=runner)
        self._order.append(contract.analyzer_id)

    def get(self, analyzer_id: str) -> AnalyzerSpec:
        try:
            return self._items[analyzer_id]
        except KeyError as exc:
            raise KeyError(f"unknown DIAG analyzer: {analyzer_id}") from exc

    def ids(self) -> tuple[str, ...]:
        return tuple(self._order)

    def describe(self) -> list[dict[str, object]]:
        return [spec.contract.as_dict() for spec in self]

    def admission(self, analyzer_id: str, context: DiagContext):
        return evaluate_admission(self.get(analyzer_id).contract, context)

    def run(self, analyzer_id: str, context: DiagContext) -> DiagnosticResult:
        with getattr(getattr(context, "bundle", None), "read_session", nullcontext)():
            return self._run(analyzer_id, context)

    def _run(self, analyzer_id: str, context: DiagContext) -> DiagnosticResult:
        spec = self.get(analyzer_id)
        admission = evaluate_admission(spec.contract, context)
        base_coverage = dict(admission.coverage)
        if not admission.applicable:
            return DiagnosticResult(
                analyzer_id=analyzer_id,
                evidence=context.facts,
                producer=context.producer,
                contract=spec.contract,
                admission=admission,
                coverage=base_coverage,
                summary={},
                metrics={},
                observations=(),
                episodes=(),
            )
        output = spec.runner(context, self)
        coverage = dict(base_coverage)
        if output.coverage:
            coverage["domain"] = dict(output.coverage)
        _assert_descriptive_output(dict(output.metrics), f"{analyzer_id}.metrics")
        _assert_descriptive_output(dict(output.summary), f"{analyzer_id}.summary")
        _assert_descriptive_output(coverage, f"{analyzer_id}.coverage")
        for observation in output.observations:
            _assert_descriptive_output(observation.as_dict(), f"{analyzer_id}.observation")
        for episode in output.episodes:
            _assert_descriptive_output(episode.as_dict(), f"{analyzer_id}.episode")
        return DiagnosticResult(
            analyzer_id=analyzer_id,
            evidence=context.facts,
            producer=context.producer,
            contract=spec.contract,
            admission=admission,
            coverage=coverage,
            summary=output.summary,
            metrics=output.metrics,
            observations=output.observations,
            episodes=output.episodes,
            root_cause_inferred=output.root_cause_inferred,
        )

    def run_all(self, context: DiagContext) -> FullDiagnosticReport:
        with getattr(getattr(context, "bundle", None), "read_session", nullcontext)():
            return FullDiagnosticReport(
                evidence=context.facts,
                producer=context.producer,
                results=tuple(self.run(analyzer_id, context) for analyzer_id in self._order),
            )


def build_default_registry() -> AnalyzerRegistry:
    from .analyzers import (
        drive,
        evidence_health,
        execution_chain,
        lifecycle,
        lineage,
        localization,
        motion_performance,
        navigation,
        navigation_root_cause,
        recovery,
        safety,
        world_model,
    )

    registry = AnalyzerRegistry()
    for module in (
        evidence_health,
        execution_chain,
        safety,
        recovery,
        navigation,
        navigation_root_cause,
        localization,
        drive,
        motion_performance,
        world_model,
        lineage,
        lifecycle,
    ):
        registry.register(module.CONTRACT, module.run)
    return registry


__all__ = ["AnalyzerRegistry", "AnalyzerRunner", "AnalyzerSpec", "build_default_registry"]
