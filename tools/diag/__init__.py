"""Evidence-native offline diagnostics for R2B4.

The package reads original MCAP files through the shared reader and has no
recommendation/suggestion output channel.
"""
from .contracts import (
    AdmissionState,
    CoverageState,
    DiagProducerFacts,
    DiagnosticEpisode,
    DiagnosticObservation,
    DiagnosticResult,
    EvidenceBasis,
    EvidenceBasisKind,
    FullDiagnosticReport,
    ObservationKind,
)
from .registry import AnalyzerRegistry, build_default_registry

__all__ = [
    "AdmissionState",
    "AnalyzerRegistry",
    "CoverageState",
    "DiagProducerFacts",
    "DiagnosticEpisode",
    "DiagnosticObservation",
    "DiagnosticResult",
    "EvidenceBasis",
    "EvidenceBasisKind",
    "FullDiagnosticReport",
    "ObservationKind",
    "build_default_registry",
]
