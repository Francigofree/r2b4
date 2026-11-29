"""MCAP source health and diagnostic coverage."""
from __future__ import annotations

from ..basis import coverage_fields, source_summary_fields, verification_gate
from ..contracts import AnalyzerContract, AnalyzerOutput, DiagnosticObservation, ObservationKind

CONTRACT = AnalyzerContract(
    analyzer_id="evidence_health",
    description="Verified MCAP integrity, scan status, coverage and inventory.",
    contract_version=2,
)


def run(context, registry) -> AnalyzerOutput:
    del registry
    facts = context.facts
    metrics = {
        "verification_status": facts.verification_status,
        "verification_source_checked": facts.verification_source_checked,
        "scan_status": facts.scan_status,
        "source_integrity": facts.source_integrity,
        "source_snapshot_size": facts.source_snapshot_size,
        "source_sha256": facts.source_sha256,
        "messages": {
            "total": facts.message_count,
            "json_decoded": facts.json_decoded_messages,
            "quarantined": facts.quarantined_messages,
        },
        "normalized_views": facts.normalized_views,
        "field_path_count": facts.field_path_count,
        "topic_counts": dict(facts.topics),
        "view_counts": dict(facts.view_counts),
        "message_time_range_ns": [facts.message_start_time_ns, facts.message_end_time_ns],
        "tick_rate_hz_estimate": facts.tick_rate_hz_estimate,
    }
    observations = [
        DiagnosticObservation(
            kind=ObservationKind.FACT,
            code="MCAP_SNAPSHOT_VERIFIED",
            message="The selected MCAP snapshot passed the configured evidence verification gate.",
            values={"verification_status": facts.verification_status},
            evidence_basis=(verification_gate(status=facts.verification_status),),
        ),
        DiagnosticObservation(
            kind=ObservationKind.FACT,
            code="MCAP_SCAN_STATUS",
            message="Scan and source-integrity states are reported from the verified MCAP summary.",
            values={
                "scan_status": facts.scan_status,
                "source_integrity": facts.source_integrity,
            },
            evidence_basis=(source_summary_fields("/scan_status", "/source_integrity"),),
        ),
    ]
    if facts.quarantined_messages:
        observations.append(
            DiagnosticObservation(
                kind=ObservationKind.DATA_QUALITY,
                code="MCAP_QUARANTINED_MESSAGES_PRESENT",
                message="The MCAP contains source messages whose original bytes are available but were not JSON-decoded.",
                values={"quarantined_messages": facts.quarantined_messages},
                evidence_basis=(coverage_fields("/messages/quarantined"),),
            )
        )
    return AnalyzerOutput(
        metrics=metrics,
        summary={
            "verification_status": facts.verification_status,
            "scan_status": facts.scan_status,
            "source_integrity": facts.source_integrity,
            "message_count": facts.message_count,
            "quarantined_messages": facts.quarantined_messages,
            "normalized_views": facts.normalized_views,
        },
        observations=tuple(observations),
    )
