"""R2B4 integration for Gemini Robotics ER 2 Preview and Streaming."""
ER2_P0_BUILD = "R2B4_ER2_P0_20260925"
ER2_P0R2_BUILD = "R2B4_ER2_P0R2_20260925"

# Camera-only consumers must not import motion tools or executor evidence.
# Retain the package's public names, loading each optional integration on use.
_EXPORT_MODULES = {
    "Er2Config": "config", "PREVIEW_MODEL": "config", "STREAMING_MODEL": "config",
    "Er2Evidence": "evidence", "Er2PreviewClient": "preview",
    "Er2SpeechReporter": "speech", "Er2StreamingClient": "streaming",
    "Er2RobotTools": "tool_bridge",
}


def __getattr__(name):
    if name not in _EXPORT_MODULES:
        raise AttributeError(name)
    from importlib import import_module
    value = getattr(import_module(f".{_EXPORT_MODULES[name]}", __name__), name)
    globals()[name] = value
    return value


__all__ = [
    "ER2_P0_BUILD",
    "ER2_P0R2_BUILD",
    "Er2Config",
    "Er2Evidence",
    "Er2PreviewClient",
    "Er2RobotTools",
    "Er2SpeechReporter",
    "Er2StreamingClient",
    "PREVIEW_MODEL",
    "STREAMING_MODEL",
]
