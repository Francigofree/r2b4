"""Compatibility import; closed runtime values belong to orchestration."""
import sys as _sys
import r2b4_orchestration.control_config as _authority
_sys.modules[__name__] = _authority
