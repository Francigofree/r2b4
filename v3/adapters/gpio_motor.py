"""Compatibility import; implementation owned by r2b4_hardware.gpio_motor."""
import sys as _sys
import r2b4_hardware.gpio_motor as _authority
_sys.modules[__name__] = _authority
