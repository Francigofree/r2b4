"""Historical import path for the licensed COBS subset."""
import sys as _sys
import r2b4_hardware._vendor.cobs as _authority
_sys.modules[__name__] = _authority
