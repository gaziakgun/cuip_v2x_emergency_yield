"""Compatibility shim: the SRM decoder now lives in ``srm_adapter.py``."""
from .srm_adapter import Srm, integer, optional_int, parse_srm  # noqa: F401
