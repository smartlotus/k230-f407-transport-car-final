"""Shared locations for host builds of the portable firmware core."""
from tools.hostcc import CORE, ROOT, TESTS_C, core_includes, core_sources as sources

INCLUDES = core_includes()

__all__ = ["CORE", "ROOT", "TESTS_C", "INCLUDES", "sources"]
