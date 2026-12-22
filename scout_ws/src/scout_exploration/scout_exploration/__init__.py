"""In-process Scout exploration. All mission state belongs to the caller."""
from .policy import coverage, decide, report

__all__ = ["coverage", "decide", "report"]
