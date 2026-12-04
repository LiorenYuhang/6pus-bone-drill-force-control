"""Expose the original Force package with the A08.2 child adapter."""
from pkgutil import extend_path

__path__ = extend_path(__path__, __name__)
