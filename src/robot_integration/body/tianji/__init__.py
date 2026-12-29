"""Configuration and lazy compatibility export for offline driver tests."""
from .config import TianjiConfig, load_tianji_config

__all__ = ["TianjiDriver", "TianjiConfig", "load_tianji_config"]


def __getattr__(name):
    if name == "TianjiDriver":
        from .driver import TianjiDriver
        return TianjiDriver
    raise AttributeError(name)
