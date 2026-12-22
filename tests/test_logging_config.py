import logging

import pytest

from robot_integration.logging_config import LoggingConfig, configure_logging


def test_logging_saves_and_filters(tmp_path):
    root = logging.getLogger()
    previous_handlers, previous_level = root.handlers[:], root.level
    root.handlers = []
    try:
        path = configure_logging(LoggingConfig("WARNING", str(tmp_path)))
        logging.getLogger("robot_integration.test").info("ignored")
        logging.getLogger("robot_integration.test").warning("device disconnected")
        assert "device disconnected" in path.read_text()
        assert "ignored" not in path.read_text()
    finally:
        for handler in root.handlers[:]:
            root.removeHandler(handler)
            handler.close()
        root.handlers = previous_handlers
        root.setLevel(previous_level)


def test_logging_rejects_invalid_config():
    with pytest.raises(ValueError):
        LoggingConfig("LOUD", "logs")
