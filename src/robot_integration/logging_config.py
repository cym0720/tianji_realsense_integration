"""Application logging: console and bounded rotating file output."""
from dataclasses import dataclass
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path


@dataclass(frozen=True)
class LoggingConfig:
    level: str = "INFO"
    directory: str = "logs"

    def __post_init__(self):
        if self.level not in {"DEBUG", "INFO", "WARNING", "ERROR"}:
            raise ValueError("logging level must be DEBUG, INFO, WARNING or ERROR")
        if not isinstance(self.directory, str) or not self.directory.strip():
            raise ValueError("logging directory must be a nonempty path")


def configure_logging(config: LoggingConfig = LoggingConfig()) -> Path:
    """Configure an application entry point; relative paths use the working directory.

    Opens the file before installing handlers so failure cannot silently disable
    file logging. Existing application handlers are replaced and closed.
    """
    directory = Path(config.directory).expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "integration.log"
    file_handler = RotatingFileHandler(path, maxBytes=10 * 1024 * 1024,
                                       backupCount=5, encoding="utf-8", delay=False)
    console_handler = logging.StreamHandler()
    formatter = logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s")
    for handler in (file_handler, console_handler):
        handler.setFormatter(formatter)
    root = logging.getLogger()
    for handler in root.handlers[:]:
        root.removeHandler(handler)
        handler.close()
    root.setLevel(config.level)
    root.addHandler(file_handler)
    root.addHandler(console_handler)
    logging.getLogger(__name__).info("Application log path: %s", path)
    return path
