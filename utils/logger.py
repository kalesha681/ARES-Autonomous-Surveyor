"""
Logging configuration for ARES.
Provides a logger with JSON formatting if pythonjsonlogger is available,
otherwise falls back to standard formatting.
"""

import logging
import sys

try:
    from pythonjsonlogger import jsonlogger
    HAS_JSON_LOGGER = True
except ImportError:
    HAS_JSON_LOGGER = False
    jsonlogger = None

def setup_logger(name: str = "ares", level: int = logging.INFO) -> logging.Logger:
    """
    Set up and return a logger.
    If pythonjsonlogger is available, use JSON formatting; otherwise, use standard formatting.
    """
    logger = logging.getLogger(name)
    logger.setLevel(level)

    # Avoid adding multiple handlers if setup_logger is called multiple times
    if logger.handlers:
        return logger

    # Create a stream handler that outputs to stdout
    handler = logging.StreamHandler(sys.stdout)
    if HAS_JSON_LOGGER:
        formatter = jsonlogger.JsonFormatter(
            '%(asctime)s %(name)s %(levelname)s %(message)s %(pathname)s %(lineno)d'
        )
    else:
        formatter = logging.Formatter(
            '%(asctime)s - %(name)s - %(levelname)s - %(message)s (%(pathname)s:%(lineno)d)'
        )
    handler.setFormatter(formatter)
    logger.addHandler(handler)

    return logger

# Default logger for use across the module
logger = setup_logger()