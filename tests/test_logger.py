import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from utils.logger import setup_logger, logger

def test_logger_creation():
    # Test that we can create a logger
    log = setup_logger("test_logger", level=20)  # INFO
    assert log is not None
    assert log.name == "test_logger"

def test_default_logger():
    # Test that the default logger is set up
    assert logger is not None
    assert logger.name == "ares"

if __name__ == '__main__':
    test_logger_creation()
    test_default_logger()
    print("All logger tests passed!")