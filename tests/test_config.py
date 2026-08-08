import os
import sys
import tempfile
import yaml
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from utils.config import get, reload, _config_cache

def test_default_config():
    # Ensure we start with a clean cache
    reload()
    # Test that default values are present
    assert get('flight', 'flight_height') == 2.5
    assert get('camera', 'frame_w') == 640
    assert get('vision', 'BLOCK_FORWARD') == 1

def test_local_override():
    # Create a temporary local.yaml
    config_dir = os.path.join(os.path.dirname(__file__), '..', 'config')
    local_path = os.path.join(config_dir, 'local.yaml')

    # Backup if exists
    if os.path.exists(local_path):
        with open(local_path, 'r') as f:
            backup = f.read()
    else:
        backup = None

    try:
        # Write override data
        override_data = {
            'flight': {
                'flight_height': 99.0
            },
            'camera': {
                'frame_w': 800
            }
        }
        with open(local_path, 'w') as f:
            yaml.dump(override_data, f)

        # Reload config
        reload()

        # Test overrides
        assert get('flight', 'flight_height') == 99.0
        assert get('camera', 'frame_w') == 800

        # Test that non-overridden values are still there
        assert get('camera', 'frame_h') == 480
    finally:
        # Restore or remove local.yaml
        if backup is not None:
            with open(local_path, 'w') as f:
                f.write(backup)
        else:
            if os.path.exists(local_path):
                os.remove(local_path)
        # Reload to restore original state
        reload()

if __name__ == '__main__':
    test_default_config()
    test_local_override()
    print("All config tests passed!")