"""
Configuration loader for ARES.
Loads YAML configuration files and provides easy access to settings.
"""

import os
import yaml
from typing import Any, Dict

CONFIG_DIR = os.path.join(os.path.dirname(__file__), '..', 'config')
_DEFAULT_CONFIG_PATH = os.path.join(CONFIG_DIR, 'default.yaml')
_USER_CONFIG_PATH = os.path.join(CONFIG_DIR, 'local.yaml')  # optional, not in repo

_config_cache: Dict[str, Any] = {}

def _load_yaml(path: str) -> Dict[str, Any]:
    if not os.path.exists(path):
        return {}
    with open(path, 'r') as f:
        return yaml.safe_load(f) or {}

def get_config() -> Dict[str, Any]:
    """
    Returns the merged configuration dictionary.
    Loads default.yaml then local.yaml (if exists) and merges them.
    """
    global _config_cache
    if not _config_cache:
        base = _load_yaml(_DEFAULT_CONFIG_PATH)
        local = _load_yaml(_USER_CONFIG_PATH)
        # deep merge: local overrides base
        merged = {}
        for k, v in base.items():
            merged[k] = v
        for k, v in local.items():
            if k in merged and isinstance(merged[k], dict) and isinstance(v, dict):
                merged[k] = {**merged[k], **v}
            else:
                merged[k] = v
        _config_cache = merged
    return _config_cache

def get(section: str, key: str = None, default: Any = None) -> Any:
    """
    Get a configuration value.
    If key is None, returns the whole section dictionary.
    """
    cfg = get_config()
    if section not in cfg:
        return default if key is not None else {}
    sect = cfg[section]
    if key is None:
        return sect
    return sect.get(key, default)

def reload() -> None:
    """Clear cache and reload config from files."""
    global _config_cache
    _config_cache = {}
    get_config()  # reload