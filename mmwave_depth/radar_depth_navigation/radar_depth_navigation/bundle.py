"""Read an exported mmWave model bundle (mmwave-model's scripts/export_model.py). No ROS imports.

The node runs the bundle's own runner, mmwave_depth.py, for preprocessing and inference, so the
signal processing always matches the model it ships with; the bundle's `selftest` checks that
runner against the training cluster's outputs. The radar settings come from the bundle's
radar_profile.json, which must equal the profile in model.json that the model was trained with.
"""
import importlib.util
import json
import math
import os
import sys

REQUIRED = ('model.onnx', 'model.json', 'radar_profile.json', 'mmwave_depth.py')
NOT_SETTINGS = ('name', 'details')   # model.json radar_profile keys that are labels, not settings


def bundle_path(path):
    """Absolute bundle directory; raises if it lacks a file the node needs."""
    if not path:
        raise ValueError('no model bundle given; set the bundle parameter to the bundle directory')
    path = os.path.abspath(os.path.expanduser(path))
    missing = [name for name in REQUIRED if not os.path.isfile(os.path.join(path, name))]
    if missing:
        raise FileNotFoundError(f'{path} is not a model bundle: missing {", ".join(missing)}')
    return path


def read_json(bundle, name):
    with open(os.path.join(bundle, name)) as f:
        return json.load(f)


def load_module(bundle, name):
    """Import <bundle>/<name>.py by path, under its own module name."""
    spec = importlib.util.spec_from_file_location(name, os.path.join(bundle, name + '.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def profile_mismatches(trained, radar):
    """Settings in which the radar profile differs from the model's training profile.

    Args:
        trained: model.json "radar_profile" (the profile every training session used).
        radar: radar_profile.json "xwr_config" (what the radar will be configured with).

    Returns:
        One "key: model ..., radar ..." line per difference; empty if the profiles match.
    """
    differences = []
    for key, value in trained.items():
        if key in NOT_SETTINGS:
            continue
        other = radar.get(key)
        numbers = all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in (value, other))
        same = math.isclose(value, other, rel_tol=1e-9, abs_tol=1e-9) if numbers else value == other
        if not same:
            differences.append(f'{key}: model {value}, radar {other}')
    return differences
