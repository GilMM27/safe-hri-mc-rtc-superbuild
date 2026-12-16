"""Load the integration points provided by an explicit PANORAMICS checkout."""
import importlib.util
import sys


def use_checkout(root):
    sys.path[:0] = [str(root), str(root / 'scripts'), str(root / 'deps/pano2kinematics')]


def load_launcher(root):
    spec = importlib.util.spec_from_file_location('panoramics_launcher', root / 'scripts/panoramics_launcher.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
