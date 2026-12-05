"""Locate the GSNet code/weights (third_party/graspness) without hard-coded paths.

Order: $GSNET_ROOT, then the first `third_party/graspness` found walking up from
this file (works from the source tree, a --symlink-install build, or install/).
"""
import os

_REL = os.path.join("third_party", "graspness")


def graspness_root():
    env = os.environ.get("GSNET_ROOT")
    if env:
        return os.path.abspath(os.path.expanduser(env))
    d = os.path.dirname(os.path.realpath(__file__))
    while True:
        cand = os.path.join(d, _REL)
        if os.path.isdir(cand):
            return cand
        parent = os.path.dirname(d)
        if parent == d:
            raise FileNotFoundError(
                f"could not find {_REL} above {__file__}; set GSNET_ROOT to the graspness directory")
        d = parent


def example_data(name=""):
    return os.path.join(graspness_root(), "doc", "example_data", name)
