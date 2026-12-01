import os

import pytest

from gsnet_grasp import paths


def test_env_override(monkeypatch, tmp_path):
    monkeypatch.setenv("GSNET_ROOT", str(tmp_path))
    assert paths.graspness_root() == str(tmp_path)
    assert paths.example_data("depth.png") == os.path.join(str(tmp_path), "doc", "example_data", "depth.png")


def test_walks_up_to_third_party(monkeypatch, tmp_path):
    monkeypatch.delenv("GSNET_ROOT", raising=False)
    root = tmp_path / "ws" / "third_party" / "graspness"
    root.mkdir(parents=True)
    fake = tmp_path / "ws" / "src" / "gsnet_grasp" / "gsnet_grasp" / "paths.py"
    fake.parent.mkdir(parents=True)
    fake.write_text("")
    monkeypatch.setattr(paths, "__file__", str(fake))
    assert paths.graspness_root() == str(root)


def test_not_found_message(monkeypatch, tmp_path):
    monkeypatch.delenv("GSNET_ROOT", raising=False)
    fake = tmp_path / "x" / "paths.py"
    fake.parent.mkdir()
    fake.write_text("")
    monkeypatch.setattr(paths, "__file__", str(fake))
    with pytest.raises(FileNotFoundError, match="GSNET_ROOT"):
        paths.graspness_root()
