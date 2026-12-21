import pytest
from tools.exclusive import simulator_lease


def test_second_simulator_refused():
    with simulator_lease():
        with pytest.raises(RuntimeError):
            with simulator_lease():
                pytest.fail("second simulation admitted")
    with simulator_lease():
        pass


def test_sealed_restart(tmp_path):
    from tools.seal import bind

    path = tmp_path / "build.json"
    original = dict(commit="a", diff="", files={"nav.yaml": "1"})
    bind(path, original)
    bind(path, original)
    for change in [
        dict(commit="b"),
        dict(diff="modified"),
        dict(files={"nav.yaml": "2"}),
    ]:
        with pytest.raises(ValueError):
            bind(path, {**original, **change})
    bind(path, original)
