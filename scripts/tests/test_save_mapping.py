from types import SimpleNamespace
from pathlib import Path
import importlib.util
import pytest

spec = importlib.util.spec_from_file_location("save_mapping", Path(__file__).parents[1] / "save_mapping.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


@pytest.mark.parametrize("fail", ["", "before_finish.pbstream", "finish_trajectory", "map.pbstream", "export"])
def test_order(tmp_path, fail):
    steps = []
    out = tmp_path / "site"

    def step(name):
        steps.append(name)
        if name == fail:
            raise RuntimeError(name)

    def call(name, **kw):
        if name == "get_trajectory_states":
            return SimpleNamespace(trajectory_states=SimpleNamespace(
                trajectory_id=[0, 3], trajectory_state=[2, 0], ACTIVE=0))
        if name == "write_state":
            path = Path(kw["filename"])
            assert kw["include_unfinished_submaps"]
            step(path.name)
            path.write_bytes(b"snapshot")
        else:
            assert kw["trajectory_id"] == 3
            step(name)

    def export(cmd, cwd, check):
        assert check and Path(cwd) == out
        assert "--pbstream_filename=" + str(out / "map.pbstream") in cmd
        step("export")
        for name in ["map.pgm", "map.yaml"]:
            (out / name).write_bytes(b"test")

    expected = ["before_finish.pbstream", "finish_trajectory", "map.pbstream", "export"]
    if fail:
        with pytest.raises(RuntimeError):
            module.save(out, 3, .05, call, export)
        assert steps == expected[:expected.index(fail)+1]
    else:
        module.save(out, 3, .05, call, export)
        assert steps == expected
        with pytest.raises(FileExistsError):
            module.save(out, 3, .05, call, export)
        with pytest.raises(RuntimeError):
            module.save(tmp_path / "wrong", 0, .05, call, export)
        assert steps == expected
