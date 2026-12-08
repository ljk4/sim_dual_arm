"""Engineering-only commands must not write into formal output slots."""

from __future__ import annotations

import sys

import pytest

from dual_arm_rl import cli, collector


@pytest.mark.parametrize(
    ("command", "flags"),
    [
        (cli, ["--mechanism-smoke"]),
        (collector, ["--purpose", "pilot", "--checkpoint", "unused.pt"]),
    ],
)
@pytest.mark.parametrize("destination", ["models", "debug", "symlink"])
def test_engineering_command_rejects_output_outside_debug(
    command, flags, destination, tmp_path, monkeypatch, capsys
):
    debug = tmp_path / "debug"
    debug.mkdir()
    if destination == "symlink":
        (debug / "escape").symlink_to(tmp_path, target_is_directory=True)
        output = debug / "escape" / "models" / "pilot"
    elif destination == "models":
        output = tmp_path / "models" / "pilot"
    else:
        output = debug

    argv = ["rl", "--config", "unused.yaml", "--output", str(output), *flags]
    monkeypatch.setattr(sys, "argv", argv)
    with pytest.raises(SystemExit) as error:
        command.main()
    assert error.value.code == 2
    assert "output must be isolated under debug" in capsys.readouterr().err
    assert not (tmp_path / "models").exists()
    assert list(debug.glob("*.pt")) == []
