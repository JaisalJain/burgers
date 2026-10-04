"""The ``burgers`` command: parser wiring and the fast headless subcommands."""
import subprocess
import sys

import pytest

from burgers.cli import build_parser, main


def test_parser_has_all_subcommands() -> None:
    p = build_parser()
    for cmd in ("sim", "demo", "eval", "record", "build", "validate", "render"):
        assert p.parse_args([cmd]).cmd == cmd
    assert p.parse_args(["eval", "--video"]).video == 3


def test_build_check_reports_up_to_date(capsys) -> None:
    assert main(["build", "--check"]) == 0
    assert "up to date" in capsys.readouterr().out


def test_sim_headless_script_and_exit_code(capsys) -> None:
    assert main(["sim", "--headless", "--exit", "-c", "home; move 0.2 0.1 0.12; close; status"]) == 0
    assert "TCP [mm]      (200.0, 100.0, 120.0)" in capsys.readouterr().out
    assert main(["sim", "--headless", "--exit", "-c", "move 0.9 0 0"]) == 1


@pytest.mark.parametrize("cmd", [["sim", "--smoke"], ["demo", "--smoke"]])
def test_viewer_commands_smoke(cmd: list[str]) -> None:
    assert main(cmd) == 0


def test_module_entry_point() -> None:
    r = subprocess.run([sys.executable, "-m", "burgers", "--version"], capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.startswith("burgers ")
