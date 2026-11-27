"""run.sh: what it starts, and that a bad download installs nothing. No network, no SDK."""
import os
import pathlib
import pty
import shutil
import subprocess

import pytest

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / "run.sh"
SDK = "nmotion_transport_python_linux_x86_64_v0-1-8-beta"


def executable(path, body):
    path.write_text(f"#!/bin/sh\n{body}\n")
    path.chmod(0o755)
    return path


@pytest.fixture
def folder(tmp_path):
    shutil.copy(SCRIPT, tmp_path / "run.sh")
    # An interpreter that is "3.10", has whatever SDK $SDK_FOUND says, and prints what it is asked to run.
    executable(tmp_path / "python", """
case "$*" in
    *version_info*) exit 0 ;;
    *getCurrentLibraryVersion*) [ -n "$SDK_FOUND" ] && echo "$SDK_FOUND"; exit 0 ;;
esac
echo "RUN $*" """)
    return tmp_path


def run(folder, *args, sdk="0.1.8-beta", **kw):
    env = {**os.environ, "PYTHON": str(folder / "python"), "SDK_FOUND": sdk,
           "PATH": f"{folder}:{os.environ['PATH']}"}
    return subprocess.run([str(folder / "run.sh"), *args], env=env, cwd="/", capture_output=True, text=True,
                          timeout=30, **kw)


@pytest.mark.parametrize("args, started", [
    ((), "RUN -m config_tool"),
    (("--port", "/dev/ttyACM1"), "RUN -m config_tool --port /dev/ttyACM1"),
    (("config_tool/probes/probe_activation.py", "--go"), "RUN config_tool/probes/probe_activation.py --go"),
])
def test_what_it_starts(folder, args, started):
    done = run(folder, *args)
    assert done.returncode == 0 and done.stdout.splitlines()[-1] == started, done.stderr


def test_without_a_terminal_nothing_is_downloaded(folder):
    executable(folder / "curl", "echo called > curl-was-called")
    done = run(folder, sdk="", stdin=subprocess.DEVNULL)
    assert done.returncode == 1 and "terminal" in done.stderr and "RUN" not in done.stdout
    assert not (folder / "curl-was-called").exists() and not (folder / "vendor").exists()


@pytest.mark.parametrize("answer, message", [("n\n", "nothing was downloaded"), ("y\n", "checksum")])
def test_a_refused_or_altered_download_installs_nothing(folder, answer, message):
    executable(folder / "curl", 'while [ "$1" != -o ]; do shift; done; echo altered > "$2"')
    terminal, stdin = pty.openpty()
    try:
        os.write(terminal, answer.encode())
        done = run(folder, sdk="", stdin=stdin)
    finally:
        os.close(terminal)
        os.close(stdin)
    assert done.returncode == 1 and message in done.stderr and "RUN" not in done.stdout
    assert not list(folder.glob("vendor/*"))


def test_an_sdk_that_cannot_be_imported_is_reported(folder):
    (folder / "vendor" / SDK).mkdir(parents=True)
    done = run(folder, sdk="")
    assert done.returncode == 1 and "delete that folder" in done.stderr


def test_the_wrong_python_is_refused(folder):
    executable(folder / "python", "exit 1")
    done = run(folder)
    assert done.returncode == 1 and "not a Python 3.10" in done.stderr
