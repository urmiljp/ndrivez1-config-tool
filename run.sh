#!/usr/bin/env bash
# Start the config tool, or one of its command-line tools, with Python 3.10 and the vendor SDK.
#
#   ./run.sh                           the page, on /dev/ttyACM0 (choose another port on the page)
#   ./run.sh --port /dev/ttyACM1
#   ./run.sh FILE.py [arguments]       a command-line tool, for example
#   ./run.sh config_tool/probes/probe_activation.py --go
#
# Set PYTHON=/path/to/python3.10 to choose the interpreter.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

SDK_VERSION=0.1.8-beta
SDK_NAME=nmotion_transport_python_linux_x86_64_v0-1-8-beta
SDK_URL=https://software.nmotion.in/$SDK_NAME.zip
SDK_SHA256=5caa2ad3b6e7e133b363666b8e290402a3e5280e611d4746f0290b5024c9dc89

fail() {
    echo "run.sh: $*" >&2
    exit 1
}

usable() {
    "$1" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))' >/dev/null 2>&1
}

find_python() {
    if [ -n "${PYTHON:-}" ]; then
        usable "$PYTHON" || fail "PYTHON=$PYTHON is not a Python 3.10"
        echo "$PYTHON"
        return
    fi
    local candidate
    for candidate in .venv*/bin/python python3.10 python3; do
        if usable "$candidate"; then
            echo "$candidate"
            return
        fi
    done
    fail "Python 3.10 was not found. Install it (see the README) or set PYTHON=/path/to/python3.10"
}

# The version of the SDK this interpreter can import, or nothing.
sdk_version() {
    "$py" -c 'import nmotion_transport as nt; print(nt.getCurrentLibraryVersion())' 2>/dev/null | tail -n 1
}

fetch_sdk() {
    echo "The NMotion SDK $SDK_VERSION is needed. It is NMotion's software and not part of this tool."
    echo "  from: $SDK_URL"
    echo "  to:   $PWD/vendor/"
    [ -t 0 ] || fail "start run.sh in a terminal to download it, or install it by hand (see the README)"
    local answer=""
    read -r -p "Download it now? [y/N] " answer || true
    [[ $answer == [yY] ]] || fail "nothing was downloaded"
    command -v curl >/dev/null || fail "curl is needed for the download"
    mkdir -p vendor
    local zip="vendor/$SDK_NAME.zip" unpack
    curl -fL --proto '=https' -o "$zip" "$SDK_URL" || fail "the download failed"
    if ! echo "$SDK_SHA256  $zip" | sha256sum --check --status; then
        rm -f "$zip"
        fail "the download does not match the expected checksum; nothing was installed"
    fi
    # Unpacked aside and moved into place, so an interrupted run leaves no half-installed SDK.
    unpack=$(mktemp -d vendor/unpack.XXXXXX)
    "$py" -I -m zipfile -e "$zip" "$unpack" || fail "unpacking failed"
    mv "$unpack/$SDK_NAME" vendor/
    rm -rf "$unpack" "$zip"
}

py=$(find_python)

if [ "$(sdk_version)" != "$SDK_VERSION" ]; then
    [ -d "vendor/$SDK_NAME" ] || fetch_sdk
    export PYTHONPATH="$PWD/vendor/$SDK_NAME${PYTHONPATH:+:$PYTHONPATH}"
    [ "$(sdk_version)" = "$SDK_VERSION" ] ||
        fail "the SDK in vendor/$SDK_NAME cannot be imported; delete that folder and run this again"
fi

# Advice only: the tool starts either way, and the page lists ports as they appear.
shopt -s nullglob
ports=(/dev/ttyACM* /dev/ttyUSB*)
[ ${#ports[@]} -gt 0 ] || echo "No serial port yet: plug in the NLink."
for port in "${ports[@]}"; do
    if [ ! -r "$port" ] || [ ! -w "$port" ]; then
        echo "No permission for $port. Fix: sudo usermod -aG dialout \"\$USER\", then log out and in."
    fi
done

# exec, so that Ctrl+C and other signals reach the program that has to stop the motor.
if [[ ${1:-} == *.py ]]; then
    exec "$py" "$@"
fi
exec "$py" -m config_tool "$@"
