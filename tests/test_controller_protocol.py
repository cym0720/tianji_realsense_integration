import shutil
import select
import socket
import subprocess
import tempfile
import time
from pathlib import Path

import pytest

from robot_integration.controller_client import ControllerClient


ROOT = Path(__file__).resolve().parents[1]


def _free_loopback_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _wait_for(predicate, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.01)
    return predicate()


def test_controller_client_interoperates_with_cpp_status_server():
    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.skip("C++ compiler is unavailable")

    with tempfile.TemporaryDirectory(prefix="controller-protocol-") as temp_dir:
        executable = Path(temp_dir) / "status_server_fixture"
        compile_result = subprocess.run(
            [compiler, "-std=c++11", "-O2", "-pthread",
             "-I", str(ROOT / "controller/include/telemetry"),
             "-I", str(ROOT / "controller/include/control"),
             str(ROOT / "controller/src/telemetry/status_server.cpp"),
             str(ROOT / "tests/status_server_fixture.cpp"), "-o", str(executable)],
            cwd=ROOT, capture_output=True, text=True, timeout=20,
        )
        assert compile_result.returncode == 0, compile_result.stderr

        port = _free_loopback_port()
        process = subprocess.Popen(
            [str(executable), str(port)], cwd=ROOT,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        client = None
        try:
            readable, _, _ = select.select([process.stdout], [], [], 2.0)
            assert readable, "C++ status fixture did not become ready"
            ready_line = process.stdout.readline()
            assert ready_line.strip() == f"READY {port}"
            client = ControllerClient("127.0.0.1", port, reconnect_initial_s=.02,
                                      reconnect_max_s=.05, connect_timeout_s=.2,
                                      io_timeout_s=.05).start()
            first = _wait_for(lambda: client.latest
                              if client.latest and client.latest.message.get("sequence") == 42
                              else None, timeout_s=2.0)
            assert first is not None
            assert first.message == {"sequence": 42, "source": "cpp_fixture"}
            assert first.received_monotonic_ns > 0
            assert first.connection_generation == 1

            second = _wait_for(lambda: client.latest
                               if client.latest and client.latest.message.get("sequence") == 43
                               else None, timeout_s=2.0)
            assert second is not None
            assert second.message["sequence"] == 43
            assert second.connection_generation == first.connection_generation

            client.close()
            client = None
            assert process.wait(timeout=2) == 0
        finally:
            if client is not None:
                client.close()
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1)
            if process.stdout:
                process.stdout.close()
            if process.stderr:
                process.stderr.close()
