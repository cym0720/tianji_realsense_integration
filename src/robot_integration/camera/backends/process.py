"""Isolate one RealSense SDK pipeline in a supervised child process."""
from __future__ import annotations

import multiprocessing as mp
from multiprocessing import shared_memory
import numpy as np

from robot_integration.information.camera import CameraSamples, DepthFrame, Frame


def _frame_metadata(frame, memory):
    if frame is None:
        return None
    image = np.ascontiguousarray(frame.image)
    if memory is None or image.nbytes > memory.size:
        raise RuntimeError("camera frame exceeds shared memory capacity")
    memory.buf[:image.nbytes] = image.view(np.uint8).reshape(-1)
    return (image.shape, image.dtype.str, frame.number, frame.device_timestamp_ms,
            frame.timestamp_domain, frame.received_monotonic_ns,
            getattr(frame, "depth_scale_m", None), getattr(frame, "aligned_to", None))


def _capture_process(config, connection, memory_names):
    # Import the SDK backend only inside the spawned process. A blocked SDK
    # call cannot hold the manager's thread or the other camera pipelines.
    from robot_integration.camera.backends.realsense import RealSenseBackend

    memory = {}
    backend = RealSenseBackend(config)
    try:
        memory = {stream: shared_memory.SharedMemory(name=name)
                  for stream, name in memory_names.items()}
        backend.open()
        connection.send(("ready", backend.active_fps, backend.active_depth_fps, backend.active_profiles))
        while True:
            try:
                samples = backend.read_samples(timeout_s=0.25)
            except TimeoutError:
                if connection.poll() and connection.recv() == "stop":
                    break
                continue
            color = _frame_metadata(samples.color, memory.get("color"))
            depth = _frame_metadata(samples.depth, memory.get("depth"))
            connection.send(("frame", color, depth))
            # Keep shared memory immutable until the parent has copied it.
            if connection.recv() != "next":
                break
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            connection.send(("error", f"{type(exc).__name__}: {exc}"))
        except (EOFError, BrokenPipeError, OSError):
            pass
    finally:
        try:
            backend.close()
        finally:
            for item in memory.values():
                item.close()
            connection.close()


class ProcessRealSenseBackend:
    """A single-camera backend with bounded SDK process shutdown.

    The shared memory slots hold only one outstanding RGB/depth sample. The
    manager copies frames into its normal bounded buffers before acknowledging
    the child, so frames are never overwritten while the parent reads them.
    """

    _OPEN_TIMEOUT_S = 8.0
    _STOP_TIMEOUT_S = 0.5

    def __init__(self, config):
        self.config = config
        self.active_profiles = {}
        self.active_fps = None
        self.active_depth_fps = None
        self._context = mp.get_context("spawn")
        self._process = None
        self._connection = None
        self._memory = {}
        self._generation = 0

    def open(self):
        if self._process is not None:
            raise RuntimeError("camera process is already open")
        config = self.config
        try:
            if config.enable_color:
                self._memory["color"] = shared_memory.SharedMemory(
                    create=True, size=config.width * config.height * 3)
            if config.depth.enabled:
                pixels = config.depth.width * config.depth.height
                if config.depth.align_to_color:
                    pixels = max(pixels, config.width * config.height)
                self._memory["depth"] = shared_memory.SharedMemory(create=True, size=pixels * 2)
            parent, child = self._context.Pipe()
            self._connection = parent
            self._process = self._context.Process(
                target=_capture_process, name=f"realsense-{config.name}",
                args=(config, child, {key: value.name for key, value in self._memory.items()}),
                daemon=True,
            )
            try:
                self._process.start()
            finally:
                child.close()
            message = self._receive(self._OPEN_TIMEOUT_S)
            if message[0] != "ready":
                raise RuntimeError(f"unexpected camera startup message: {message[0]}")
            self.active_fps, self.active_depth_fps, self.active_profiles = message[1:]
            self._generation += 1
        except BaseException:
            self.close()
            raise

    def _receive(self, timeout_s):
        if self._connection is None or self._process is None:
            raise RuntimeError("camera process is not open")
        if not self._connection.poll(timeout_s):
            if not self._process.is_alive():
                raise RuntimeError(f"camera process exited ({self._process.exitcode})")
            raise TimeoutError(f"No camera process message within {timeout_s:g}s")
        try:
            message = self._connection.recv()
        except EOFError as exc:
            raise RuntimeError("camera process disconnected") from exc
        if message[0] == "error":
            raise RuntimeError(message[1])
        return message

    def _frame(self, stream, metadata):
        if metadata is None:
            return None
        shape, dtype, number, timestamp, domain, received, scale, aligned = metadata
        image = np.ndarray(shape, dtype=np.dtype(dtype), buffer=self._memory[stream].buf).copy()
        image.setflags(write=False)
        args = (self.config.name, image, number, timestamp, domain, received, self._generation)
        return Frame(*args) if stream == "color" else DepthFrame(*args, scale, aligned_to=aligned)

    def read_samples(self, timeout_s=0.5):
        message = self._receive(timeout_s)
        if message[0] != "frame":
            raise RuntimeError(f"unexpected camera message: {message[0]}")
        color = self._frame("color", message[1])
        depth = self._frame("depth", message[2])
        try:
            self._connection.send("next")
        except (BrokenPipeError, EOFError, OSError) as exc:
            raise RuntimeError("camera process disconnected while acknowledging frame") from exc
        return CameraSamples(color=color, depth=depth)

    def close(self):
        self.active_profiles = {}
        process = self._process
        connection = self._connection
        if process is not None and process.pid is not None:
            if process.is_alive() and connection is not None:
                try:
                    connection.send("stop")
                except (BrokenPipeError, EOFError, OSError):
                    pass
                process.join(self._STOP_TIMEOUT_S)
            if process.is_alive():
                process.terminate()
                process.join(self._STOP_TIMEOUT_S)
            if process.is_alive():
                process.kill()
                process.join(self._STOP_TIMEOUT_S)
            if process.is_alive():
                raise RuntimeError(f"camera process {process.pid} did not exit")
            process.close()
        if connection is not None:
            connection.close()
        self._process = self._connection = None
        self.active_fps = self.active_depth_fps = None
        for item in self._memory.values():
            item.close()
            item.unlink()
        self._memory.clear()
