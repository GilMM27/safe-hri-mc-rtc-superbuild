"""Bounded background recording for the live dense PANORAMICS runner."""
import copy
import queue
import threading

import numpy as np
from pano2kinematics.methods.v2.outputs import V2OutputWriter


class AsyncV2OutputWriter(V2OutputWriter):
    """Preserve every frame and its order while overlapping compression with inference."""

    def __init__(self, root, overwrite=False):
        super().__init__(root, overwrite=overwrite)
        self._pending = queue.Queue(maxsize=8)
        self._failure = None
        self._closed = False
        self._worker = threading.Thread(target=self._write_pending, name='smpl-dense-recorder', daemon=True)
        self._worker.start()

    def _write_pending(self):
        while True:
            item = self._pending.get()
            if item is None:
                break
            if self._failure is None:
                try:
                    super().write_frame(*item)
                except Exception as exc:
                    self._failure = exc

    def write_frame(self, frame_index, prediction, metadata):
        if self._closed:
            raise RuntimeError('Recording is closed')
        if self._failure is not None:
            raise RuntimeError('Background recording failed') from self._failure
        snapshot = None if prediction is None else {
            key: np.asarray(value).copy() for key, value in prediction.items()
        }
        item = (frame_index, snapshot, copy.deepcopy(metadata))
        while True:
            try:
                self._pending.put(item, timeout=.1)
                break
            except queue.Full:
                if self._failure is not None:
                    raise RuntimeError('Background recording failed') from self._failure
        if self._failure is not None:
            raise RuntimeError('Background recording failed') from self._failure

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._pending.put(None)
        self._worker.join()
        super().close()
        if self._failure is not None:
            raise RuntimeError('Background recording failed') from self._failure
