"""CSV + JSON-sidecar recorder used by the GUI (thread-safe, buffered)."""
from __future__ import annotations

import csv
import datetime as _dt
import json
import os
import platform
import threading
from typing import List, Optional

from .analysis import csv_header


class GaitRecorder:
    def __init__(self):
        self._lock = threading.Lock()
        self._fh = None
        self._writer = None
        self.path: Optional[str] = None
        self.rows = 0
        self._t0: Optional[float] = None

    @property
    def active(self) -> bool:
        return self._fh is not None

    def start(self, directory: str, prefix: str, meta: dict) -> str:
        os.makedirs(directory, exist_ok=True)
        stamp = _dt.datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(directory, f'{prefix}_{stamp}.csv')
        meta = dict(meta)
        meta.setdefault('created', _dt.datetime.now().astimezone().isoformat())
        meta.setdefault('host', {'python': platform.python_version(), 'platform': platform.platform()})
        meta['ros_distro'] = os.environ.get('ROS_DISTRO', '')
        meta['units'] = {'time_s': 's (simulation time, from first sample)', 'angle': 'deg',
                         'velocity': 'deg/s', 'torque': 'N m',
                         'convention': 'hip flexion, knee flexion, ankle dorsiflexion positive'}
        with open(os.path.splitext(path)[0] + '.json', 'w') as fh:
            json.dump(meta, fh, indent=2, default=str)
        with self._lock:
            self._fh = open(path, 'w', newline='')
            self._writer = csv.writer(self._fh)
            self._writer.writerow(csv_header())
            self.path, self.rows, self._t0 = path, 0, None
        return path

    def write(self, row: List[float]) -> None:
        with self._lock:
            if self._writer is None:
                return
            if self._t0 is None:
                self._t0 = row[0]
            row = [row[0] - self._t0] + list(row[1:])
            self._writer.writerow([f'{v:.6f}' if isinstance(v, float) else v for v in row])
            self.rows += 1

    def stop(self) -> Optional[str]:
        with self._lock:
            if self._fh is None:
                return None
            self._fh.close()
            self._fh = self._writer = None
            return self.path
