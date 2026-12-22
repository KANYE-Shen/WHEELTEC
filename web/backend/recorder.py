from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path
import time


class Recorder:
    def __init__(self, window_s=60.0, max_dir_bytes=500*1024*1024):
        self.window_s, self.max_dir_bytes = window_s, max_dir_bytes
        self.samples = deque()

    def add(self, value, timestamp=None):
        now = time.time() if timestamp is None else timestamp
        self.samples.append((now, value))
        while self.samples and now-self.samples[0][0] > self.window_s:
            self.samples.popleft()

    def snapshot(self, out_dir, now=None):
        directory = Path(out_dir)
        directory.mkdir(parents=True, exist_ok=True)
        stamp = time.time() if now is None else now
        payload = ''.join(json.dumps({'timestamp': t, **v}, separators=(',', ':'))+'\n'
                         for t, v in self.samples.copy() if stamp-t <= self.window_s).encode()
        if len(payload) > self.max_dir_bytes:
            raise ValueError('flight snapshot exceeds disk quota')
        path = directory / f"flight_{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')}.jsonl"
        files = sorted((p for p in directory.glob('flight_*.jsonl')), key=lambda p: p.stat().st_mtime)
        total = sum(p.stat().st_size for p in files)+len(payload)
        for old in files:
            if total <= self.max_dir_bytes:
                break
            total -= old.stat().st_size
            old.unlink()
        path.write_bytes(payload)
        return path
