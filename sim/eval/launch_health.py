"""Fail a simulation on child crashes, including failures during ros2 launch teardown."""
import os
from pathlib import Path
import re
import signal
import subprocess
import time


FAILURE = re.compile(r"process has died|SIGKILL|exit code -9\b|CRITICAL FAILURE: SERVER")


class LaunchHealth:
    def __init__(self, log):
        self.log = Path(log)
        self.next_check = 0.

    def check(self, *, final=False):
        # Only inspect once per wall second during sensor callbacks; always re-read after shutdown.
        if not final and time.monotonic() < self.next_check:
            return
        self.next_check = time.monotonic()+1.
        with self.log.open(errors='replace') as stream:
            for line in stream:
                if FAILURE.search(line):
                    raise RuntimeError(f'{self.log}: {line.split(", cmd ")[0].strip()}')

    def stop(self, proc, *, lifecycle_ok=False):
        """Only for a launch started with start_new_session=True by this evaluator."""
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
                raise RuntimeError(f'{self.log}: launch needed SIGKILL') from None
        for _ in range(25):
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                break
            time.sleep(.1)
        else:
            os.killpg(proc.pid, signal.SIGKILL)
            raise RuntimeError(f'{self.log}: launch left a live process group')

        self.check(final=True)
        if proc.returncode != 0 and not (lifecycle_ok and proc.returncode == 1):
            raise RuntimeError(f'{self.log}: launch exited {proc.returncode}')
        print('  launch group empty, no reported child failures', flush=True)
