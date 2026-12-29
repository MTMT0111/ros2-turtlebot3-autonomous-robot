"""Manage the isolated ROS and Gazebo processes used by both experiments."""

from contextlib import contextmanager
import os
import signal
import subprocess


@contextmanager
def processes(folder):
    """Isolate process groups and save their output, including on a failed startup."""
    jobs = {}

    def start(name, *cmd):
        with (folder / f'{name}.log').open('wb') as log:
            jobs[name] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                          start_new_session=True)

    def check():
        for name, job in jobs.items():
            if job.poll() is not None:
                raise RuntimeError(f'{name} exited with {job.returncode}')

    try:
        yield start, check
    except BaseException:
        for name in jobs:
            text = (folder / f'{name}.log').read_text(errors='replace')
            print(f'--- {name} ---\n{text[-3400:]}')
        raise
    finally:
        for job in jobs.values():
            try:
                os.killpg(job.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for job in jobs.values():
            try:
                job.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(job.pid, signal.SIGKILL)
                job.wait()
