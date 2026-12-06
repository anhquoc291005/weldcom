"""Wait for the passive render thread before Python destroys its GL context."""
from contextlib import contextmanager
import threading
from mujoco.viewer import launch_passive


@contextmanager
def passive_viewer(model, data, **kwargs):
    previous=set(threading.enumerate())
    viewer=launch_passive(model,data,**kwargs)
    render_threads=set(threading.enumerate())-previous
    try:
        yield viewer
    finally:
        viewer.close()
        for thread in render_threads:
            if thread is not threading.current_thread():
                thread.join(timeout=5)
