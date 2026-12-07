"""A tiny in-process stand-in for the Uno Q's Bridge.

On the Uno Q the Python side and the microcontroller sketch talked through Bridge.provide() and
Bridge.notify(). On a Raspberry Pi both halves are Python in one program, so hardware.py keeps
the same calls and this module just hands them across:

    hardware.py  --notify("set_duty", ...)-->  mcu.py   (handlers registered with handle())
    mcu.py       --emit("telemetry", ...)--->  hardware.py  (callbacks registered with provide())
"""

import threading

_handlers = {}     # name -> function: commands going down to mcu.py
_callbacks = {}    # name -> function: telemetry coming up to hardware.py
_lock = threading.Lock()


def handle(name, function):
    """mcu.py: serve a command."""
    _handlers[name] = function


def provide(name, function):
    """hardware.py: receive telemetry."""
    _callbacks[name] = function


def notify(name, *args):
    """hardware.py: send a command down. A command nobody serves is ignored."""
    function = _handlers.get(name)
    if function is not None:
        with _lock:
            function(*args)


def emit(name, *args):
    """mcu.py: send telemetry up. Telemetry nobody listens to is dropped."""
    function = _callbacks.get(name)
    if function is not None:
        function(*args)
