"""IPv6-loopback gateway wrapper for the M1 run.

The current WSL stack has working IPv6 loopback but non-working IPv4 loopback.
xdyn already listens on IPv6; this wrapper makes the existing gateway listen on
``[::1]`` and resolve its xdyn client connection to ``::1`` without changing
the frozen G12 gateway source.
"""
import socket

# The gateway connects to ws://127.0.0.1:12357 internally.
_original_getaddrinfo = socket.getaddrinfo


def _getaddrinfo(host, port, *args, **kwargs):
    if host in ("127.0.0.1", "localhost") and port == 12357:
        host = "::1"
    return _original_getaddrinfo(host, port, *args, **kwargs)


socket.getaddrinfo = _getaddrinfo

import websockets.sync.server as _server  # noqa: E402

_original_serve = _server.serve


def _serve(handler, host, port, *args, **kwargs):
    if host == "127.0.0.1":
        host = "::1"
        kwargs["family"] = socket.AF_INET6
    return _original_serve(handler, host, port, *args, **kwargs)


_server.serve = _serve

from ros2.twin_axial_g12_real_v3.gateway import main  # noqa: E402

if __name__ == "__main__":
    main()
