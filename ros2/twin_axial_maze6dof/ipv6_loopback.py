"""Redirect IPv4 loopback xdyn connections to IPv6 on the current WSL stack."""
import socket
from contextlib import contextmanager


@contextmanager
def ipv6_xdyn_loopback():
    """Map 127.0.0.1:12357 to [::1]:12357 for the frozen G12 client code.

    On the NixOS/WSL version used for this run xdyn listens on ``[::]:12357``
    while IPv4 loopback connections time out.  The mapping is scoped to the
    solver port and restored immediately after the trial.
    """
    original = socket.getaddrinfo

    def patched(host, port, *args, **kwargs):
        if host in ("127.0.0.1", "localhost") and port == 12357:
            host = "::1"
        return original(host, port, *args, **kwargs)

    socket.getaddrinfo = patched
    try:
        yield
    finally:
        socket.getaddrinfo = original
