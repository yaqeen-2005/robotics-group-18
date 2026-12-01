"""Tiny length-prefixed protocol between the ROS node and the GSNet server.

Each message is an 8-byte big-endian length followed by an uncompressed .npz.
Arrays only; np.load is called with allow_pickle=False so a peer can't make us
execute code. The server binds to localhost by default.
"""
import io
import socket
import struct

import numpy as np

_HDR = struct.Struct(">Q")
MAX_MSG = 512 * 1024 * 1024


def pack(**arrays):
    buf = io.BytesIO()
    np.savez(buf, **{k: np.asarray(v) for k, v in arrays.items()})
    data = buf.getvalue()
    return _HDR.pack(len(data)) + data


def unpack(data):
    with np.load(io.BytesIO(data), allow_pickle=False) as z:
        return {k: z[k] for k in z.files}


def _recv_exact(sock, n):
    chunks = []
    while n:
        c = sock.recv(min(n, 1 << 20))
        if not c:
            raise ConnectionError("peer closed the connection")
        chunks.append(c)
        n -= len(c)
    return b"".join(chunks)


def send_msg(sock, **arrays):
    sock.sendall(pack(**arrays))


def recv_msg(sock):
    (n,) = _HDR.unpack(_recv_exact(sock, _HDR.size))
    if n > MAX_MSG:
        raise ValueError(f"message too large: {n} bytes")
    return unpack(_recv_exact(sock, n))


def request(host, port, timeout, **arrays):
    """One request/response round trip on a fresh connection."""
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.settimeout(timeout)
        send_msg(s, **arrays)
        return recv_msg(s)
