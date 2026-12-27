"""A tiny WebSocket client using only the Python standard library.

Why not a library: the robot has no guaranteed WebSocket package, and we don't want
to install anything on it before the race. We need very little: connect, send, receive.
"""
import base64
import hashlib
import os
import select
import socket
import ssl
import struct
import time
from urllib.parse import urlsplit

TEXT, BINARY, CLOSE, PING, PONG = 0x1, 0x2, 0x8, 0x9, 0xA
MAX_INCOMING = 4096  # the relay only sends short acknowledgements


class WsError(Exception):
    pass


def is_local(host: str) -> bool:
    return host in ('127.0.0.1', 'localhost', '::1')


class WsClient:
    def __init__(self, url: str, token: str, timeout: float = 3.0) -> None:
        parts = urlsplit(url)
        if parts.scheme not in ('ws', 'wss') or not parts.hostname:
            raise ValueError('relay address must look like ws://host:port/robot or wss://host/robot')
        port = parts.port or (443 if parts.scheme == 'wss' else 80)
        # Every socket operation gives up after `timeout`, so a dead network cannot hang us.
        self.sock = socket.create_connection((parts.hostname, port), timeout=timeout)
        self.buffer = b''
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if parts.scheme == 'wss':
                context = ssl.create_default_context()  # checks the server's certificate
                self.sock = context.wrap_socket(self.sock, server_hostname=parts.hostname)
            self._handshake(parts.netloc, parts.path or '/', token)
        except BaseException:
            self.sock.close()
            raise

    def _handshake(self, host: str, path: str, token: str) -> None:
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((
            f'GET {path} HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
            f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n'
            f'Authorization: Bearer {token}\r\n\r\n').encode())
        while b'\r\n\r\n' not in self.buffer:
            if len(self.buffer) > 16384:
                raise WsError('relay answer too long')
            self._read_more()
        head, self.buffer = self.buffer.split(b'\r\n\r\n', 1)
        lines = head.decode('latin-1').split('\r\n')
        if ' 101 ' not in lines[0] + ' ':
            raise WsError(f'relay refused the connection: {lines[0][:80]}')
        headers = {k.strip().lower(): v.strip() for k, _, v in (line.partition(':') for line in lines[1:])}
        expected = base64.b64encode(hashlib.sha1(
            (key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
        if headers.get('sec-websocket-accept') != expected:
            raise WsError('the server is not a WebSocket relay')

    def _read_more(self) -> None:
        chunk = self.sock.recv(4096)
        if not chunk:
            raise WsError('relay closed the connection')
        self.buffer += chunk

    def _take(self, count: int) -> bytes:
        while len(self.buffer) < count:
            self._read_more()
        data, self.buffer = self.buffer[:count], self.buffer[count:]
        return data

    def send(self, opcode: int, payload: bytes) -> None:
        size = len(payload)
        if size < 126:
            head = struct.pack('!BB', 0x80 | opcode, 0x80 | size)
        elif size < 65536:
            head = struct.pack('!BBH', 0x80 | opcode, 0x80 | 126, size)
        else:
            head = struct.pack('!BBQ', 0x80 | opcode, 0x80 | 127, size)
        # The standard requires clients to XOR the data with a random 4-byte mask.
        mask = os.urandom(4)
        repeated = (mask * (size // 4 + 1))[:size]
        masked = (int.from_bytes(payload, 'big') ^ int.from_bytes(repeated, 'big')).to_bytes(size, 'big')
        self.sock.sendall(head + mask + masked)

    def receive_text(self) -> str:
        """Wait for the next text message; answers pings on the way."""
        while True:
            first, second = self._take(2)
            size = second & 0x7F
            if size == 126:
                size = struct.unpack('!H', self._take(2))[0]
            elif size == 127:
                size = struct.unpack('!Q', self._take(8))[0]
            if size > MAX_INCOMING:
                raise WsError('relay message too long')
            data = self._take(size)
            opcode = first & 0x0F
            if opcode == TEXT:
                return data.decode('utf-8', 'replace')
            if opcode == PING:
                self.send(PONG, data)
            elif opcode == CLOSE:
                raise WsError('relay closed the connection')

    def poll_text(self, timeout: float) -> str | None:
        """Like receive_text, but gives up after `timeout`. Half a message stays in the buffer for the next call."""
        end = time.monotonic() + timeout
        while True:
            frame = self._whole_frame()
            if frame is None:
                left = max(0.0, end - time.monotonic())
                waiting = getattr(self.sock, 'pending', lambda: 0)()     # already decrypted, select cannot see it
                if not waiting and not select.select([self.sock], [], [], left)[0]:
                    return None
                try:
                    self._read_more()
                except TimeoutError:
                    return None
                continue
            opcode, data = frame
            if opcode == TEXT:
                return data.decode('utf-8', 'replace')
            if opcode == PING:
                self.send(PONG, data)
            elif opcode == CLOSE:
                raise WsError('relay closed the connection')

    def _whole_frame(self):
        """(opcode, data) if a complete message has arrived, otherwise None and the buffer is unchanged."""
        if len(self.buffer) < 2:
            return None
        size, start = self.buffer[1] & 0x7F, 2
        if size >= 126:
            start = 4 if size == 126 else 10
            if len(self.buffer) < start:
                return None
            size = int.from_bytes(self.buffer[2:start], 'big')
        if size > MAX_INCOMING:
            raise WsError('relay message too long')
        if len(self.buffer) < start + size:
            return None
        opcode, data = self.buffer[0] & 0x0F, self.buffer[start:start + size]
        self.buffer = self.buffer[start + size:]
        return opcode, data

    def close(self) -> None:
        try:
            self.send(CLOSE, b'')
        except OSError:
            pass
        self.sock.close()
