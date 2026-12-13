#!/usr/bin/env python3
"""
seestar_link.py — own JSON-RPC link to the ZWO SeeStar (port 4700), a drop-in
replacement for the part of seestarpy that seestar_tracker_v3 uses.

Swap only the import:

    from seestarpy import auth, connection as conn, raw        # before
    from seestar_link import auth, connection as conn, raw     # after

Same names, same arguments and the same return values (the firmware's reply
frame as a dict: jsonrpc, Timestamp, method, result, code, id). Only the
standard library is needed, plus `cryptography` for the authentication.

Firmware: tested in emulation against the protocol of fw 7.18 – 9.75 (RSA
challenge-response, plaintext JSON) and 10.03+ (app 3.5.0), which encrypts
every message after verify_client ("rpc1", AES-128-GCM; see RpcSession). The
encryption is switched on only when the firmware asks for it in the
verify_client reply, so older firmware stays plaintext. It lives in
_Connection._encode / _Connection._decode, the only two places a message is
turned into bytes and back. After connecting, _Connection.encrypted tells
which mode the link is in.

Differences from seestarpy (all on purpose):
  * A reader thread per connection. Replies are matched by id, so a command
    never waits behind another one, and firmware events reach the handlers at
    once (seestarpy only reads them while a command is waiting for its reply).
  * Ids increase per connection (seestarpy always sends id 1).
  * Keepalive: a connection idle for KEEPALIVE_INTERVAL s sends test_connection,
    so the firmware does not drop it after ~15 s (a long countdown no longer
    costs a reconnect + handshake on the first tracking command). Set
    connection.KEEPALIVE_INTERVAL = None to turn it off.
  * No discovery sweep at import: connection.AVAILABLE_IPS runs the UDP
    discovery (port 4720, scan_iscope, as the app does) the first time it is
    read.
  * VERBOSE_LEVEL defaults to 0.
  * Each reply frame is also kept, with its send/receive times, in
    _Connection.last_timing = (t_send, t_recv) — for diagnostics; the frame
    itself is returned unchanged.
"""

import atexit
import base64
import itertools
import json
import os
import socket
import sys
import threading
import time
import types
from datetime import datetime
from pathlib import Path

__all__ = ["auth", "connection", "raw"]

_ASCII = str.maketrans({"✓": "+", "✗": "x", "→": "->"})


def _print(msg):
    try:
        print(msg)
    except UnicodeEncodeError:
        print(msg.translate(_ASCII).encode("ascii", "replace").decode())


# ======================================================================
# auth
# ======================================================================

auth = types.ModuleType("seestar_link.auth", "Firmware 7.18+ RSA challenge-response.")


class AuthenticationError(Exception):
    """The SeeStar rejected the signature (wrong key for this firmware)."""


def _discover_key_path():
    env = os.environ.get("SEESTAR_KEY_PATH")
    if env and Path(env).is_file():
        return env
    for p in (Path.cwd() / "seestar.pem", Path.home() / ".seestarpy" / "seestar.pem"):
        if p.is_file():
            return str(p)
    return None


_key_cache = {}


def _load_key(key_path):
    key = _key_cache.get(key_path)
    if key is None:
        from cryptography.hazmat.primitives import serialization
        with open(key_path, "rb") as f:
            key = serialization.load_pem_private_key(f.read(), password=None)
        _key_cache[key_path] = key
    return key


def set_key_path(path):
    """Use this PEM key for the handshake. Raises FileNotFoundError."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"Key file not found: {p}")
    auth.KEY_PATH = str(p)


def sign_challenge(key_path, challenge):
    """RSA-SHA1 PKCS#1 v1.5 signature of the challenge, base64."""
    try:
        from cryptography.hazmat.primitives import hashes
        from cryptography.hazmat.primitives.asymmetric import padding
    except ImportError as exc:
        raise ImportError("authentication needs the 'cryptography' package "
                          "(pip install cryptography)") from exc
    sig = _load_key(key_path).sign(challenge.encode("utf-8"), padding.PKCS1v15(), hashes.SHA1())
    return base64.b64encode(sig).decode("ascii")


_ID_GET_VERIFY, _ID_VERIFY, _ID_PI_VERIFIED = 1001, 1002, 1003


# ---- firmware 10.03+ whole-message encryption ("rpc1") ----
#
# Adapted from device/rpc_crypto.py of seestar_alp v3.4.0
# (https://github.com/smart-underworld/seestar_alp, GPLv3, commit 3755dc9).
#
# The verify_client reply carries result.key_envelope with "msg_fmt": "rpc1":
# a 48-byte session secret, RSA-OAEP(SHA-256) wrapped to the same key used for
# signing, with the challenge bound into the OAEP label. From then on every
# message, both ways, is one line "rpc1:<base64>" holding
#     secret[:16] | counter (u64 BE) | nonce (12) | AES-128-GCM ciphertext | tag (16)
# A plaintext command makes the firmware close the socket. Firmware 9.75 also
# sends an envelope, but without msg_fmt, and stays plaintext.

RPC_PREFIX = "rpc1:"
_PLAINTEXT_METHODS = frozenset({"get_verify_str", "verify_client"})
_ENVELOPE_LABEL = b"seestar-rpc-envelope-v1:"
_KDF_INFO = b"seestar-rpc-v1/json/"
_CLIENT_TO_SERVER = (b"c2s", b"\x00")
_SERVER_TO_CLIENT = (b"s2c", b"\x01")
_HEADER_LEN = 36                 # session id (16) + counter (8) + nonce (12)
_TAG_LEN = 16
_AAD_CONTEXT = b"\x00\x04json" + b"\x00\x00" * 3


class RpcCryptoError(ValueError):
    """An envelope or an rpc1 line could not be decrypted (a ValueError, so the
    readers skip such a line as they skip any unreadable one)."""


def wants_message_crypto(result):
    """True if a verify_client result asks for whole-message encryption."""
    envelope = result.get("key_envelope") if isinstance(result, dict) else None
    return isinstance(envelope, dict) and envelope.get("msg_fmt") == "rpc1"


class RpcSession:
    """Session keys and send counter of one connection.

    encrypt() is not thread-safe: the caller keeps it and the socket write in
    one lock, because the firmware rejects a counter that arrives out of order
    (_Connection does both under _wlock)."""

    def __init__(self, secret):
        if len(secret) != 48:
            raise RpcCryptoError(f"session secret is {len(secret)} bytes, expected 48")
        self._session_id = secret[:16]
        self._send = self._derive(secret, _CLIENT_TO_SERVER)
        self._recv = self._derive(secret, _SERVER_TO_CLIENT)
        self._send_counter = 0

    @staticmethod
    def _derive(secret, direction):
        from cryptography.hazmat.primitives import hashes
        from cryptography.hazmat.primitives.ciphers.aead import AESGCM
        from cryptography.hazmat.primitives.kdf.hkdf import HKDF
        label, aad_byte = direction
        okm = HKDF(algorithm=hashes.SHA256(), length=20, salt=secret[:16],
                   info=_KDF_INFO + label).derive(secret[16:])
        return AESGCM(okm[:16]), okm[16:], aad_byte

    @classmethod
    def from_envelope(cls, key_path, challenge, envelope):
        """Unwrap result.key_envelope with the signing key; bound to the challenge."""
        import binascii
        from cryptography.hazmat.primitives import hashes
        from cryptography.hazmat.primitives.asymmetric import padding
        try:
            secret = _load_key(key_path).decrypt(
                base64.b64decode(envelope["data"], validate=True),
                padding.OAEP(mgf=padding.MGF1(hashes.SHA256()), algorithm=hashes.SHA256(),
                             label=_ENVELOPE_LABEL + challenge.encode("utf-8")))
        except (KeyError, TypeError, ValueError, binascii.Error) as exc:
            raise RpcCryptoError(f"could not unwrap the key envelope: {exc!r}") from exc
        return cls(secret)

    @staticmethod
    def _aad(aad_byte, header):
        return b"seestar-field-v1" + aad_byte + header + _AAD_CONTEXT

    def encrypt(self, message):
        """The rpc1 line (without CRLF) for one JSON message."""
        cipher, nonce_prefix, aad_byte = self._send
        self._send_counter += 1
        counter = self._send_counter.to_bytes(8, "big")
        nonce = nonce_prefix + counter
        header = self._session_id + counter + nonce
        sealed = cipher.encrypt(nonce, message.encode("utf-8"), self._aad(aad_byte, header))
        return RPC_PREFIX + base64.b64encode(header + sealed).decode("ascii")

    def decrypt(self, line):
        """The JSON text inside one rpc1 line from the SeeStar."""
        import binascii
        from cryptography.exceptions import InvalidTag
        cipher, nonce_prefix, aad_byte = self._recv
        if not line.startswith(RPC_PREFIX):
            raise RpcCryptoError("not an rpc1 message")
        try:
            frame = base64.b64decode(line[len(RPC_PREFIX):], validate=True)
        except (ValueError, binascii.Error) as exc:
            raise RpcCryptoError(f"bad base64: {exc}") from exc
        if len(frame) < _HEADER_LEN + _TAG_LEN or frame[:16] != self._session_id:
            raise RpcCryptoError("message is not for this session")
        header = frame[:_HEADER_LEN]
        counter, nonce = header[16:24], header[24:]
        if nonce != nonce_prefix + counter:
            raise RpcCryptoError("unexpected nonce")
        try:
            return cipher.decrypt(nonce, frame[_HEADER_LEN:],
                                  self._aad(aad_byte, header)).decode("utf-8")
        except (InvalidTag, UnicodeDecodeError) as exc:
            raise RpcCryptoError(f"could not decrypt the message: {exc!r}") from exc


def _handshake(send_recv, key_path, set_session=None):
    """The 3 steps used by the app and by seestarpy. send_recv(msg) -> reply frame.

    On firmware 10.03+ the verify_client reply holds the session key:
    set_session(RpcSession) switches send_recv to rpc1 before step 3, which the
    firmware already expects encrypted."""
    resp = send_recv({"id": _ID_GET_VERIFY, "method": "get_verify_str", "params": "verify"})
    if resp.get("code") == 103:                       # method unknown: firmware before 7.18
        return True
    result = resp.get("result")
    challenge = result.get("str") if isinstance(result, dict) else result
    if not isinstance(challenge, str) or not challenge:
        return True
    resp = send_recv({"id": _ID_VERIFY, "method": "verify_client",
                      "params": {"sign": sign_challenge(key_path, challenge), "data": challenge}})
    if resp.get("code") != 0:
        raise AuthenticationError(
            f"SeeStar rejected verify_client (code={resp.get('code')}): the key does not match "
            "this firmware.")
    if wants_message_crypto(resp.get("result")):
        if set_session is None:
            raise AuthenticationError("This firmware (10.03+) requires encrypted commands (rpc1).")
        try:
            set_session(RpcSession.from_envelope(key_path, challenge,
                                                 resp["result"]["key_envelope"]))
        except (OSError, RpcCryptoError) as exc:
            raise AuthenticationError(
                f"This firmware (10.03+) requires encrypted commands (rpc1), but the session "
                f"key could not be unwrapped: {exc}. Check that {key_path} is the key for "
                f"this firmware.") from exc
    resp = send_recv({"id": _ID_PI_VERIFIED, "method": "pi_is_verified", "params": "verify"})
    if resp.get("code") != 0:
        _print(f"[auth] warning: pi_is_verified returned code={resp.get('code')}; proceeding")
    return True


auth.AuthenticationError = AuthenticationError
auth.KEY_PATH = _discover_key_path()
auth.set_key_path = set_key_path
auth.sign_challenge = sign_challenge
auth.RpcSession = RpcSession
auth.RpcCryptoError = RpcCryptoError


# ======================================================================
# connection
# ======================================================================

DEFAULT_PORT = 4700
DISCOVERY_PORT = 4720
READ_TIMEOUT = 10.0             # s to wait for a reply (as seestarpy)
CONNECT_TIMEOUT = 5.0


class _Connection:
    """One persistent, authenticated JSON-RPC connection to a SeeStar.

    send() may be called from several threads at once: writes are serialised,
    replies are matched by id. If the socket drops, send() reconnects,
    re-authenticates and retries once (as seestarpy).

    On firmware 10.03+ each socket has its own RpcSession (self._rpc), made by
    the handshake and dropped with the socket; a reconnect gets a new one."""

    _READ_TIMEOUT = READ_TIMEOUT

    def __init__(self, ip, port=DEFAULT_PORT):
        self.ip, self.port = ip, port
        self._sock = None
        self._rpc = None                 # RpcSession of self._sock (fw 10.03+), else None
        self._gen = 0                  # socket generation: a reader only touches its own
        self._life = threading.Lock()    # connect / close
        self._wlock = threading.Lock()   # writes
        self._plock = threading.Lock()   # pending + handlers
        self._pending = {}               # id -> [threading.Event, reply]
        self._handlers = []
        self._ids = itertools.count(10000)
        self._last_tx = 0.0              # last message SENT (the firmware's idle clock)
        self._ka_thread = None
        self._ka_stop = threading.Event()
        self.last_timing = (None, None)

    # ---- encoding (rpc1 on firmware 10.03+) ----
    @property
    def encrypted(self):
        """True while connected with rpc1 encryption (firmware 10.03+)."""
        return self._rpc is not None

    @staticmethod
    def _encode(msg: dict, rpc=None) -> bytes:
        """With an RpcSession this advances its send counter: call it in the same
        lock as the socket write, so messages reach the firmware in counter order."""
        text = json.dumps(msg)
        if rpc is not None and msg.get("method") not in _PLAINTEXT_METHODS:
            text = rpc.encrypt(text)
        return (text + "\r\n").encode("utf-8")

    @staticmethod
    def _decode(line: str, rpc=None):
        """Raises ValueError (RpcCryptoError included) for a line to skip."""
        if line.startswith(RPC_PREFIX):
            if rpc is None:
                raise RpcCryptoError("rpc1 line without a session key")
            line = rpc.decrypt(line)
        return json.loads(line)           # the firmware still sends a few lines in plaintext

    # ---- events ----
    def add_event_handler(self, fn):
        """fn(frame) is called (from the reader thread) for every frame that is not a reply."""
        with self._plock:
            self._handlers.append(fn)
        return fn

    def remove_event_handler(self, fn):
        with self._plock:
            if fn in self._handlers:
                self._handlers.remove(fn)

    def _dispatch(self, frame):
        with self._plock:
            handlers = list(self._handlers)
        for fn in handlers:
            try:
                fn(frame)
            except Exception:  # noqa: BLE001  a broken handler must not stop the reader
                pass

    # ---- lifecycle ----
    def _connect(self):
        s = socket.create_connection((self.ip, self.port), timeout=CONNECT_TIMEOUT)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(15.0)
        buf = [b""]
        rpc = [None]                             # set by the handshake on fw 10.03+

        def set_session(session):
            rpc[0] = session

        def send_recv(msg):                      # synchronous, only during the handshake
            want = msg.get("id")
            s.sendall(self._encode(msg, rpc[0]))
            while True:
                while b"\r\n" not in buf[0]:
                    chunk = s.recv(65536)
                    if not chunk:
                        raise ConnectionError("SeeStar closed the connection during the handshake")
                    buf[0] += chunk
                line, buf[0] = buf[0].split(b"\r\n", 1)
                if not line.strip():
                    continue
                try:
                    frame = self._decode(line.decode("utf-8", "replace"), rpc[0])
                except ValueError:
                    continue
                if isinstance(frame, dict) and frame.get("id") == want:
                    return frame
                if isinstance(frame, dict):
                    self._dispatch(frame)

        try:
            if auth.KEY_PATH is not None:
                _handshake(send_recv, auth.KEY_PATH, set_session)
        except BaseException:
            s.close()
            raise
        s.settimeout(None)                       # the reader blocks; replies have their own timeout
        self._gen += 1
        self._sock, self._rpc = s, rpc[0]
        self._last_tx = time.time()
        if connection.VERBOSE_LEVEL >= 1:
            _print(f"[auth] {self.ip}: authenticated"
                   + (" — rpc1 encryption on (firmware 10.03+)" if rpc[0] else ""))
        # buf[0] may already hold frames that came after pi_is_verified (encrypted on 10.03)
        threading.Thread(target=self._reader, args=(s, self._gen, buf[0], rpc[0]), daemon=True,
                         name=f"seestar-reader-{self.ip}").start()
        self._start_keepalive()

    def _reader(self, s, gen, buf, rpc=None):
        try:
            while True:
                while b"\r\n" not in buf:
                    chunk = s.recv(65536)
                    if not chunk:
                        raise ConnectionError("closed by the SeeStar")
                    buf += chunk
                line, buf = buf.split(b"\r\n", 1)
                t_recv = time.time()
                if not line.strip():
                    continue
                try:
                    frame = self._decode(line.decode("utf-8", "replace"), rpc)
                except ValueError as exc:
                    if isinstance(exc, RpcCryptoError) and connection.VERBOSE_LEVEL >= 2:
                        _print(f"  (dropping an unreadable rpc1 line: {exc})")
                    continue
                if not isinstance(frame, dict):
                    continue
                slot = None
                if "id" in frame:
                    with self._plock:
                        slot = self._pending.get(frame["id"])
                if slot is not None:
                    slot[1], slot[2] = frame, t_recv
                    slot[0].set()
                else:
                    self._dispatch(frame)
                    if connection.VERBOSE_LEVEL >= 2:
                        _print(f"  (event: {frame.get('Event') or frame.get('method')})")
        except (OSError, ConnectionError, ValueError):
            pass
        finally:
            with self._life:
                if self._gen == gen and self._sock is s:
                    self._close_locked()

    def _close_locked(self):
        if self._sock is not None:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        self._rpc = None                          # the session key belongs to that socket
        with self._plock:                         # wake every waiter: its reply will not come
            for slot in self._pending.values():
                slot[0].set()

    def close(self):
        self._ka_stop.set()
        self._ka_thread = None
        with self._life:
            self._close_locked()

    # ---- keepalive ----
    def _start_keepalive(self):
        if self._ka_thread is not None or not connection.KEEPALIVE_INTERVAL:
            return
        self._ka_stop.clear()
        self._ka_thread = threading.Thread(target=self._ka_loop, daemon=True,
                                           name=f"seestar-keepalive-{self.ip}")
        self._ka_thread.start()

    def _ka_loop(self):
        while not self._ka_stop.wait(1.0):
            iv = connection.KEEPALIVE_INTERVAL
            if not iv or self._sock is None:
                continue
            if time.time() - self._last_tx >= iv:
                try:
                    self.send({"method": "test_connection"}, quiet=True, _retry=False)
                except Exception:  # noqa: BLE001
                    pass

    # ---- request / reply ----
    def _send_once(self, cmd, timeout):
        with self._life:
            if self._sock is None:
                self._connect()
            s, rpc = self._sock, self._rpc
        cid = next(self._ids)
        cmd = dict(cmd, id=cid)
        slot = [threading.Event(), None, None]
        with self._plock:
            self._pending[cid] = slot
        try:
            with self._wlock:                     # encrypt + write together: counter order
                data = self._encode(cmd, rpc)
                t_send = time.time()
                s.sendall(data)
            self._last_tx = t_send
            if not slot[0].wait(timeout):
                raise TimeoutError(f"no reply to {cmd.get('method')} within {timeout:g} s")
            if slot[1] is None:
                raise ConnectionError("connection lost while waiting for the reply")
            self.last_timing = (t_send, slot[2])
            return slot[1]
        finally:
            with self._plock:
                self._pending.pop(cid, None)

    def send(self, params, quiet=False, timeout=None, _retry=True):
        """Sends {"method": ..., "params": ...} and returns the reply frame (dict)."""
        cmd = {"verify": True}
        cmd.update(params)
        verbose = 0 if quiet else connection.VERBOSE_LEVEL
        if verbose >= 1:
            _print(f"\nSending: {json.dumps(cmd)}")
        timeout = self._READ_TIMEOUT if timeout is None else timeout
        last = None
        for attempt in ((1, 2) if _retry else (1,)):
            try:
                reply = self._send_once(cmd, timeout)
                if verbose >= 1:
                    _print(f"\nRecieved: {json.dumps(reply)}")
                return reply
            except auth.AuthenticationError:
                raise
            except (OSError, ConnectionError) as exc:       # TimeoutError is an OSError
                last = exc
                with self._life:
                    self._close_locked()
                if verbose >= 1 and attempt == 1:
                    _print(f"  (connection to {self.ip} dropped: {exc} — reconnecting)")
        raise ConnectionError(f"send_command to {self.ip} failed after reconnect: {last}")


_connections = {}
_connections_lock = threading.Lock()


def _get_connection(ip=None):
    ip = ip or connection.DEFAULT_IP
    with _connections_lock:
        c = _connections.get(ip)
        if c is None:
            c = _connections[ip] = _Connection(ip)
        return c


def close_connections():
    with _connections_lock:
        conns = list(_connections.values())
        _connections.clear()
    for c in conns:
        c.close()


atexit.register(close_connections)


def send_command(params, ip=None):
    return _get_connection(ip).send(params)


def _local_broadcasts():
    ips = set()
    try:
        for *_, sa in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(sa[0])
    except socket.gaierror:
        pass
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 80))
        ips.add(probe.getsockname()[0])
    except OSError:
        pass
    finally:
        probe.close()
    out = [".".join(ip.split(".")[:3]) + ".255" for ip in sorted(ips) if not ip.startswith("127.")]
    return list(dict.fromkeys(out)) + ["255.255.255.255"]


def discover(timeout=2.0, port=None, update=True, quiet=False, targets=None):
    """UDP scan_iscope sweep (what the app does). Returns {serial: ip}."""
    port = port or DISCOVERY_PORT
    probe = json.dumps({"id": 1, "method": "scan_iscope", "params": ""}).encode() + b"\n\n"
    targets = targets or _local_broadcasts()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.settimeout(0.15)
    found = {}
    try:
        deadline, next_probe = time.monotonic() + timeout, 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_probe:
                for t in targets:
                    try:
                        sock.sendto(probe, (t, port))
                    except OSError:
                        pass
                next_probe = time.monotonic() + 0.5
            try:
                data, addr = sock.recvfrom(4096)
            except (socket.timeout, OSError):
                continue
            try:
                res = (json.loads(data.decode("utf-8", "replace")) or {}).get("result") or {}
            except (ValueError, AttributeError):
                continue
            sn = res.get("sn")
            if not sn:
                continue
            model = res.get("product_model") or res.get("model") or ""
            m = model.replace("Seestar", "").replace(" ", "").lower()
            found[sn] = {"sn": sn, "ip": addr[0], "model": model,
                         "dev_id": f"{m}_{sn}" if m else sn}
    finally:
        sock.close()
    if update:
        connection.AVAILABLE_IPS._done = True
        connection.DISCOVERED.update(found)
        for r in found.values():
            dict.__setitem__(connection.AVAILABLE_IPS, r["dev_id"], r["ip"])
    if not quiet:
        for r in found.values():
            _print(f"✓ Found {r['model'] or 'SeeStar'} at {r['ip']} ({r['dev_id']})")
        if not found:
            _print(f"✗ No SeeStar answered the UDP discovery (port {port})")
    return {sn: r["ip"] for sn, r in found.items()}


class _LazyIPs(dict):
    """{device name: ip}. The UDP discovery runs the first time it is read."""

    def __init__(self):
        super().__init__()
        self._done = False
        self._lock = threading.Lock()

    def _ensure(self):
        if not self._done:
            with self._lock:
                if not self._done:
                    self._done = True
                    try:
                        discover(quiet=True)
                    except OSError:
                        pass

    def rediscover(self):
        self._done = False
        self._ensure()

    def __bool__(self):
        self._ensure()
        return dict.__len__(self) > 0


def _lazy(name):
    base = getattr(dict, name)

    def f(self, *a, **k):
        self._ensure()
        return base(self, *a, **k)
    f.__name__ = name
    return f


for _name in ("__len__", "__iter__", "__contains__", "__getitem__", "keys", "values", "items", "get"):
    setattr(_LazyIPs, _name, _lazy(_name))
del _name


connection = types.ModuleType("seestar_link.connection", "JSON-RPC connections and discovery.")
connection.VERBOSE_LEVEL = 0
connection.DEFAULT_PORT = DEFAULT_PORT
connection.DISCOVERY_PORT = DISCOVERY_PORT
connection.DEFAULT_IP = "10.0.0.1"
connection.KEEPALIVE_INTERVAL = 5.0
connection.DISCOVERED = {}
connection.AVAILABLE_IPS = _LazyIPs()
connection._Connection = _Connection
connection._get_connection = _get_connection
connection.close_connections = close_connections
connection.send_command = send_command
connection.discover = discover


# ======================================================================
# raw — same signatures and payloads as seestarpy.raw
# ======================================================================

raw = types.ModuleType("seestar_link.raw", "JSON-RPC methods (same as seestarpy.raw).")


def _cmd(method, params=None, ips=None):
    msg = {"method": method}
    if params is not None:
        msg["params"] = params
    if ips is not None and not isinstance(ips, str):
        raise ValueError("seestar_link supports one SeeStar per call: ips= must be an address string")
    return _get_connection(ips or connection.DEFAULT_IP).send(msg)


def _local_tz_name():
    try:
        from tzlocal import get_localzone_name
        return get_localzone_name()
    except Exception:  # noqa: BLE001
        pass
    tz = os.environ.get("TZ")
    if tz and "/" in tz:
        return tz.lstrip(":")
    try:
        return Path("/etc/timezone").read_text().strip()
    except OSError:
        pass
    try:
        link = os.path.realpath("/etc/localtime")
        if "zoneinfo/" in link:
            return link.split("zoneinfo/", 1)[1]
    except OSError:
        pass
    return "UTC"


def _def(name, fn):
    fn.__name__ = name
    setattr(raw, name, fn)


# mount
_def("scope_speed_move", lambda angle, speed, dur_sec, ips=None:
     _cmd("scope_speed_move", {"speed": speed, "angle": angle, "dur_sec": dur_sec}, ips))
_def("scope_get_horiz_coord", lambda ips=None: _cmd("scope_get_horiz_coord", None, ips))
_def("scope_get_equ_coord", lambda ips=None: _cmd("scope_get_equ_coord", None, ips))
_def("scope_get_track_state", lambda ips=None: _cmd("scope_get_track_state", None, ips))
_def("scope_set_track_state", lambda flag, ips=None: _cmd("scope_set_track_state", flag, ips))
_def("scope_move_to_horizon", lambda ips=None: _cmd("scope_move_to_horizon", None, ips))
_def("scope_park", lambda set_eq_mode=False, ips=None:
     _cmd("scope_park", {"equ_mode": set_eq_mode}, ips))
_def("scope_goto", lambda ra, dec, ips=None: _cmd("scope_goto", [ra, dec], ips))
_def("scope_sync", lambda in_ra, in_dec, ips=None: _cmd("scope_sync", [in_ra, in_dec], ips))
# device
_def("get_device_state", lambda keys=None, ips=None:
     _cmd("get_device_state", {"keys": keys if keys is not None else []}, ips))
_def("test_connection", lambda ips=None: _cmd("test_connection", None, ips))
_def("pi_get_time", lambda ips=None: _cmd("pi_get_time", None, ips))
_def("pi_is_verified", lambda ips=None: _cmd("pi_is_verified", None, ips))
_def("pi_reboot", lambda ips=None: _cmd("pi_reboot", None, ips))
_def("get_user_location", lambda ips=None: _cmd("get_user_location", None, ips))
_def("set_user_location", lambda lat, lon, ips=None:
     _cmd("set_user_location", {"lat": lat, "lon": lon, "force": True}, ips))
_def("pi_output_set2", lambda is_dew_on=False, dew_heater_power=0, ips=None:
     _cmd("pi_output_set2", {"heater": {"state": is_dew_on, "value": dew_heater_power}}, ips))
_def("play_sound", lambda sound_id, ips=None: _cmd("play_sound", {"num": sound_id}, ips))
_def("get_disk_volume", lambda ips=None: _cmd("get_disk_volume", None, ips))


def _pi_set_time(time_zone=None, ips=None):
    now = datetime.now()
    print(now)                                    # as seestarpy (the tracker hides it)
    return _cmd("pi_set_time", [{"year": now.year, "mon": now.month, "day": now.day,
                                 "hour": now.hour, "min": now.minute, "sec": now.second,
                                 "time_zone": time_zone or _local_tz_name()}], ips)


def _pi_shutdown(force=False, ips=None):
    if not force:
        return "Are you sure you want to shutdown? Then use force=True"
    return _cmd("pi_shutdown", None, ips)


_def("pi_set_time", _pi_set_time)
_def("pi_shutdown", _pi_shutdown)
# settings and camera
_def("set_setting", lambda ips=None, **kwargs: _cmd("set_setting", kwargs, ips))
_def("get_setting", lambda ips=None: _cmd("get_setting", None, ips))
_def("get_camera_state", lambda ips=None: _cmd("get_camera_state", None, ips))
_def("get_view_state", lambda ips=None: _cmd("get_view_state", None, ips))


def _iscope_start_view(ra=None, dec=None, target_name="Unknown", lp_filter=False, mode="star",
                       mosaic=None, ips=None):
    p = {"mode": mode, "target_ra_dec": [ra, dec], "target_name": target_name, "lp_filter": lp_filter}
    if isinstance(mosaic, dict):
        p["mosaic"] = mosaic
    return _cmd("iscope_start_view", p, ips)


_def("iscope_start_view", _iscope_start_view)
_def("iscope_stop_view", lambda stage=None, ips=None: _cmd("iscope_stop_view", {"stage": stage}, ips))
_def("iscope_start_stack", lambda restart=False, ips=None:
     _cmd("iscope_start_stack", {"restart": restart}, ips))
_def("start_solve", lambda ips=None: _cmd("start_solve", None, ips))
_def("get_solve_result", lambda ips=None: _cmd("get_solve_result", None, ips))
_def("get_last_solve_result", lambda ips=None: _cmd("get_last_solve_result", None, ips))
# filter wheel and focuser
_def("get_wheel_position", lambda ips=None: _cmd("get_wheel_position", None, ips))
_def("set_wheel_position", lambda pos, ips=None: _cmd("set_wheel_position", [pos], ips))
_def("get_focuser_position", lambda ips=None: _cmd("get_focuser_position", None, ips))
_def("move_focuser", lambda pos, retry=True, ips=None:
     _cmd("move_focuser", {"step": pos, "ret_step": retry}, ips))
_def("start_auto_focuse", lambda ips=None: _cmd("start_auto_focuse", None, ips))
_def("stop_auto_focuse", lambda ips=None: _cmd("stop_auto_focuse", None, ips))


def _call(method, params=None, ips=None):
    """Any other JSON-RPC method: raw.call("get_stack_info") or raw.call("x", {...})."""
    return _cmd(method, params, ips)


_def("call", _call)


def _raw_getattr(name):
    if name.startswith("__"):
        raise AttributeError(name)
    raise AttributeError(
        f"seestar_link.raw has no '{name}'. Add it next to the others (copy the payload from "
        f"seestarpy.raw.{name}), or use raw.call('{name}', params).")


raw.__getattr__ = _raw_getattr


if __name__ == "__main__":                        # quick check: python seestar_link.py [ip] [pem]
    ip = sys.argv[1] if len(sys.argv) > 1 else None
    if len(sys.argv) > 2:
        set_key_path(sys.argv[2])
    if not ip:
        found = list(connection.AVAILABLE_IPS.values())
        if not found:
            sys.exit("No SeeStar found; give the address: python seestar_link.py <ip> [pem]")
        ip = found[0]
    connection.DEFAULT_IP = ip
    t = time.time()
    r = raw.get_device_state(keys=["device", "mount"])
    dev = (r.get("result") or {}).get("device") or {}
    print(f"{ip}: {dev.get('product_model')} fw {dev.get('firmware_ver_string')} "
          f"({(time.time() - t) * 1000:.0f} ms incl. handshake)"
          f"{' — rpc1 encrypted' if _get_connection(ip).encrypted else ' — plaintext'}")
    for _ in range(5):
        t = time.time()
        r = raw.scope_get_horiz_coord()
        print(f"  horiz {r.get('result')}  {(time.time() - t) * 1000:.0f} ms")
