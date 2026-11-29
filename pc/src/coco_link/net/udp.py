"""スレッド型 UDP エンドポイント（Qt 非依存）.

受信は専用スレッドで行い、受信ごとにコールバック `on_message(envelope, addr)` を呼ぶ。
コールバックは受信スレッドから呼ばれるので、共有データの更新はロックで保護すること。
"""

from __future__ import annotations

import contextlib
import logging
import socket
import sys
import threading
import time
from collections.abc import Callable

from ..protocol import Envelope, Message, ProtocolError, Sender, decode

log = logging.getLogger(__name__)

Address = tuple[str, int]
MessageHandler = Callable[[Envelope, Address], None]


class UdpEndpoint:
    """1つの UDP ソケット（送受信兼用）."""

    def __init__(self, src: str, bind_host: str = "0.0.0.0", bind_port: int = 0,
                 on_message: MessageHandler | None = None, name: str = "udp", auth_key: str = ""):
        """auth_key を与えると送信に認証タグを付け、受信はタグが正しいものだけ受ける (docs/protocol.md §3.1)."""
        self.key = auth_key.encode("utf-8") if auth_key else None
        self.sender = Sender(src, self.key)
        self._last_seq: dict[str, tuple[int, float]] = {}    # 認証時の再送攻撃対策: 送信者ごとの最後の seq
        self.on_message = on_message
        self.name = name
        self.rx_count = 0
        self.rx_errors = 0
        self.tx_count = 0
        self.tx_errors = 0
        self._count_lock = threading.Lock()
        self._warned_types: set[str] = set()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        if sys.platform == "win32":
            # Windows では送信先ポートが閉じていると recvfrom が WSAECONNRESET を投げ続ける。無効化する。
            with contextlib.suppress(AttributeError, OSError):
                self._sock.ioctl(socket.SIO_UDP_CONNRESET, False)  # type: ignore[attr-defined]
        self._sock.bind((bind_host, bind_port))
        self._sock.settimeout(0.2)
        self._thread: threading.Thread | None = None
        self._running = False

    @property
    def port(self) -> int:
        return self._sock.getsockname()[1]

    def start(self) -> UdpEndpoint:
        if self._thread is None:
            self._running = True
            self._thread = threading.Thread(target=self._loop, name=f"{self.name}-rx", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._sock.close()

    def send(self, msg: Message, addr: Address, t_ms: int | None = None) -> bool:
        """t_ms を省略すると送信時刻を入れる."""
        try:
            self._sock.sendto(self.sender.encode(msg, t_ms), addr)
        except ProtocolError as e:      # 大きすぎる等: 送る側のバグなので一度は warning で知らせる
            with self._count_lock:
                self.tx_errors += 1
                first = msg.TYPE not in self._warned_types
                self._warned_types.add(msg.TYPE)
            (log.warning if first else log.debug)("%s: cannot encode %s: %s", self.name, msg.TYPE, e)
            return False
        except OSError as e:
            with self._count_lock:
                self.tx_errors += 1
            log.debug("send to %s failed: %s", addr, e)
            return False
        with self._count_lock:
            self.tx_count += 1
        return True

    REPLAY_RESET_S = 3.0

    def _fresh(self, env) -> bool:
        """認証時: 同じ送信者から seq が進んでいるか（録って送り直されたパケットを捨てる）.

        送信者が再起動すると seq は 0 に戻るので、3 s 何も来なかった送信者は受け入れ直す。
        """
        now = time.monotonic()
        last = self._last_seq.get(env.src)
        if last is not None and now - last[1] < self.REPLAY_RESET_S:
            d = (env.seq - last[0]) & 0xFFFFFFFF
            if d == 0 or d > 0x7FFFFFFF:
                return False
        self._last_seq[env.src] = (env.seq, now)
        return True

    def _loop(self) -> None:
        while self._running:
            try:
                raw, addr = self._sock.recvfrom(65535)
            except TimeoutError:
                continue
            except ConnectionResetError:  # Windows の ICMP port unreachable
                continue
            except OSError:
                if not self._running:
                    break
                continue
            try:
                env = decode(raw, self.key)
                if self.key and not self._fresh(env):
                    raise ProtocolError(f"replayed or old seq {env.seq} from {env.src}")
            except ProtocolError as e:
                self.rx_errors += 1
                log.debug("drop packet from %s: %s", addr, e)
                continue
            except Exception:   # decode のバグでも受信スレッドは絶対に止めない
                self.rx_errors += 1
                log.exception("unexpected error while decoding a packet from %s", addr)
                continue
            self.rx_count += 1
            if self.on_message is not None:
                try:
                    self.on_message(env, addr)
                except Exception:  # コールバックの例外で受信スレッドを殺さない
                    log.exception("on_message handler failed")
