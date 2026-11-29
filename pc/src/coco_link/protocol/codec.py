"""メッセージ ⇄ バイト列 の変換（JSON）.

エンコード方式を変えたい（MsgPack 等）ときはこのファイルだけを差し替える。
"""

from __future__ import annotations

import dataclasses
import hashlib
import hmac
import json
import math
import re
import threading
import types
import typing
from dataclasses import dataclass
from functools import cache
from typing import Any

from ..common.clock import monotonic_ms
from .messages import MESSAGE_TYPES, PROTOCOL_VERSION, DetectedObject, Message, WorldState

MAX_DATAGRAM = 1400  # byte (docs/protocol.md §1)
MAC_HEX = 16         # 認証タグ "auth": HMAC-SHA256 の先頭 8 byte を 16 桁の 16 進数で (docs/protocol.md §3.1)
_MAC_TAIL = re.compile(rb',"auth":"([0-9a-f]{16})"\}\s*$')   # hello の "mac"（MAC アドレス）とは別物


def sign(body: bytes, key: bytes) -> str:
    """auth を除いた JSON バイト列に対する認証タグ."""
    return hmac.new(key, body, hashlib.sha256).hexdigest()[:MAC_HEX]


class ProtocolError(ValueError):
    """不正なメッセージ."""


@dataclass
class Envelope:
    """受信したメッセージとエンベロープ情報."""

    msg: Message
    src: str
    seq: int
    t_ms: int

    @property
    def robot_id(self) -> int | None:
        """src が "robot:<id>" なら id."""
        if self.src.startswith("robot:"):
            try:
                return int(self.src[6:])
            except ValueError:
                return None
        return None


def _to_jsonable(obj: Any) -> Any:
    if dataclasses.is_dataclass(obj):
        return {f.name: _to_jsonable(getattr(obj, f.name)) for f in dataclasses.fields(obj)}
    if isinstance(obj, list | tuple):
        return [_to_jsonable(v) for v in obj]
    if isinstance(obj, dict):
        return {str(k): _to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, float):
        if not math.isfinite(obj):
            return None
        return round(obj, 6)
    return obj


def _envelope_dict(msg: Message, src: str, seq: int, t_ms: int) -> dict[str, Any]:
    body = _to_jsonable(msg)
    data = {"v": PROTOCOL_VERSION, "type": msg.TYPE, "src": src, "seq": seq & 0xFFFFFFFF, "t_ms": t_ms & 0xFFFFFFFF}
    # Message 自身の None (melody 等の省略可能フィールド) は送らない
    data.update({k: v for k, v in body.items() if v is not None or k.startswith("us_")})
    return data


def encode(msg: Message, src: str, seq: int = 0, t_ms: int | None = None, key: bytes | None = None) -> bytes:
    """key を与えると末尾に認証タグ "auth" を付ける（auth 以外の部分の HMAC）."""
    data = _envelope_dict(msg, src, seq, monotonic_ms() if t_ms is None else t_ms)
    raw = json.dumps(data, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    if key:
        raw = raw[:-1] + b',"auth":"' + sign(raw, key).encode() + b'"}'
    if len(raw) > MAX_DATAGRAM:
        raise ProtocolError(f"message too large: {len(raw)} bytes ({msg.TYPE})")
    return raw


@cache
def _hints(cls) -> dict[str, Any]:
    return typing.get_type_hints(cls)


@cache
def _field_types(cls) -> tuple[tuple[str, Any], ...]:
    """dataclass の (フィールド名, 型) の列（受信のたびにリフレクションしないようキャッシュ, PROJECT_REVIEW O8）."""
    hints = _hints(cls)
    return tuple((f.name, hints[f.name]) for f in dataclasses.fields(cls))


def _strip_optional(tp):
    origin = typing.get_origin(tp)
    if origin in (typing.Union, types.UnionType):
        args = [a for a in typing.get_args(tp) if a is not type(None)]
        if len(args) == 1:
            return args[0]
    return tp


def _is_optional(tp) -> bool:
    return typing.get_origin(tp) in (typing.Union, types.UnionType) and type(None) in typing.get_args(tp)


def _from_jsonable(tp, value):
    if value is None:
        if tp is Any or _is_optional(tp):
            return None
        raise ProtocolError("null is not allowed here")
    tp = _strip_optional(tp)
    if dataclasses.is_dataclass(tp):
        if not isinstance(value, dict):
            raise ProtocolError(f"expected object for {tp.__name__}")
        kwargs = {}
        for name, ftp in _field_types(tp):
            if name in value:
                kwargs[name] = _from_jsonable(ftp, value[name])
        return tp(**kwargs)
    origin = typing.get_origin(tp)
    if origin is list:
        (item_tp,) = typing.get_args(tp) or (Any,)
        if not isinstance(value, list):
            raise ProtocolError("expected array")
        return [_from_jsonable(item_tp, v) for v in value]
    if origin is dict:
        if not isinstance(value, dict):
            raise ProtocolError("expected object")
        args = typing.get_args(tp)
        val_tp = args[1] if len(args) == 2 else Any
        return {str(k): _from_jsonable(val_tp, v) for k, v in value.items()}
    if tp is float:
        if not isinstance(value, int | float) or isinstance(value, bool):
            raise ProtocolError(f"expected number, got {value!r}")
        return float(value)
    if tp is int:
        if not isinstance(value, int | float) or isinstance(value, bool):
            raise ProtocolError(f"expected integer, got {value!r}")
        return int(value)
    if tp is str:
        if not isinstance(value, str):
            raise ProtocolError(f"expected string, got {value!r}")
        return value
    if tp is bool:
        if not isinstance(value, bool):
            raise ProtocolError(f"expected boolean, got {value!r}")
        return value
    return value


def _reject_constant(name: str):
    raise ProtocolError(f"non-finite number: {name}")


def _envelope_int(data: dict, key: str) -> int:
    v = data.get(key, 0)
    if not isinstance(v, int) or isinstance(v, bool):
        raise ProtocolError(f"envelope {key} must be integer, got {v!r}")
    return v


def verify(raw: bytes, key: bytes) -> bytes:
    """認証タグを確かめ、auth を除いたバイト列を返す. 無い・違うなら ProtocolError."""
    mt = _MAC_TAIL.search(raw)
    if mt is None:
        raise ProtocolError("missing auth")
    body = raw[:mt.start()] + b"}"
    if not hmac.compare_digest(sign(body, key), mt.group(1).decode()):
        raise ProtocolError("bad auth")
    return body


def decode(raw: bytes, key: bytes | None = None) -> Envelope:
    """バイト列を解析する. 不正なものはすべて ProtocolError（それ以外の例外は出さない）.

    NaN / Infinity、エンベロープの型違い、フィールドの型違い、未知 type も ProtocolError。
    受信スレッドが想定外の例外で止まらないようにするため、ここで型を全部確かめる (PROJECT_REVIEW B2)。
    """
    if key:
        raw = verify(raw, key)
    try:
        data = json.loads(raw.decode("utf-8"), parse_constant=_reject_constant)
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError) as e:
        raise ProtocolError(f"invalid json: {e}") from e
    if not isinstance(data, dict):
        raise ProtocolError("not an object")
    if data.get("v") != PROTOCOL_VERSION or isinstance(data.get("v"), bool):
        raise ProtocolError(f"unsupported version: {data.get('v')!r}")
    mtype = data.get("type", "")
    if not isinstance(mtype, str):
        raise ProtocolError(f"type must be string, got {mtype!r}")
    cls = MESSAGE_TYPES.get(mtype)
    if cls is None:
        raise ProtocolError(f"unknown type: {mtype}")
    src = data.get("src", "")
    if not isinstance(src, str):
        raise ProtocolError(f"src must be string, got {src!r}")
    seq, t_ms = _envelope_int(data, "seq"), _envelope_int(data, "t_ms")
    try:
        msg = _from_jsonable(cls, {k: v for k, v in data.items() if k not in ("v", "type", "src", "seq", "t_ms", "auth")})
    except ProtocolError:
        raise
    except (TypeError, ValueError, OverflowError) as e:
        raise ProtocolError(f"invalid field: {e}") from e
    return Envelope(msg=msg, src=src, seq=seq, t_ms=t_ms)


def fit_world_state(ws: WorldState, limit: int = MAX_DATAGRAM, src: str = "vision") -> WorldState:
    """world_state が limit byte に収まるように要素を削る (docs/protocol.md §5.3).

    1. まず座標を mm（小数 3 桁）に丸める
    2. それでも大きければ、面積の小さい物体から削り、次に conf の低いロボットから削る
    元の ws は変更しない。
    """
    def size(w: WorldState) -> int:
        return len(json.dumps(_envelope_dict(w, src, 0xFFFFFFFF, 0xFFFFFFFF), separators=(",", ":")).encode())

    if size(ws) <= limit:
        return ws
    r3 = lambda v: round(v, 3)  # noqa: E731
    out = dataclasses.replace(
        ws,
        robots=[dataclasses.replace(d, x=r3(d.x), y=r3(d.y), th=r3(d.th)) for d in ws.robots],
        persons=[DetectedObject(r3(o.x), r3(o.y), r3(o.r)) for o in ws.persons],
        obstacles=[DetectedObject(r3(o.x), r3(o.y), r3(o.r)) for o in ws.obstacles],
        cargo=[DetectedObject(r3(o.x), r3(o.y), r3(o.r)) for o in ws.cargo])
    while size(out) > limit:
        objs = [(o.r, name, o) for name in ("persons", "obstacles", "cargo") for o in getattr(out, name)]
        if objs:
            _, name, smallest = min(objs, key=lambda t: t[0])
            lst = list(getattr(out, name))
            lst.remove(smallest)
            out = dataclasses.replace(out, **{name: lst})
        elif out.robots:
            worst = min(out.robots, key=lambda d: d.conf)
            out = dataclasses.replace(out, robots=[d for d in out.robots if d is not worst])
        else:
            break
    return out


class Sender:
    """送信者ごとの seq を管理してエンコードする."""

    def __init__(self, src: str, key: bytes | None = None):
        self.src = src
        self.key = key
        self._seq = 0
        self._lock = threading.Lock()     # 制御スレッドと GUI スレッドから同時に送られるため

    def encode(self, msg: Message, t_ms: int | None = None) -> bytes:
        with self._lock:
            raw = encode(msg, self.src, self._seq, t_ms, self.key)
            self._seq = (self._seq + 1) & 0xFFFFFFFF
        return raw
