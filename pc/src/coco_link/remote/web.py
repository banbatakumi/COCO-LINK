"""Web リモコン: 現場のスタッフがスマホ・タブレットのブラウザから「整列」「ついてきて」「止まって」だけを押せる簡易 UI.

    coco-operator --web 8080      → 起動ログ・ステータスバーに URL（トークン付き）が出る

  - Qt 非依存。標準ライブラリの http.server を別スレッドで動かし、ControlCore の API を呼ぶだけ
  - 公共の場で使うので、URL に含めたランダムなトークンを知っている人だけが操作できる（同じ Wi-Fi の第三者対策）
  - 非常停止は常に一番大きく表示し、どの画面からも 1 タップで押せる
  - API: GET /api/status, POST /api/{estop|clear|stop|start}?token=...&mode=<モード名>
"""

from __future__ import annotations

import html
import json
import logging
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, urlparse

log = logging.getLogger(__name__)

# 画面に出すボタン（ラベル, モード名）。モードは既定パラメータで開始する
BUTTONS = [
    ("整列（円）", "フォーメーション"),
    ("ついてきて", "人追従（隊列）"),
    ("ダンス", "振付（タイムライン）"),
]

PAGE = """<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>COCO-LINK リモコン</title>
<style>
 body {{ font-family: system-ui, sans-serif; margin: 0; padding: 16px; background: #f5f5f0; }}
 h1 {{ font-size: 20px; margin: 0 0 12px; }}
 button {{ display: block; width: 100%; font-size: 24px; padding: 22px; margin: 10px 0; border: 0; border-radius: 14px;
          background: #1a5fb4; color: #fff; }}
 button.stop {{ background: #555; }}
 button.estop {{ background: #d00; font-size: 30px; font-weight: bold; padding: 30px; }}
 button.clear {{ background: #999; font-size: 18px; padding: 14px; }}
 #status {{ font-size: 16px; padding: 12px; background: #fff; border-radius: 10px; white-space: pre-wrap; }}
</style></head><body>
<h1>COCO-LINK リモコン</h1>
<button class="estop" onclick="send('estop')">■ 非常停止</button>
{buttons}
<button class="stop" onclick="send('stop')">止まって</button>
<div id="status">接続中…</div>
<button class="clear" onclick="send('clear')">非常停止を解除</button>
<script>
const token = {token};
async function send(action, mode) {{
  let url = '/api/' + action + '?token=' + encodeURIComponent(token);
  if (mode) url += '&mode=' + encodeURIComponent(mode);
  const r = await fetch(url, {{method: 'POST'}});
  show(await r.json());
}}
function show(s) {{
  if (s.error) {{ document.getElementById('status').textContent = '⚠ ' + s.error; return; }}
  document.getElementById('status').textContent =
    (s.estopped ? '⚠ 非常停止中\\n' : '') + '動作: ' + (s.mode || '停止中') + '\\n' + (s.status || '') +
    '\\nロボット: ' + s.robots + ' 台';
}}
async function poll() {{
  try {{ const r = await fetch('/api/status?token=' + encodeURIComponent(token)); show(await r.json()); }}
  catch (e) {{ document.getElementById('status').textContent = '⚠ 操作PCに繋がりません'; }}
}}
setInterval(poll, 1000); poll();
</script></body></html>
"""


class WebRemote:
    def __init__(self, core, host: str = "0.0.0.0", port: int = 8080, token: str | None = None):
        self.core = core
        self.token = token or secrets.token_urlsafe(8)
        handler = self._make_handler()
        self.server = ThreadingHTTPServer((host, port), handler)
        self.server.daemon_threads = True
        self._thread: threading.Thread | None = None

    @property
    def port(self) -> int:
        return self.server.server_address[1]

    def url(self, host: str = "<操作PCのIP>") -> str:
        return f"http://{host}:{self.port}/?token={self.token}"

    def start(self) -> WebRemote:
        self._thread = threading.Thread(target=self.server.serve_forever, name="web-remote", daemon=True)
        self._thread.start()
        log.info("Web リモコン: %s", self.url())
        return self

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()

    # ------------------------------------------------------------ 操作
    def status(self) -> dict[str, Any]:
        snap = self.core.snapshot
        mode = self.core.mode      # スナップショットは次の周期まで古いので、モードと E-STOP は現在値を返す
        return {"mode": mode.name if mode else None, "status": snap.mode_status, "estopped": self.core.estopped,
                "robots": len(snap.world.usable_robots())}

    def act(self, action: str, mode: str | None) -> dict[str, Any]:
        core = self.core
        if action == "estop":
            core.estop_all()
        elif action == "clear":
            core.clear_estop_all()
        elif action == "stop":
            core.stop_mode()
        elif action == "start":
            if mode not in core.modes:
                return {"error": f"知らない動作: {mode}"}
            if core.estopped:
                return {"error": "非常停止中です。解除してから押してください"}
            core.start_mode(mode)
        else:
            return {"error": f"知らない操作: {action}"}
        return self.status()

    def page(self) -> str:
        buttons = "\n".join(
            f'<button onclick="send(\'start\', {html.escape(json.dumps(mode), quote=True)})">{html.escape(label)}</button>'
            for label, mode in BUTTONS if mode in self.core.modes)
        return PAGE.format(buttons=buttons, token=json.dumps(self.token))

    def _make_handler(self):
        remote = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):     # アクセスログはデバッグ時だけ
                log.debug("web: " + fmt, *args)

            def _authorized(self, q) -> bool:
                return secrets.compare_digest(q.get("token", [""])[0], remote.token)

            def _send(self, code: int, body: str, ctype: str = "application/json; charset=utf-8") -> None:
                data = body.encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                u = urlparse(self.path)
                q = parse_qs(u.query)
                if not self._authorized(q):
                    self._send(403, json.dumps({"error": "トークンが違います"}, ensure_ascii=False))
                elif u.path == "/":
                    self._send(200, remote.page(), "text/html; charset=utf-8")
                elif u.path == "/api/status":
                    self._send(200, json.dumps(remote.status(), ensure_ascii=False))
                else:
                    self._send(404, json.dumps({"error": "not found"}))

            def do_POST(self):
                u = urlparse(self.path)
                q = parse_qs(u.query)
                if not self._authorized(q):
                    self._send(403, json.dumps({"error": "トークンが違います"}, ensure_ascii=False))
                    return
                if not u.path.startswith("/api/"):
                    self._send(404, json.dumps({"error": "not found"}))
                    return
                try:
                    res = remote.act(u.path[5:], q.get("mode", [None])[0])
                except Exception as e:      # 操作の失敗を 500 で返す（サーバは落とさない）
                    log.exception("web action failed")
                    res = {"error": str(e)}
                self._send(400 if "error" in res else 200, json.dumps(res, ensure_ascii=False))

        return Handler
