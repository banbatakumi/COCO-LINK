"""Web リモコン (PROJECT_REVIEW F10)."""

import json
import urllib.error
import urllib.request

import pytest

from coco_link.common.config import NetworkConfig
from coco_link.fleet.control_core import ControlCore
from coco_link.remote.web import WebRemote


@pytest.fixture
def remote():
    core = ControlCore(NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0,
                                     sync_to_vision=False))
    core.start(thread=False)
    web = WebRemote(core, "127.0.0.1", 0, token="secret").start()
    yield core, web
    web.close()
    core.close()


def call(web, path, method="GET"):
    req = urllib.request.Request(f"http://127.0.0.1:{web.port}{path}", method=method)
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, r.read().decode()
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode()


def test_requires_token(remote):
    core, web = remote
    assert call(web, "/api/status")[0] == 403
    assert call(web, "/api/estop?token=wrong", "POST")[0] == 403
    assert not core.estopped


def test_page_and_actions(remote):
    core, web = remote
    code, page = call(web, "/?token=secret")
    assert code == 200 and "非常停止" in page and "ついてきて" in page
    code, body = call(web, "/api/start?token=secret&mode=%E3%83%95%E3%82%A9%E3%83%BC%E3%83%A1%E3%83%BC%E3%82%B7%E3%83%A7%E3%83%B3",
                      "POST")
    assert code == 200 and core.mode is not None and core.mode.name == "フォーメーション"
    assert call(web, "/api/stop?token=secret", "POST")[0] == 200 and core.mode is None
    code, body = call(web, "/api/estop?token=secret", "POST")
    assert code == 200 and json.loads(body)["estopped"] and core.estopped
    assert call(web, "/api/start?token=secret&mode=x", "POST")[0] == 400
    assert call(web, "/api/clear?token=secret", "POST")[0] == 200 and not core.estopped
