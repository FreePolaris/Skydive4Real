"""Only robot and simulation sockets belong to the local console."""
import json
import threading
import time

import numpy as np
import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from core.devices import CameraSkew
from server import make_app, server_config

ORIGIN = "http://127.0.0.1:33124"
WS = "ws://127.0.0.1:33124"
HEADERS = {"origin": ORIGIN}


def test_console_has_no_screen_or_voice_bridge(tmp_path):
    app = make_app("sim", tmp_path/"fixture", 33124)
    assert server_config(app, 33124).ws_max_size == 4096
    with TestClient(app, base_url=ORIGIN) as client:
        assert not any(key.startswith("dive") for key in client.get("/api/info").json())
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect(WS + "/dive?session=fixture", headers=HEADERS):
                pytest.fail("No desktop capture route should exist")


def test_two_skewed_pairs_recover_without_motion(tmp_path):
    connected = threading.Event()
    skew = iter([112.7, 105.5])

    class IdleLab:
        number = 0
        def prepare_direct(self, *, stop):
            return [1, 1]
        def read(self):
            self.number += 1
            frames = [self.number, self.number]
            if connected.is_set():
                delta = next(skew, None)
                if delta is not None:
                    raise CameraSkew(frames, delta, dict(front=delta+30, wrist=30))
            return dict(xyz=[0, 0, 0], tcp_quat=[0, 0, 0, 1], frames=frames,
                        captured_at=time.time())
        def verify_resume(self):
            return np.eye(4)
        def stop(self):
            pass
        def close(self):
            pass

    folder = tmp_path/"fixture"
    app = make_app("direct", folder, 33124, device_factory=lambda *_:IdleLab())
    with TestClient(app, base_url=ORIGIN) as client:
        with client.websocket_connect(WS + "/feed?direct=fixture", headers=HEADERS) as feed:
            feed.send_json({"ack":feed.receive_json()["seq"]})
            connected.set()
            dropped = checked = 0
            for _ in range(16):
                pkt = feed.receive_json()
                assert pkt["phase"] != "stopped"
                if pkt.get("status_only"):
                    assert pkt["phase"] == "checking"
                    dropped += 1
                    continue
                feed.send_json({"ack":pkt["seq"]})
                if pkt["phase"] == "checking":
                    checked += 1
                if dropped and pkt["phase"] == "ready":
                    break
            assert dropped == 2 and checked >= 2 and pkt["phase"] == "ready"
            events = [json.loads(s) for s in (folder/"events.jsonl").read_text().splitlines()]
            assert [e["skew_ms"] for e in events if e["event"]=="camera_skew"] == [112.7,105.5]
            assert events[-1]["event"] == "camera_resumed"
            assert not {"direct_command","stop_requested"}.intersection(e["event"] for e in events)


def test_control_socket_still_limits_messages_to_four_kib(tmp_path):
    app = make_app("replay", tmp_path/"fixture", 33124)
    with TestClient(app, base_url=ORIGIN) as client:
        with client.websocket_connect(WS + "/feed", headers=HEADERS) as ws:
            ws.receive_json()
            ws.send_text(" " * 4097)
            for _ in range(10):
                event = ws.receive()
                if event["type"] == "websocket.close":
                    assert event["code"] == 1009
                    break
            else:
                pytest.fail("Oversized control message was not rejected")
