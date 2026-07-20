import importlib.util
import json
import threading
import unittest
import urllib.request
from pathlib import Path


MODULE_PATH = Path(__file__).resolve().parents[1] / "server.py"
SPEC = importlib.util.spec_from_file_location("car_tuner_server", MODULE_PATH)
SERVER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SERVER)


class ParserTests(unittest.TestCase):
    def setUp(self):
        self.link = SERVER.CarLink("unused", 3333)

    def test_parses_telemetry_and_config(self):
        self.link._parse_line("$C,line_kp,11.0000,0.0000,40.0000")
        self.link._parse_line(
            "$T,100,1,10,9,120,11,10,121,0.25,-2.5,45,90,123.4,1,0,1,3,0"
        )
        status = self.link.status()
        self.assertEqual(status["params"]["line_kp"]["value"], 11.0)
        self.assertEqual(status["telemetry"]["car_ms"], 100)
        self.assertEqual(status["telemetry"]["completed_laps"], 1)
        self.assertTrue(status["telemetry"]["on_line"])

    def test_ack_completes_pending_request(self):
        event = threading.Event()
        self.link.pending[7] = {"event": event, "result": None}
        self.link._parse_line("$ACK,7,line_kp,12.5000")
        self.assertTrue(event.is_set())
        self.assertEqual(self.link.ack_count, 1)

    def test_bad_frame_is_logged_without_replacing_sample(self):
        self.link._parse_line("$T,not-a-valid-frame")
        status = self.link.status()
        self.assertEqual(status["telemetry"], {})
        self.assertIn("$T,not-a-valid-frame", status["logs"][-1]["message"])


class FakeLink:
    def status(self):
        return {"connected": True, "telemetry": {}, "params": {}}

    def samples_after(self, sample_id):
        return [{"id": sample_id + 1}]

    def command(self, action):
        return {"ok": action == "stop", "action": action}

    def set_param(self, name, value):
        return {"ok": name == "line_kp", "name": name, "value": value}


class ApiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.httpd = SERVER.DashboardServer(("127.0.0.1", 0), FakeLink())
        cls.thread = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{cls.httpd.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()
        cls.thread.join(timeout=2)

    def request_json(self, path, payload=None):
        data = None if payload is None else json.dumps(payload).encode()
        request = urllib.request.Request(
            self.base + path,
            data=data,
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(request) as response:
            return response.status, json.load(response)

    def test_status_and_samples(self):
        code, status = self.request_json("/api/status")
        self.assertEqual(code, 200)
        self.assertTrue(status["connected"])
        _, samples = self.request_json("/api/samples?after=4")
        self.assertEqual(samples["samples"][0]["id"], 5)

    def test_stop_command(self):
        code, result = self.request_json("/api/command", {"action": "stop"})
        self.assertEqual(code, 200)
        self.assertTrue(result["ok"])


if __name__ == "__main__":
    unittest.main()
