import io
import json
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

from PIL import Image

from beep_eyes.gemini import GEMINI_ROBOTICS_ER2, GeminiError, GeminiVisionClient, MAX_RESPONSE_BYTES, _default_transport


FIXTURE = Path(__file__).parent / "fixtures" / "eyes_response.json"


def jpeg():
    output = io.BytesIO()
    Image.new("RGB", (32, 24), "gray").save(output, format="JPEG")
    return output.getvalue()


class GeminiVisionClientTests(unittest.TestCase):
    def test_default_transport_against_local_http_server(self):
        expected = json.loads(FIXTURE.read_text())
        seen = {}

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                body = self.rfile.read(int(self.headers["Content-Length"]))
                seen.update(path=self.path, key=self.headers.get("x-goog-api-key"), body=json.loads(body))
                response = json.dumps({"candidates": [{"content": {"parts": [{"text": json.dumps(expected)}]}}]}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(response)))
                self.end_headers()
                self.wfile.write(response)

            def log_message(self, format, *args):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            client = GeminiVisionClient("local-sentinel", model="gemini-test", api_base=f"http://127.0.0.1:{server.server_port}")
            result = client.analyze({"packet_id": "p1"}, jpeg(), jpeg())
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)
        self.assertEqual(result["schema_version"], "1.0")
        self.assertEqual(seen["path"], "/models/gemini-test:generateContent")
        self.assertEqual(seen["key"], "local-sentinel")
        parts = seen["body"]["contents"][0]["parts"]
        self.assertEqual(len([part for part in parts if "inlineData" in part]), 2)

    def test_default_transport_rejects_oversized_response(self):
        class Response:
            def __enter__(self): return self
            def __exit__(self, *_): return False
            def read(self, _limit=None): return b"x" * (MAX_RESPONSE_BYTES + 1)

        with mock.patch("urllib.request.urlopen", return_value=Response()):
            with self.assertRaisesRegex(GeminiError, "too large"):
                _default_transport("http://local", {}, b"{}", 1)

    def test_request_uses_header_key_images_and_json_schema(self):
        expected = json.loads(FIXTURE.read_text())
        seen = {}
        credential = "unit-test-sentinel"

        def transport(url, headers, body, timeout):
            seen.update(url=url, headers=headers, body=json.loads(body), timeout=timeout)
            return {"candidates": [{"content": {"parts": [{"text": json.dumps(expected)}]}}]}

        client = GeminiVisionClient(credential, model="gemini-test", transport=transport)
        result = client.analyze({"packet_id": "p1"}, jpeg(), jpeg())
        self.assertEqual(result["schema_version"], "1.0")
        self.assertNotIn(credential, seen["url"])
        self.assertEqual(seen["headers"]["x-goog-api-key"], credential)
        config = seen["body"]["generationConfig"]
        self.assertEqual(config["responseMimeType"], "application/json")
        self.assertIn("responseJsonSchema", config)
        parts = seen["body"]["contents"][0]["parts"]
        self.assertEqual(len([part for part in parts if "inlineData" in part]), 2)
        prompt = parts[0]["text"]
        self.assertIn("During moving capture", prompt)
        self.assertIn("Do not request a stop merely because one panel is blurred", prompt)
        self.assertIn("semantic_target", prompt)
        self.assertIn("duplicate-looking camera images were filtered", prompt)
        self.assertNotIn("GREEN BASEBALL CAP", prompt)

    def test_er2_snapshot_requests_low_thinking_and_nonempty_text(self):
        wire = {
            "schema_version": "1.0", "scene_summary": "Synthetic room.", "changes": [],
            "entities": [], "hazards": [], "attention_type": "none", "attention_id": "",
            "attention_reason": "No salient target.", "goal": "Observe only.", "steps": [],
            "confidence": 0.8, "uncertainty": [], "escalate": False, "escalation_reason": "",
        }
        transport = mock.Mock(return_value={"candidates": [{"content": {"parts": [{"text": json.dumps(wire)}]}}]})
        client = GeminiVisionClient(api_key="unit-test", model=GEMINI_ROBOTICS_ER2, transport=transport)
        result = client.analyze_frame(jpeg())
        transport.assert_called_once()
        url, _, body, _ = transport.call_args.args
        self.assertTrue(url.endswith(f"/models/{GEMINI_ROBOTICS_ER2}:generateContent"))
        config = json.loads(body)["generationConfig"]
        self.assertEqual(config["thinkingConfig"], {"thinkingLevel": "LOW"})
        fields = config["responseJsonSchema"]["properties"]
        entities = fields["entities"]["items"]["properties"]
        hazards = fields["hazards"]["items"]["properties"]
        for field in (fields["attention_reason"], fields["scene_summary"], fields["goal"],
                      fields["changes"]["items"], fields["uncertainty"]["items"],
                      entities["id"], entities["description"], hazards["description"]):
            self.assertEqual(field["minLength"], 1)
        self.assertNotIn("minLength", fields["attention_id"])
        self.assertNotIn("minLength", fields["escalation_reason"])
        self.assertEqual(result["attention"], {"target_type": "none", "target_id": None, "reason": "No salient target."})
        self.assertIsNone(result["escalation_reason"])

    def test_rejects_non_json_model_output(self):
        def transport(*_):
            return {"candidates": [{"content": {"parts": [{"text": "not json"}]}}]}

        client = GeminiVisionClient(api_key="x", transport=transport)
        with self.assertRaisesRegex(GeminiError, "not valid JSON"):
            client.analyze({}, jpeg(), jpeg())

    def test_direct_proposal_rejects_tool_parts_and_duplicate_fields(self):
        for parts in ([{"functionCall": {"name": "unrequested"}}], [{"text": '{"x":0,"x":1}'}]):
            with self.subTest(parts=parts):
                client = GeminiVisionClient(api_key="unit-test", model=GEMINI_ROBOTICS_ER2, transport=lambda *_: {
                    "candidates": [{"finishReason": "STOP", "content": {"parts": parts}}]})
                with self.assertRaises(GeminiError):
                    client.generate_proposal_json("Test proposal", {})

    def test_direct_proposal_does_not_follow_redirect(self):
        paths = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                paths.append(self.path)
                self.send_response(307)
                self.send_header("Location", "/must-not-follow")
                self.end_headers()

            def log_message(self, format, *args):
                pass

        with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                client = GeminiVisionClient("unit-test", model=GEMINI_ROBOTICS_ER2,
                                            api_base=f"http://127.0.0.1:{server.server_port}")
                with self.assertRaisesRegex(GeminiError, "HTTP 307"):
                    client.generate_proposal_json("Test proposal", {})
            finally:
                server.shutdown()
                thread.join(timeout=2)
        self.assertEqual(paths, [f"/models/{GEMINI_ROBOTICS_ER2}:generateContent"])

    def test_rejects_missing_candidate(self):
        client = GeminiVisionClient(api_key="x", transport=lambda *_: {})
        with self.assertRaisesRegex(GeminiError, "no candidate"):
            client.analyze({}, jpeg(), jpeg())

    def test_repairs_one_locally_invalid_compact_response(self):
        calls = []
        base = {
            "schema_version": "1.0", "scene_summary": "Room.", "changes": [],
            "entities": [], "hazards": [], "attention_type": "none", "attention_id": "",
            "attention_reason": "None.", "goal": "Observe.", "confidence": 0.8,
            "uncertainty": [], "escalate": False, "escalation_reason": "",
        }
        invalid = {**base, "steps": [{"skill": "advance", "reason": "Closer.", "argument": "", "amount": 1.0}]}
        valid = {**base, "steps": [{"skill": "observe", "reason": "Wait.", "argument": "", "amount": 0}]}

        def transport(_url, _headers, body, _timeout):
            calls.append(json.loads(body))
            payload = invalid if len(calls) == 1 else valid
            return {"candidates": [{"content": {"parts": [{"text": json.dumps(payload)}]}}]}

        result = GeminiVisionClient(api_key="x", transport=transport).analyze({}, jpeg(), jpeg())
        self.assertEqual(result["plan"]["steps"][0]["skill"], "observe")
        self.assertEqual(len(calls), 2)
        self.assertIn("violated this local contract", calls[1]["contents"][0]["parts"][0]["text"])


if __name__ == "__main__":
    unittest.main()
