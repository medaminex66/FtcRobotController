"""Local server for the auto path editor.

Serves index.html and saves the edited path next to this file when you click Save:
flower-path.json (Flower Auto) or new-optimized-v2-path.json (new_optimized_2tippath v2).
Only listens on this computer (127.0.0.1).

Run:  python3 tools/path-editor/server.py   then open http://127.0.0.1:8765
"""
import json
import os
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
SAVE_FILES = {
    "flower": "flower-path.json",
    "v2": "new-optimized-v2-path.json",
}
PORT = 8765


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=HERE, **kwargs)

    def do_POST(self):
        url = urlparse(self.path)
        if url.path.rstrip("/") != "/save":
            self.send_error(404)
            return
        route = parse_qs(url.query).get("route", ["flower"])[0]
        if route not in SAVE_FILES:
            self.send_error(400, "unknown route")
            return
        length = int(self.headers.get("Content-Length", 0))
        if length <= 0 or length > 200_000:
            self.send_error(400, "bad size")
            return
        try:
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict) or "segments" not in data or "start" not in data:
                raise ValueError("missing start/segments")
        except (ValueError, json.JSONDecodeError) as e:
            self.send_error(400, str(e))
            return
        with open(os.path.join(HERE, SAVE_FILES[route]), "w") as f:
            json.dump(data, f, indent=2)
            f.write("\n")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(b'{"ok": true}')

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


if __name__ == "__main__":
    print(f"Path editor on http://127.0.0.1:{PORT}  (saves next to {HERE})")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
