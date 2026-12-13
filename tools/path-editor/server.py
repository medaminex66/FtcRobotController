"""Local server for the Flower Auto path editor.

Serves index.html and saves the edited path to flower-path.json (next to this file)
when you click Save. Only listens on this computer (127.0.0.1).

Run:  python3 tools/path-editor/server.py   then open http://127.0.0.1:8765
"""
import json
import os
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
SAVE_FILE = os.path.join(HERE, "flower-path.json")
PORT = 8765


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=HERE, **kwargs)

    def do_POST(self):
        if self.path.rstrip("/") != "/save":
            self.send_error(404)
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
        with open(SAVE_FILE, "w") as f:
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
    print(f"Path editor on http://127.0.0.1:{PORT}  (saves to {SAVE_FILE})")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
