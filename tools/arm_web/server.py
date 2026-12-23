#!/usr/bin/env python3
"""Serve the local console and its small, same-origin JSON API."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import webbrowser

from controller import Arm, DESCRIPTION, TOOLS, ports

STATIC = Path(__file__).with_name("static")


def assets():
    roots = (TOOLS.parent / "build/dynamics", TOOLS.parent / "mockway_lua_moveit/ui")
    for root in roots:
        three = root / "node_modules/three"
        if (three / "build/three.core.min.js").is_file():
            break
    else:
        raise SystemExit("缺少 Three.js。在项目根目录执行 npm install --prefix build/dynamics --no-save three@0.182.0")
    files = {"/": STATIC / "index.html", "/style.css": STATIC / "style.css",
             "/app.js": STATIC / "app.js", "/viewer.js": STATIC / "viewer.js",
             "/three.module.min.js": three / "build/three.module.min.js",
             "/three.core.min.js": three / "build/three.core.min.js",
             "/STLLoader.js": three / "examples/jsm/loaders/STLLoader.js",
             "/OrbitControls.js": three / "examples/jsm/controls/OrbitControls.js"}
    for name in ["base_link"] + [f"link{i}" for i in range(1, 7)]:
        files[f"/mesh/{name}.stl"] = DESCRIPTION / "meshes" / f"{name}.stl"
    return files


class Handler(BaseHTTPRequestHandler):
    def log_request(self, *args):
        pass  # No per-frame terminal output.

    def reply(self, code, data, mime="application/json"):
        if mime == "application/json":
            data = json.dumps(data, allow_nan=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'; "
                         "script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; "
                         "img-src 'self' data:; base-uri 'none'; object-src 'none'")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (ConnectionError, TimeoutError):
            pass

    def local(self):
        return self.headers.get("Host") == self.server.host

    def do_GET(self):
        if not self.local():
            return self.reply(403, {"error": "仅允许本机访问"})
        if self.path == "/api/ports":
            return self.reply(200, ports())
        file = self.server.files.get(self.path)
        if file is None or not file.is_file():
            return self.reply(404, {"error": "文件不存在"})
        mime = {".js": "text/javascript", ".css": "text/css", ".html": "text/html; charset=utf-8"}
        self.reply(200, file.read_bytes(), mime.get(file.suffix, "application/octet-stream"))

    def do_POST(self):
        if (not self.local() or self.headers.get("Origin") != "http://" + self.server.host
                or self.path != "/api/control" or self.headers.get_content_type() != "application/json"):
            return self.reply(403, {"error": "请求来源或类型错误"})
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 2048:
                raise ValueError("请求大小无效")
            msg = json.loads(self.rfile.read(size))
            if not isinstance(msg, dict):
                raise ValueError("需要 JSON 对象")
            state = self.server.arm.handle(msg)
        except (ValueError, RecursionError) as exc:
            return self.reply(400, {"error": str(exc)})
        self.reply(200, state)


def terminal_closed(signum, frame):
    # Drive cleanup logs must still be writable if Terminal closes the PTY.
    with open(os.devnull, "w") as sink:
        os.dup2(sink.fileno(), 1)
        os.dup2(sink.fileno(), 2)
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="牧卫机械臂本机网页控制台")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--open", action="store_true", help="启动后打开浏览器")
    args = parser.parse_args()
    files = assets()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, terminal_closed)
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.host = f"127.0.0.1:{server.server_port}"
        server.files = files
        server.arm = Arm()
        url = "http://" + server.host + "/"
        print(f"牧卫机械臂控制台  {url}   默认仿真，不连接串口。按 Ctrl+C 停止。", flush=True)
        try:
            server.arm.worker.start()
            server.arm.listener.start()
            if args.open:
                webbrowser.open(url)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.arm.close()


if __name__ == "__main__":
    main()
