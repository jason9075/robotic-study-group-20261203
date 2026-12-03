"""Serve the slide deck and share the presenter's current slide on the LAN."""

import argparse
import os
import re
import socket
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


STATE_PATH = "/slide-state"


class SlideServer(ThreadingHTTPServer):
    current_slide = 1


class SlideHandler(SimpleHTTPRequestHandler):
    timeout = 10

    def do_GET(self):
        if self.path == STATE_PATH:
            body = str(self.server.current_slide).encode("ascii")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=ascii")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return

        path = Path(self.translate_path(self.path))
        byte_range = re.fullmatch(r"bytes=([0-9]{0,20})-([0-9]{0,20})", self.headers.get("Range", ""))
        if path.suffix == ".mp4" and byte_range and not self.headers.get("If-Range"):
            start, end = byte_range.groups()
            if start or end:
                self.send_video_range(path, start, end)
                return
        super().do_GET()

    def send_video_range(self, path, start, end):
        try:
            video = path.open("rb")
        except OSError:
            self.send_error(404)
            return

        with video:
            size = os.fstat(video.fileno()).st_size
            first = int(start) if start else max(0, size - int(end))
            last = min(int(end), size - 1) if start and end else size - 1
            if first > last:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return

            remaining = last - first + 1
            self.send_response(206)
            self.send_header("Content-Type", "video/mp4")
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Content-Range", f"bytes {first}-{last}/{size}")
            self.send_header("Content-Length", str(remaining))
            self.end_headers()
            video.seek(first)
            while remaining and (chunk := video.read(min(remaining, 64 * 1024))):
                self.wfile.write(chunk)
                remaining -= len(chunk)

    def do_PUT(self):
        if self.path != STATE_PATH:
            self.send_error(404)
            return
        if self.client_address[0] != "127.0.0.1":
            self.send_error(403)
            return
        length = self.headers.get("Content-Length", "")
        if not re.fullmatch(r"[1-6]", length):
            self.send_error(400)
            return
        slide = self.rfile.read(int(length))
        if not re.fullmatch(rb"[1-9][0-9]*", slide):
            self.send_error(400)
            return
        self.server.current_slide = int(slide)
        self.send_response(204)
        self.end_headers()

    def log_request(self, code="-", size="-"):
        if self.path != STATE_PATH or code not in (200, 204):
            super().log_request(code, size)


def lan_address():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
        try:
            # Ask the OS which local address it would use for the default route.
            route.connect(("192.0.2.1", 9))
            return route.getsockname()[0]
        except OSError:
            return "<LAN-IP>"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int, nargs="?", default=8123)
    args = parser.parse_args()
    handler = partial(SlideHandler, directory=str(Path(__file__).resolve().parent))
    with SlideServer(("0.0.0.0", args.port), handler) as server:
        port = server.server_port
        lan = lan_address()
        print(f"Presenter:  http://127.0.0.1:{port}/?present")
        print(f"LAN slides: http://{lan}:{port}/")
        print(f"LAN notes:  http://{lan}:{port}/?notes", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
