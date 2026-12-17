"""serve.py - no-cache static server for the proximity-3d dev entry (index.html + ES modules).

    python tools/serve.py [port] [--root DIR] [--mount prefix=DIR ...] [--open]

Defaults: port 8765, root = the proximity-3d folder, bound to 127.0.0.1 only.
--mount serves another folder under a URL prefix, e.g. --mount _tmp=%TEMP%/px3d serves the temp
dir at /_tmp/ so a test page kept there can import /src/loader.js from the project (repeatable;
write the prefix without the leading "/" in Git Bash, which rewrites args starting with "/").
Every response has Cache-Control: no-store, so a reload always picks up new code and models.
.js/.mjs are served as text/javascript (Windows registry MIME types can break module scripts).
Then open http://127.0.0.1:<port>/index.html
"""

import argparse
import functools
import http.server
import os
import sys
import urllib.parse
import webbrowser

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class NoCacheHandler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {
        **http.server.SimpleHTTPRequestHandler.extensions_map,
        ".js": "text/javascript",
        ".mjs": "text/javascript",
        ".json": "application/json",
        ".css": "text/css",
        ".html": "text/html",
        ".svg": "image/svg+xml",
        ".png": "image/png",
        ".jpg": "image/jpeg",
        ".mp4": "video/mp4",
        ".wasm": "application/wasm",
    }

    mounts = []  # [(url prefix without trailing slash, absolute dir)]

    def translate_path(self, path):
        p = urllib.parse.unquote(urllib.parse.urlsplit(path).path)
        for prefix, d in self.mounts:
            if p == prefix or p.startswith(prefix + "/"):
                full = os.path.normpath(os.path.join(d, p[len(prefix):].lstrip("/")))
                if os.path.commonpath([full, d]) != d:
                    return os.path.join(d, "__outside__")
                return full
        return super().translate_path(path)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        self.send_header("Pragma", "no-cache")
        self.send_header("Expires", "0")
        super().end_headers()

    def log_message(self, fmt, *args):
        if os.environ.get("PX_SERVE_QUIET"):
            return
        sys.stderr.write("[serve] %s\n" % (fmt % args))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", type=int, default=8765)
    ap.add_argument("--root", default=ROOT)
    ap.add_argument("--mount", action="append", default=[], metavar="PREFIX=DIR",
                    help="serve DIR under URL /PREFIX/ (repeatable)")
    ap.add_argument("--open", action="store_true", help="open index.html in the default browser")
    a = ap.parse_args()
    mounts = []
    for m in a.mount:
        prefix, _, d = m.partition("=")
        if not prefix.startswith("/"):
            prefix = "/" + prefix   # "_tmp=DIR" form: Git Bash rewrites args that start with "/"
        if prefix == "/" or not d:
            ap.error("--mount wants prefix=DIR, got %r" % m)
        mounts.append((prefix.rstrip("/"), os.path.normpath(os.path.abspath(d))))
        print("[serve] mount %s/ -> %s" % (prefix.rstrip("/"), mounts[-1][1]), flush=True)
    cls = type("Handler", (NoCacheHandler,), {"mounts": mounts})
    handler = functools.partial(cls, directory=os.path.abspath(a.root))
    # index.html loads ~35 scripts at once: the default listen backlog (5) drops connections
    http.server.ThreadingHTTPServer.request_queue_size = 128
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", a.port), handler)
    url = "http://127.0.0.1:%d/index.html" % httpd.server_address[1]
    print("[serve] %s  (root %s, Ctrl+C to stop)" % (url, os.path.abspath(a.root)), flush=True)
    if a.open:
        webbrowser.open(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
