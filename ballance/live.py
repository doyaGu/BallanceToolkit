"""The live preview `ballance dev` serves: a page that shows the last build.

After each build, LivePreview draws the level from above and works out where
each authored piece is in the picture, so the page can put a numbered marker
on it; clicking one shows the piece's JSON and opens route.json at its line.
A failed build shows its error, with the line of the piece it names.  The
page polls /state and reloads the pictures when a build finishes.
"""

from __future__ import annotations

import http.server
import json
import os
import re
import socketserver
import threading
import time
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from .core.jsonlines import pointer_lines, pointer_value
from .extract.scene import load as load_scene
from .gallery import SCENERY, piece_places
from .view.preview import auto_scale
from .view.render import Camera, Textures, render
from .view.sheet import frame

TOP_YAW, TOP_PITCH, TOP_WIDTH = 0.0, 90.0, 1400
POINTER_IN_TEXT = re.compile(r'at (/[^\s\]\)]+)')
SYNTAX_LINE = re.compile(r'line (\d+) column (\d+)')
PIECE_TEXT_LIMIT = 4000


def error_place(message: str, route_text: str | None) -> dict[str, Any]:
    """The JSON pointer and route.json line an error message names, if any."""
    found = POINTER_IN_TEXT.search(message)
    place: dict[str, Any] = {'pointer': None, 'line': None}
    if found is None:
        syntax = SYNTAX_LINE.search(message)  # route.json is not JSON: json names the line
        if syntax is not None:
            place['line'] = int(syntax.group(1))
        return place
    if route_text is None:
        return place
    pointer = found.group(1).rstrip('.,:;')
    try:
        lines = pointer_lines(route_text)
    except ValueError:
        return place
    while pointer and pointer not in lines:  # a pointer inside a piece the text does not spell out
        pointer = pointer.rsplit('/', 1)[0]
    if pointer:
        place.update(pointer=pointer, line=lines[pointer])
    return place


class LivePreview:
    """What the page shows, rebuilt after every build."""

    def __init__(
        self, route: Path | None, project: Path, previews: Path, game: Path | None, name: str = ''
    ) -> None:
        self.route = route
        self.project = project
        self.previews = previews
        self.textures = Textures(
            (game / 'Textures') if game and (game / 'Textures').is_dir() else None
        )
        self.top = previews / 'live_top.png'
        self._lock = threading.Lock()
        self._state: dict[str, Any] = {
            'version': 0,
            'status': 'building',
            'name': name or project.parent.parent.name,
            'route': str(route) if route else None,
            'pieces': [],
            'lines': [],
            'error': None,
            'images': {},
        }

    @property
    def state(self) -> dict[str, Any]:
        with self._lock:
            return self._state

    def _publish(self, **changes: Any) -> None:
        with self._lock:
            state = dict(self._state)
            state.update(changes)
            state['version'] = self._state['version'] + 1
            self._state = state

    def building(self) -> None:
        self._publish(status='building', started=time.time())

    def failed(self, message: str) -> None:
        route_text = self._route_text()
        self._publish(
            status='failed',
            finished=time.time(),
            error={'message': message, **error_place(message, route_text)},
        )

    def built(self, lines: list[str]) -> None:
        status = 'passed'
        for line in lines:
            if line.startswith('pipeline:'):
                status = line.split(':', 1)[1].strip().split()[0] or 'passed'
        pieces, size = self._draw_top()
        images = {'top': 'top.png'}
        for name in ('overview', 'panorama'):
            if (self.previews / f'{name}.png').is_file():
                images[name] = f'{name}.png'
        self._publish(
            status=status,
            finished=time.time(),
            lines=lines,
            error=None,
            pieces=pieces,
            size=size,
            images=images,
        )

    def _route_text(self) -> str | None:
        if self.route is None or not self.route.is_file():
            return None
        return self.route.read_text(encoding='utf-8')

    def _draw_top(self) -> tuple[list[dict[str, Any]], list[int]]:
        scene = [obj for obj in load_scene(self.project, None) if not obj.name.startswith(SCENERY)]
        points_file = self.project / 'route_points.json'
        route_points = (
            json.loads(points_file.read_text(encoding='utf-8')) if points_file.is_file() else []
        )
        framed = frame(scene, route_points, None, None)
        camera = Camera(
            TOP_YAW,
            TOP_PITCH,
            framed.bounds,
            auto_scale(framed.bounds, TOP_YAW, TOP_PITCH, max_width=TOP_WIDTH, max_scale=12.0),
        )
        image = render(scene, self.textures, camera)
        self.previews.mkdir(parents=True, exist_ok=True)
        staging = self.top.with_suffix('.partial.png')
        image.save(staging)
        os.replace(staging, self.top)

        text = self._route_text()
        document = json.loads(text) if text else None
        lines = pointer_lines(text) if text else {}
        track = [(p[0], p[1]) for p in route_points if len(p) >= 2]
        pieces: list[dict[str, Any]] = []
        for place in piece_places(self.project).values():
            pointer = place['pointer']
            (ax, ay, az), (bx, by, bz) = place['entry'], place['end']
            mx, mz = (ax + bx) / 2, (az + bz) / 2
            if track:  # onto the track's middle, for pieces that curve away from their ends
                mx, mz = min(track, key=lambda p: (p[0] - mx) ** 2 + (p[1] - mz) ** 2)
            px, py = camera.pixel((mx, max(ay, by), mz))
            piece = pointer_value(document, pointer) if document is not None else None
            shown = json.dumps(piece, indent=2, ensure_ascii=False) if piece is not None else ''
            pieces.append(
                {
                    'n': len(pieces) + 1,
                    'pointer': pointer,
                    'kind': place['kind'],
                    'sector': place['sector'],
                    'line': lines.get(pointer),
                    'x': round(px, 1),
                    'y': round(py, 1),
                    'json': shown[:PIECE_TEXT_LIMIT],
                }
            )
        return pieces, [image.width, image.height]


def _page() -> bytes:
    return (Path(__file__).resolve().parent / 'live_page.html').read_bytes()


def serve(preview: LivePreview, port: int) -> tuple[socketserver.TCPServer, str]:
    """Serve the page on 127.0.0.1 in a thread of its own; returns the server
    and its address.  Port 0 picks a free one; a busy port falls back to one."""

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *_args) -> None:  # keep dev's terminal for build output
            pass

        def _send(self, body: bytes, kind: str, status: int = 200) -> None:
            self.send_response(status)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802 (the http.server name)
            path = urlparse(self.path).path
            if path in ('/', '/index.html'):
                self._send(_page(), 'text/html; charset=utf-8')
            elif path == '/state':
                body = json.dumps(preview.state, ensure_ascii=False).encode('utf-8')
                self._send(body, 'application/json; charset=utf-8')
            elif path.startswith('/img/'):
                name = path[len('/img/') :]
                files = {'top.png': preview.top}
                for other in ('overview.png', 'panorama.png'):
                    files[other] = preview.previews / other
                target = files.get(name)
                if target is None or not target.is_file():
                    self._send(b'not found', 'text/plain', 404)
                else:
                    self._send(target.read_bytes(), 'image/png')
            else:
                self._send(b'not found', 'text/plain', 404)

    class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
        daemon_threads = True
        allow_reuse_address = True

    try:
        server = Server(('127.0.0.1', port), Handler)
    except OSError:
        server = Server(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, name='ballance-live', daemon=True)
    thread.start()
    host, bound = server.server_address[:2]
    return server, f'http://{host}:{bound}/'
