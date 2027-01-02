"""Serves the dashboard at http://localhost:8080, with what the code knows about
the robots, arenas and controls as /config.json, and the meshes of the 3D view
as /models/NAME."""
import argparse
import functools
import http.server
import json
import subprocess
from pathlib import Path

import models

HERE = Path(__file__).resolve().parent


def describe(subject):
    command = [
        str(HERE.parent / 'tools/in_workspace'),
        str(HERE.parent / 'install/lance/lib/lance/describe'),
        subject
    ]
    done = subprocess.run(command, check=True, capture_output=True, text=True)
    return done.stdout

def table_to_html(markdown):
    lines = markdown.strip().splitlines()
    del lines[1]  # the line that only draws the table

    html = ''

    for line in lines:
        cells = line.replace('**', '').strip('|').split('|')
        html += '<tr>'
        html += ''.join(f'<td>{cell.strip()}</td>' for cell in cells)
        html += '</tr>'

    return f'<table>{html}</table>'


class Handler(http.server.SimpleHTTPRequestHandler):
    config = b'{}'
    meshes = {}

    def do_GET(self):
        path = self.path.split('?')[0]
        folder, _, name = path.rpartition('/')

        if path == '/config.json':
            self.answer(self.config, 'application/json')
        elif folder == '/models' and name in self.meshes:
            self.answer(self.meshes[name], 'application/octet-stream')
        else:
            super().do_GET()

    def answer(self, body, kind):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.end_headers()
        self.wfile.write(body)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', default='lance2')
    parser.add_argument('--arena', default='ksc')
    parser.add_argument('--source', default='live')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--bridge-port', type=int, default=8765)
    arguments = parser.parse_args()
    Handler.meshes = {
        **models.robot_meshes(arguments.robot),
        **models.arena_mesh(arguments.arena)}
    Handler.config = json.dumps(
        {
            'robot': arguments.robot,
            'arena': arguments.arena,
            'models': sorted(Handler.meshes),
            'motion': models.motion(arguments.robot),
            'source': arguments.source,
            'bridge_port': arguments.bridge_port,
            'robots': json.loads(describe('robots')),
            'arenas': json.loads(describe('arenas')),
            'controls_html': table_to_html(describe('controls'))
        }
    ).encode()
    server = http.server.ThreadingHTTPServer(
        ('127.0.0.1', arguments.port),
        functools.partial(Handler, directory=HERE)
    )
    print(f'Mission control: http://localhost:{arguments.port}', flush=True)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
