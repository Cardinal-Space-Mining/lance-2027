"""Serves the dashboard at http://localhost:8080, with what the code knows about
the robots, arenas and controls as /config.json. Standard library only."""
import argparse
import functools
import http.server
import json
import subprocess
from pathlib import Path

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

    def do_GET(self):
        if self.path.split('?')[0] == '/config.json':
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(self.config)
            return

        super().do_GET()

    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', default='lance2')
    parser.add_argument('--source', default='live')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--bridge-port', type=int, default=8765)
    arguments = parser.parse_args()
    Handler.config = json.dumps(
        {
            'robot': arguments.robot,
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
