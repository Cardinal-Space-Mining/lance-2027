"""Plays the synth's sound. It runs in a process of its own, fed one short line
of JSON per physics step: drawing a slow frame or a heavy dig must not make the
sound stutter. That process hands the samples to whichever of the system's
players it finds, so there is no package to install."""

import json
import os
import select
import shutil
import signal
import subprocess
import sys
import time

from .synth import RATE, Synth, pcm

SILENCE_AFTER_S = 0.4  # without news (a scene loading, a stopped window)
PIPE_BYTES = 4096  # 21 ms: what waits in the pipe is delay
LATENCY_MS = 40
MOST_STEPS = 4  # whose knocks play at once, as the live window catches up
# Commands that play raw samples from their input, best first.
PLAYERS = (
    ('pacat', '--raw', '--format=s16le', f'--rate={RATE}', '--channels=2',
     f'--latency-msec={LATENCY_MS}', '--client-name=LunaSIM'),
    ('pw-cat', '-p', '--raw', '--format=s16', f'--rate={RATE}', '--channels=2',
     f'--latency={LATENCY_MS}ms', '--media-role=Game', '-'),
    ('aplay', '-q', '-t', 'raw', '-f', 'S16_LE', f'-r{RATE}', '-c2',
     f'--buffer-time={1000 * LATENCY_MS}'),
    ('play', '-q', '-t', 'raw', '-e', 'signed', '-b', '16', '-L', '-r', str(RATE), '-c', '2', '-'),
)  # fmt: skip
INSTALL_HINT = 'Ubuntu: `sudo apt install pipewire-bin` or `alsa-utils`; macOS: `brew install sox`'


def commands():
    """Those of PLAYERS on this machine."""
    return [words for words in PLAYERS if shutil.which(words[0])]


class Sound:
    """The live window's end. Nothing here waits, and without a way to play
    sound every call does nothing. volume is a percentage."""

    def __init__(self, volume):
        self.volume, self.process, self.failed = volume, None, False
        self.silent = True

    def set_volume(self, volume):
        self.volume = volume
        if volume and not self.process:
            self.failed = False  # asked for again: try again
        elif not volume:
            self.quiet()

    def hear(self, lasting, knocks):
        """What a step sounded like, from cues.Listener."""
        if self.volume and (self.process or self.start()):
            lasting = {name: [round(float(v), 4) for v in sound] for name, sound in lasting.items()}
            knocks = [[name, round(float(loudness), 3)] for name, loudness in knocks]
            self.send(volume=self.volume / 100, lasting=lasting, knocks=knocks)
            self.silent = False

    def quiet(self):
        """Nothing is running: let everything fade."""
        if not self.silent:
            self.silent = True
            self.send(lasting={}, knocks=[])

    def start(self):
        if self.failed:
            return False
        if not commands():
            return self.fail(f'nothing to play it with. {INSTALL_HINT}')
        try:
            self.process = subprocess.Popen(
                [sys.executable, '-m', 'lunasim.viewer.sound.player'],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
            )
        except OSError as error:
            return self.fail(error)
        os.set_blocking(self.process.stdin.fileno(), False)
        return True

    def send(self, **news):
        if not self.process:
            return
        try:
            # Shorter than PIPE_BUF, so a line is written whole or not at all.
            os.write(self.process.stdin.fileno(), (json.dumps(news) + '\n').encode())
        except BlockingIOError:
            pass  # it is still starting, or behind: this step goes unheard
        except OSError:
            self.close()
            self.fail('the player stopped')

    def fail(self, why):
        self.failed = True
        print(f'lunasim live: no sound ({why})', file=sys.stderr)
        return False

    def close(self):
        """The player ends when its input does."""
        process, self.process = self.process, None
        if process:
            process.stdin.close()
            try:
                process.wait(1.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


# --- The player's process -----------------------------------------------------


class News:
    """Lines from the live window, without waiting for them."""

    def __init__(self, stream):
        self.stream, self.rest, self.open = stream, b'', True
        os.set_blocking(stream, False)

    def read(self):
        """The messages that have come since the last call."""
        while self.open and select.select([self.stream], [], [], 0)[0]:
            data = os.read(self.stream, 65536)
            self.open = bool(data)
            self.rest += data
        *lines, self.rest = self.rest.split(b'\n')
        return [json.loads(line) for line in lines]


def run(news, out, synth):
    """Play until the live window closes our input. out blocks when it is full,
    which sets the pace."""
    heard = time.monotonic()
    while news.open:
        messages = news.read()
        if messages:
            heard = time.monotonic()
            synth.volume_wanted = messages[-1].get('volume', synth.volume_wanted)
            knocks = [knock for message in messages[-MOST_STEPS:] for knock in message['knocks']]
            synth.hear(messages[-1]['lasting'], knocks)
        elif time.monotonic() - heard > SILENCE_AFTER_S:
            synth.hear({})
        out.write(pcm(synth.block()))


def main():
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the live window ends us
    news, synth = News(sys.stdin.fileno()), Synth()
    for words in commands():
        play(words, news, synth)
        if not news.open:
            return
    sys.exit(1)  # none of them works; the live window finds us gone


def play(words, news, synth):
    """Run one of PLAYERS until our input closes or it stops."""
    player = subprocess.Popen(
        words, stdin=subprocess.PIPE, bufsize=0, pipesize=PIPE_BYTES, start_new_session=True
    )
    try:
        run(news, player.stdin, synth)
    except BrokenPipeError:
        pass
    finally:
        player.terminate()
        player.wait()


if __name__ == '__main__':
    main()
