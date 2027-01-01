"""What the live window makes heard, without playing it."""

import copy
import json
import math
import os
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from lunasim.sim.arena import Arena
from lunasim.sim.mechanism import Tools
from lunasim.viewer.sound import cues, player, synth

DT = 0.05


def drive(a, listener, steps, *command):
    """What was heard over some steps: {name: loudest} and the knocks."""
    loudest, knocks = {}, []
    for _ in range(steps):
        blocked = a.step(*command)
        lasting, struck = listener.observe(a, DT, blocked)
        for name, (loudness, _) in lasting.items():
            loudest[name] = max(loudness, loudest.get(name, 0.0))
        knocks += struck
    return loudest, [name for name, _ in knocks]


class ListenerTest(unittest.TestCase):
    def test_standing_still_is_silent(self):
        a = Arena(7, 0, [])
        self.assertEqual(drive(a, cues.Listener(a), 20, 0, 0), ({}, []))

    def test_driving_and_turning(self):
        a = Arena(7, 0, [])
        listener = cues.Listener(a)
        slow, _ = drive(a, listener, 20, 0.1, 0.1)
        fast, _ = drive(a, listener, 20, 0.4, 0.4)
        for name in ('track_left', 'track_right', 'shoes_left', 'soil'):
            self.assertGreater(fast[name], slow[name])
        self.assertNotIn('chain', fast)
        turning, knocks = drive(a, listener, 20, -0.2, 0.2)
        self.assertIn('soil', turning)
        self.assertEqual(knocks, [])

    def test_digging_then_unloading(self):
        a = Arena(7, 0, [])
        listener = cues.Listener(a)
        heard, _ = drive(a, listener, 100, 0.05, 0.05, 0.09)
        for name in ('chain', 'scoops', 'dig', 'patter', 'lift'):
            self.assertIn(name, heard)
        self.assertNotIn('belt', heard)
        a.hopper = 30.0
        heard, knocks = drive(a, listener, 160, 0, 0, Tools(0.12, 0, 160))
        self.assertIn('belt', heard)
        self.assertIn('pour', heard)
        self.assertIn('door', knocks)

    def test_a_wall_is_hit_once_and_then_leant_on(self):
        a = Arena(7, 0, [])
        a.pose[:] = 1.0, 3.65, math.pi
        listener = cues.Listener(a)
        _, knocks = drive(a, listener, 80, 0.4, 0.4)
        self.assertEqual(knocks.count('hit_wall'), 1)

    def test_contacts_knock_as_hard_as_they_stop_the_robot(self):
        a = Arena(7, 0, [])
        for contact, name in (('rock', 'hit_rock'), ('column', 'hit_structure')):
            loudness = []
            for speed in (0.1, 0.4):
                listener = cues.Listener(a)
                listener.velocity, a.contact = np.array([speed, 0.0]), contact
                listener.measured = np.zeros(2)
                ((heard, loud),) = listener.contact(a, DT, True)
                self.assertEqual(heard, name)
                loudness.append(loud)
            self.assertLess(*loudness)

    def test_stall_cutoff_torn_scoop_and_jolt(self):
        a = Arena(7, 0, [])
        a.step(0, 0)
        listener = cues.Listener(a)
        listener.elapsed_s = 10.0
        a.ladder.load.stalled = a.power.chain.tripped = True
        a.ladder.torn[3] = True
        a.chassis.vertical_accel = 4.0
        _, knocks = listener.observe(a, DT)
        self.assertEqual({name for name, _ in knocks}, {'stall', 'cutoff', 'torn', 'jolt'})
        _, knocks = listener.observe(a, DT)
        self.assertEqual(knocks, [])

    def test_stones(self):
        a = Arena(7, 0, [], stones='ksc')
        a.step(0, 0)
        listener = cues.Listener(a)
        a.stones.hits += 1
        a.stones.where[1] = cues.IN_HOPPER
        a.ladder.caught[4] = True
        _, knocks = listener.observe(a, DT)
        self.assertEqual([name for name, _ in knocks], ['caught', 'stone', 'aboard'])

    def test_listening_changes_nothing(self):
        plain, heard = Arena(7, 0, []), Arena(7, 0, [])
        listener = cues.Listener(heard)
        for _ in range(30):
            for a in (plain, heard):
                a.step(0.1, 0.12, 0.08)
            listener.observe(heard, DT)
        np.testing.assert_array_equal(plain.z, heard.z)
        np.testing.assert_array_equal(plain.pose, heard.pose)


class SynthTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.made = synth.Synth()

    def setUp(self):
        self.made.hear({})
        self.made.ringing = []
        self.play(1.0)

    def play(self, seconds):
        count = math.ceil(seconds * synth.RATE / synth.BLOCK)
        return np.concatenate([self.made.block() for _ in range(count)])

    def test_silence_is_silent(self):
        self.assertEqual(abs(self.play(0.2)).max(), 0.0)

    def test_everything_the_listener_names_can_be_heard(self):
        for name in (*synth.MOTORS, *synth.LOOPS, *synth.BEATS):
            self.made.hear({name: (1.0, 20.0)})
            self.assertGreater(self.play(0.3).std(), 0.003, name)
            self.made.hear({})
            self.play(1.0)
        for name in synth.STRUCK:
            self.made.hear({}, [(name, 1.0)])
            self.assertGreater(abs(self.play(0.1)).max(), 0.1, name)

    def test_all_at_once_stays_in_range(self):
        names = (*synth.MOTORS, *synth.LOOPS, *synth.BEATS)
        self.made.hear({name: (1.0, 90.0) for name in names}, [(k, 1.0) for k in synth.STRUCK])
        sound = self.play(0.5)
        self.assertLessEqual(abs(sound).max(), 1.0)
        self.assertEqual(len(synth.pcm(sound)), 4 * len(sound))

    def test_volume(self):
        self.made.hear({'soil': (1.0, 0.0)})
        lower = copy.deepcopy(self.made)
        lower.volume_wanted = 0.3
        loud = self.play(0.5)
        quiet = np.concatenate([lower.block() for _ in range(len(loud) // synth.BLOCK)])
        # The first block turns it down without a click.
        np.testing.assert_allclose(quiet[synth.BLOCK :], 0.3 * loud[synth.BLOCK :])


class SoundTest(unittest.TestCase):
    def test_off_starts_nothing(self):
        with patch.object(player.subprocess, 'Popen') as started:
            sound = player.Sound(0)
            sound.hear({'soil': (1.0, 0.0)}, [])
            sound.quiet()
        started.assert_not_called()

    def test_no_player_is_said_once(self):
        with patch.object(player, 'commands', return_value=[]), patch('builtins.print') as said:
            sound = player.Sound(60)
            for _ in range(3):
                sound.hear({}, [])
        said.assert_called_once()

    def test_a_player_that_stopped_is_no_reason_to_stop(self):
        read, write = os.pipe()
        os.close(read)
        with os.fdopen(write, 'wb') as pipe, patch('builtins.print') as said:
            sound = player.Sound(60)
            sound.process = SimpleNamespace(stdin=pipe, wait=lambda timeout: 0)
            sound.hear({}, [])
            sound.hear({}, [])
        said.assert_called_once()
        self.assertIsNone(sound.process)

    def test_news_reaches_the_synth(self):
        read, write = os.pipe()
        made, played = synth.Synth(), []
        with os.fdopen(write, 'wb') as pipe:
            sound = player.Sound(30)
            sound.process = SimpleNamespace(stdin=pipe)
            sound.hear({'chain': (np.float64(0.5), 175.0)}, [('hit_wall', np.float64(1.0))])
        player.run(player.News(read), SimpleNamespace(write=played.append), made)
        os.close(read)
        self.assertEqual(made.wanted['chain'], (0.5, 175.0))
        self.assertEqual(made.volume, 0.3)
        self.assertGreater(abs(np.frombuffer(played[0], '<i2')).max(), 0)

    def test_a_line_is_written_whole(self):
        names = (*synth.MOTORS, *synth.LOOPS, *synth.BEATS)
        news = dict(
            volume=0.6,
            lasting={name: [0.1234, 1234.5678] for name in names},
            knocks=[[name, 0.123] for name in synth.STRUCK],
        )
        self.assertLess(len(json.dumps(news)), 4096)  # Linux's PIPE_BUF


if __name__ == '__main__':
    unittest.main()
