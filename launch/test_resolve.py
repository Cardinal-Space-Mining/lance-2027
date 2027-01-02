"""Every combination of choices has to give a launch that makes sense."""
import itertools

import pytest
import resolve

CONFIG = resolve.load('launch.yaml')
ALL = [
    dict(zip(CONFIG['choices'], values))
    for values in itertools.product(*CONFIG['choices'].values())
]


def names(**given):
    return {entry['name'] for entry in resolve.resolve(given)['programs']}


def test_every_combination_resolves():
    for given in ALL:
        plan = resolve.resolve({**given, 'recording': __file__})
        assert plan['programs'], given

def test_only_one_program_stands_for_the_motors():
    for source, expected in {
        'live': 'motors',
        'bench': 'motors',
        'sim': 'simulator',
        'replay': 'player',
    }.items():
        running = names(source=source, recording=__file__)
        assert (
            len(running & {'motors', 'simulator', 'player'}) == 1
            and expected in running
        )

def test_a_replay_never_commands_motors():
    assert 'control' not in names(source='replay', recording=__file__)

def test_the_link_runs_between_two_computers_only():
    assert 'link' not in names(role='all')
    assert 'link' in names(role='robot', source='live') & names(
        role='station', source='live')


@pytest.mark.parametrize(
    'wrong',
    [
        'robot:=lance1',
        'speed:=3',
        'robot',
        'replace:=autonomy=nowhere.py',
        'with:=nothing',
        'set:=perception=3',
        'set:=perceptoin.terrain.rock_step_m=1'
    ],
)
def test_mistakes_are_refused(wrong):
    with pytest.raises(resolve.LaunchError):
        resolve.resolve(resolve.parse([wrong]))

def test_the_last_word_on_a_value_wins(monkeypatch):
    tuning = {
        'all': {'control': {'a': 1, 'b': 1, 'c': 1, 'd': 1}},
        'lance3': {'control': {'b': 2, 'c': 2, 'd': 2}},
        'careful': {'control': {'c': 3, 'd': 3}}
    }
    load_file = resolve.load

    def load(name):
        folder, _, file = name.rpartition('/')
        if folder == 'tuning':
            return tuning.get(file.removesuffix('.yaml'), {})

        return load_file(name)

    monkeypatch.setattr(resolve, 'load', load)
    monkeypatch.setattr(resolve.Path, 'is_file', lambda path: True)
    merged = resolve.tuning_for(
        'lance3', {'with': 'careful', 'set': 'control.d=4'})
    assert merged['control'] == {'a': 1, 'b': 2, 'c': 3, 'd': 4}
