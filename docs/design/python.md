# Python

Agreed with Sam on 1 January 2027. Layout by `pixi run format`: autopep8 with 80 columns, which leaves blank lines between functions alone, and our own pass for the ones around
control blocks.

```python
# Of slot 0. Slot 3 takes each of them plus 3
PORTS = {'dashboard': 8080, 'bridge': 8765, 'link': 7447}


def player_command(command, given):
    if 'recording' not in given:
        raise LaunchError(
            'source:=replay needs recording:=FILE. '
            '`pixi run data list` shows what there is')

    command.append(find_recording(given['recording']))

    if 'start' in given:
        command += ['--start-offset', given['start']]
    if given.get('loop') == 'yes':
        command.append('--loop')

    return command

def own_command(name, command, launch):
    """Programs that aren't ours, with the arguments they need."""
    ...


def start_node(entry):
    return Node(
        package=entry['package'],
        executable=entry['program'],
        parameters=[entry['values']],
        output='screen'
    )
```

| | |
| --- | --- |
| **Between functions** | One blank line if they serve the same purpose, two between groups. Like C++ |
| **Within a function** | Steps with a blank line between them; `if`, `for`, `while`, `with`, `try` stand apart, unless the line above prepares them ([style.md](style.md#space)) |
| **Quotes** | Single. Double where the text has an apostrophe |
| **Docstrings** | `"""`, if the name doesn't say it all. A script's first docstring shows how to call it |
| **Closing bracket** | At the end of the last line. On a line of its own for calls with many named arguments and for long tables. No comma before it |
| **Arguments** | `a=b`, without spaces |
| **Names** | `snake_case`, spelled out, with the unit: `took_s`. Constants `UPPER_CASE` at the top |
| **Type hints** | Where the type isn't obvious from the name |
| **Libraries** | The standard library, numpy, yaml. Something else is a discussion first |

**Functions** do one thing, as in C++. A comprehension that needs three lines or a second `for` is usually a loop. Scripts end with `main()` under `if __name__ == '__main__':`.

`sim/` came with its own layout (ruff, 100 columns) and keeps it until a file is rewritten anyway. Don't reformat it wholesale.
