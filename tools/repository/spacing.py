"""Blank lines around control blocks, which clang-format and autopep8 can't do.

An `if`, `for`, `while`, `switch` or `try` stands apart from what surrounds it,
so that a function reads as a list of steps. It stays close to the lines above
only if they prepare what it tests or loops over:

    const Path* path = this->planner.path();
    if (!path)
    {
        return false;
    }

    this->follow(*path);

Used by tools/repository/format.py. Only ever adds blank lines. docs/design/style.md has
the whole rule.
"""
import re

CPP_BLOCK = re.compile(r'\s*(if|for|while|switch|do|try)\b')
CPP_GOES_ON = re.compile(
    r'\s*(\}|else\b|catch\b|case\b|default:|break;|continue;|\[\[fallthrough'
    r'|#|public:|protected:|private:|// clang-format on)'
)
PY_BLOCK = re.compile(r'\s*(if|for|while|try|with|match)\b.*')
PY_GOES_ON = re.compile(r'\s*(else|elif|except|finally|case)\b|\s*[)\]}]')
NAME = re.compile(r'[A-Za-z_]\w*')
COMMON_NAMES = {
    'this',
    'self',
    'const',
    'auto',
    'static_cast',
    'size_t',
    'int',
    'float',
    'double',
    'bool',
    'std',
    'if',
    'for',
    'while',
    'in',
    'not',
    'and',
    'or',
    'is',
    'None',
    'True',
    'False',
    'return',
    'true',
    'false',
    'nullptr'
}


def indent(line):
    return len(line) - len(line.lstrip())

def names(text):
    return set(NAME.findall(text)) - COMMON_NAMES

def prepares(above, header):
    """Whether the statement right above sets something that the block uses."""
    left, equals, _ = above.partition('=')
    declares = names(left) if equals else names(above)
    return bool(declares & names(header))


def statement_ending_at(lines, last):
    """The statement whose last line this is, as one text."""
    first = last
    while (
        first > 0
        and indent(lines[first]) > indent(lines[first - 1])
        and lines[first - 1].strip()
    ):
        first -= 1

    # Going up from a deeper line ends at the statement's first line; lines
    # that only close a bracket belong to what opened it
    while first > 0 and re.match(r'\s*[)\]}]', lines[first]):
        first -= 1

    return ' '.join(line.strip() for line in lines[first: last + 1])

def leading_comment(lines, at, marks):
    """First line of the comment right above `at`, or `at` itself."""
    while at > 0 and lines[at - 1].strip().startswith(marks):
        at -= 1

    return at

def protected(lines):
    """Lines to leave alone: macros, and what clang-format leaves alone."""
    off = False

    for line in lines:
        if 'clang-format off' in line:
            off = True

        yield off or line.rstrip().endswith('\\')
        if 'clang-format on' in line:
            off = False


def space_cpp(text):
    lines = text.split('\n')
    skip = list(protected(lines))
    wanted = set()  # blank lines go in front of these

    for at, line in enumerate(lines):
        if at == 0 or skip[at]:
            continue

        if CPP_BLOCK.match(line) and not line.rstrip().endswith(';'):
            top = leading_comment(lines, at, ('//', '/*', '*'))
            above = lines[top - 1].strip()
            header = ' '.join(lines[at: at + 5]).partition('{')[0]
            is_first = (
                not above or above.endswith(('{', ':')) or above.startswith('#')
            )
            is_end_of_do = lines[at - 1].strip().startswith('}')
            if (
                not is_first
                and not is_end_of_do
                and not prepares(statement_ending_at(lines, top - 1), header)
            ):
                wanted.add(top)

        if line.strip() == '}' and at + 1 < len(lines):
            opening = at - 1
            while opening > 0 and not (
                lines[opening].strip() == '{'
                and indent(lines[opening]) == indent(line)
            ):
                opening -= 1

            head = opening - 1
            while head > 0 and indent(lines[head]) > indent(line):
                head -= 1

            following = lines[at + 1]
            if (
                re.match(
                    r'\s*(if|else|for|while|switch|try|catch)\b', lines[head]
                )
                and following.strip()
                and not CPP_GOES_ON.match(following)
                and not CPP_BLOCK.match(following)
            ):
                wanted.add(at + 1)

    return '\n'.join(
        line
        for at, text_line in enumerate(lines)
        for line in ([''] if at in wanted else []) + [text_line]
    )


def code_lines(text):
    """Line numbers of Python code: not inside strings, not in brackets."""
    import io
    import tokenize

    starts = set()
    fresh = True

    for token in tokenize.generate_tokens(io.StringIO(text).readline):
        if token.type in (tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT):
            fresh = True
        elif token.type not in (tokenize.NL, tokenize.COMMENT) and fresh:
            starts.add(token.start[0] - 1)
            fresh = False

    return starts

def space_python(text):
    lines = text.split('\n')
    statements = sorted(code_lines(text))
    wanted = set()

    for number, at in enumerate(statements[1:], 1):
        line, above = lines[at], statements[number - 1]
        top = leading_comment(lines, at, ('#',))
        if not lines[top - 1].strip() or PY_GOES_ON.match(line):
            continue

        if lines[above].lstrip().startswith(('"""', "'''")):
            continue  # a docstring belongs to what follows

        # The statement before this one on the same level, if it was a block
        before = number - 1
        while before >= 0 and indent(lines[statements[before]]) > indent(line):
            before -= 1

        sibling = lines[statements[before]] if before >= 0 else ''
        if indent(sibling) < indent(line) or not sibling.strip():
            continue

        was_block = before != number - 1
        if was_block and not PY_BLOCK.fullmatch(line):
            wanted.add(top)
        elif PY_BLOCK.fullmatch(line) and not was_block:
            end = statements[number]
            header = (
                ' '.join(lines[at: statements[number + 1]])
                if number + 1 < len(statements)
                else line
            )
            if not prepares(' '.join(lines[above:end]), header):
                wanted.add(top)

    return '\n'.join(
        line
        for at, text_line in enumerate(lines)
        for line in ([''] if at in wanted else []) + [text_line]
    )


def space(text, suffix):
    if suffix in ('.cpp', '.hpp'):
        return space_cpp(text)
    if suffix == '.py':
        return space_python(text)

    return text
