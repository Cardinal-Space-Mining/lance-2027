"""The fitted constants point to sections of docs/calibration.md by name."""

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / 'docs/calibration.md'
READ = '*.json', '*.md', '*.py', '*.h', '*.cpp', '*.cu'


def headings():
    return re.findall(r'^#{2,4} (.+)$', PAGE.read_text(encoding='utf-8'), re.MULTILINE)


def anchor(heading):
    return re.sub(r'[^a-z0-9 -]', '', heading.lower()).replace(' ', '-')


class References(unittest.TestCase):
    def files(self, *patterns):
        for folder in ('lunasim', 'docs', 'tools', 'tests'):
            for pattern in patterns or READ:
                yield from (ROOT / folder).rglob(pattern)

    def test_links_lead_to_a_section(self):
        known, missing = {anchor(heading) for heading in headings()}, []
        for path in self.files():
            text = path.read_text(encoding='utf-8')
            wanted = set(re.findall(r'calibration\.md#([a-z0-9-]+)', text))
            if path == PAGE:
                wanted |= set(re.findall(r'\]\(#([a-z0-9-]+)\)', text))
            missing += [f'{path.relative_to(ROOT)}: {link}' for link in wanted - known]
        self.assertEqual(missing, [])

    def test_references_of_values_name_a_section(self):
        known, missing = tuple(headings()), []
        for path in self.files('*.json'):
            text = path.read_text(encoding='utf-8')
            names = re.findall(r'calibration\.md, ([A-Z][^"\n]*)', text)
            missing += [f'{path.name}: {name}' for name in names if not name.startswith(known)]
        self.assertEqual(missing, [])


if __name__ == '__main__':
    unittest.main()
