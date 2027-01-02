import assert from 'node:assert/strict';
import test from 'node:test';

import { Patch } from './panels/reality/holes.js';
import {
    FILLED,
    HATCHED,
    SEEN,
    UNKNOWN,
    WIDE,
} from './panels/reality/layout.js';
import { Loop } from './panels/reality/robot.js';

const near = (actual, expected) =>
    actual.forEach((value, i) =>
        assert.ok(Math.abs(value - expected[i]) < 1e-9, `${actual}`),
    );

// Two wheels of 0.1 m, 1 m apart: two straight metres and one whole turn
test('a belt runs around its wheels and closes', () => {
    const loop = new Loop([
        [0, 0, 0.1],
        [1, 0, 0.1],
    ]);
    assert.ok(Math.abs(loop.length - (2 + 0.2 * Math.PI)) < 1e-9);
    const half = 0.1 * Math.PI;
    near(loop.at(half + 0.5).slice(0, 2), [0.5, 0.1]);
    near(loop.at(half + 1 + half / 2).slice(0, 2), [1.1, 0]);
    near(loop.at(loop.length + 0.2), loop.at(0.2));
});

test('ground that nobody saw never looks like ground that somebody did', () => {
    const patch = new Patch();
    patch.clear();
    const row = 40 * WIDE;
    for (let y = 30; y < 50; y++)
        for (let x = 20; x < 30; x++) patch.set(y * WIDE + x, 0.1, 5);
    patch.height[row + 25] = NaN; // a hole of one column
    patch.set(row + 24, 0.5, 5); // and a stray point
    patch.removeStrays();
    patch.fillHoles();

    assert.equal(patch.kind[row + 22], SEEN);
    assert.equal(patch.kind[row + 25], FILLED);
    assert.equal(patch.kind[row + 24], FILLED);
    assert.ok(Math.abs(patch.height[row + 24] - 0.1) < 1e-6);
    assert.equal(patch.kind[row + 36], HATCHED);
    assert.equal(patch.kind[row + 60], UNKNOWN);
});
