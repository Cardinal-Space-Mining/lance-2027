import assert from 'node:assert/strict';
import test from 'node:test';

import { decode, parseDefinition } from './bridge.js';

// Padding, fixed arrays, lists, constants and nested messages, as ROS sends them
test('decodes a message by its definition', () => {
    const definition = parseDefinition(
        'lance_msgs/msg/Example',
        `
uint8 LIMIT = 4   # a constant isn't a field
uint8 mode
Part[2] parts
int16[] heights
string reason
================================================================================
MSG: lance_msgs/Part
float32 speed
bool is_on
`,
    );
    const body = new ArrayBuffer(44),
        view = new DataView(body);
    view.setUint8(0, 2);
    view.setFloat32(4, 1.5, true);
    view.setUint8(8, 1);
    view.setFloat32(12, -2, true);
    view.setUint8(16, 0);
    view.setUint32(20, 3, true);
    [-5, 6, 7].forEach((value, index) =>
        view.setInt16(24 + 2 * index, value, true),
    );
    view.setUint32(32, 3, true);
    [111, 107, 0].forEach((value, index) => view.setUint8(36 + index, value));

    const message = decode(definition, body);
    assert.equal(message.mode, 2);
    assert.deepEqual(message.parts, [
        { speed: 1.5, is_on: 1 },
        { speed: -2, is_on: 0 },
    ]);
    assert.deepEqual([...message.heights], [-5, 6, 7]);
    assert.equal(message.reason, 'ok');
    assert.equal('LIMIT' in message, false);
});
