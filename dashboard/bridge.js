// Live data: listens to foxglove_bridge, decodes ROS messages by the definition
// that the bridge sends along, and connects again by itself. Ported from
// csm-dev's notebook/2026-12-reality-view.

const NUMBERS = {
    bool: [1, 'getUint8', Uint8Array],
    byte: [1, 'getUint8', Uint8Array],
    char: [1, 'getUint8', Uint8Array],
    int8: [1, 'getInt8', Int8Array],
    uint8: [1, 'getUint8', Uint8Array],
    int16: [2, 'getInt16', Int16Array],
    uint16: [2, 'getUint16', Uint16Array],
    int32: [4, 'getInt32', Int32Array],
    uint32: [4, 'getUint32', Uint32Array],
    int64: [8, 'getBigInt64', BigInt64Array],
    uint64: [8, 'getBigUint64', BigUint64Array],
    float32: [4, 'getFloat32', Float32Array],
    float64: [8, 'getFloat64', Float64Array],
};
const short = (type) => type.replace('/msg/', '/');

// A message definition with those of the messages in it, as
// { root, types: { type: [[field, type, count]] } }. Count: undefined for one
// value, a number for a fixed array, -1 for a list with its length in front.
export function parseDefinition(name, text) {
    const types = {};
    text.split(/^=+$/m).forEach((part, index) => {
        let own = short(name);
        const fields = [];
        for (const raw of part.split('\n')) {
            const line = raw.replace(/#.*/, '').trim();
            if (!line) continue;
            if (index && line.startsWith('MSG:')) {
                own = short(line.slice(4).trim());
                continue;
            }
            const match = line.match(
                /^([\w/]+)(?:<=\d+)?(\[(<=)?(\d*)\])?\s+(\w+)\s*(=)?/,
            );
            if (!match || match[6]) continue; // an = makes it a constant
            let type = match[1];
            if (
                !(type in NUMBERS) &&
                type !== 'string' &&
                !type.includes('/')
            ) {
                type =
                    type === 'Header'
                        ? 'std_msgs/Header'
                        : `${own.split('/')[0]}/${type}`;
            }
            const isFixed = match[4] && !match[3];
            fields.push([
                match[5],
                short(type),
                match[2] === undefined
                    ? undefined
                    : isFixed
                      ? Number(match[4])
                      : -1,
            ]);
        }
        types[own] = fields;
    });
    return { root: short(name), types };
}

// `body` is the message after its 4 byte header, in a buffer of its own: lists
// of numbers are views into it, not copies.
export function decode({ root, types }, body) {
    const view = new DataView(body);
    let at = 0;
    const align = (size) => {
        at = (at + size - 1) & -size;
    };
    const length = () => {
        align(4);
        const count = view.getUint32(at, true);
        at += 4;
        return count;
    };

    const one = (type) => {
        if (type in NUMBERS) {
            const [size, get] = NUMBERS[type];
            align(size);
            const value = view[get](at, true);
            at += size;
            return value;
        }
        if (type === 'string') {
            const count = length();
            const text = new TextDecoder().decode(
                new Uint8Array(body, at, Math.max(0, count - 1)),
            );
            at += count;
            return text;
        }
        if (!types[type]) throw new Error(`no definition of ${type}`);
        const message = {};
        for (const [field, kind, count] of types[type])
            message[field] =
                count === undefined ? one(kind) : many(kind, count);
        return message;
    };
    const many = (type, fixed) => {
        const count = fixed < 0 ? length() : fixed;
        if (type in NUMBERS) {
            const [size, , List] = NUMBERS[type];
            if (count) align(size);
            const list = new List(body, count ? at : 0, count);
            at += count * size;
            return list;
        }
        return Array.from({ length: count }, () => one(type));
    };
    return one(root);
}

export class Bridge {
    constructor(url) {
        this.url = url;
        this.isOpen = false;
        this.listeners = new Map(); // topic: [callback]
        this.channels = new Map(); // channel id: channel
        this.subscribed = new Map(); // subscription id: { channel, topic, definition }
        this.nextId = 1;
        this.connect();
    }

    // Calls back with every message on the topic, as soon as somebody sends it.
    on(topic, callback) {
        if (!this.listeners.has(topic)) this.listeners.set(topic, []);
        this.listeners.get(topic).push(callback);
        this.subscribe();
    }

    connect() {
        this.socket = new WebSocket(this.url, ['foxglove.sdk.v1']);
        this.socket.binaryType = 'arraybuffer';
        this.socket.onopen = () => {
            this.isOpen = true;
        };
        this.socket.onclose = () => {
            this.isOpen = false;
            this.channels.clear();
            this.subscribed.clear();
            setTimeout(() => this.connect(), 1000);
        };
        this.socket.onmessage = (event) => {
            if (typeof event.data === 'string')
                this.takeNews(JSON.parse(event.data));
            else this.takeMessage(event.data);
        };
    }

    takeNews(news) {
        if (news.op === 'advertise') {
            for (const channel of news.channels)
                this.channels.set(channel.id, channel);
            this.subscribe();
        } else if (news.op === 'unadvertise') {
            for (const id of news.channelIds) {
                this.channels.delete(id);
                for (const [key, value] of this.subscribed)
                    if (value.channel === id) this.subscribed.delete(key);
            }
        }
    }

    subscribe() {
        if (this.socket.readyState !== 1) return;
        const held = new Set(
            [...this.subscribed.values()].map((value) => value.channel),
        );
        const subscriptions = [];
        for (const channel of this.channels.values()) {
            if (
                held.has(channel.id) ||
                !this.listeners.has(channel.topic) ||
                channel.encoding !== 'cdr'
            )
                continue;
            const id = this.nextId++;
            this.subscribed.set(id, {
                channel: channel.id,
                topic: channel.topic,
                definition: parseDefinition(channel.schemaName, channel.schema),
            });
            subscriptions.push({ id, channelId: channel.id });
        }
        if (subscriptions.length)
            this.socket.send(
                JSON.stringify({ op: 'subscribe', subscriptions }),
            );
    }

    takeMessage(buffer) {
        const view = new DataView(buffer);
        if (view.getUint8(0) !== 1) return; // 1: a message, with 13 bytes in front
        const subscription = this.subscribed.get(view.getUint32(1, true));
        if (!subscription) return;
        const message = decode(subscription.definition, buffer.slice(17));
        for (const callback of this.listeners.get(subscription.topic))
            callback(message);
    }
}
