// Every number that arrives, by name, with its last minute. A plot names its
// numbers in pages.js: to show something new, add a name there. Nothing else.
//
//   /motors/states motors.0.velocity_rps
//   /control/state energy_used_wh

const KEEP_S = 60;

export class Telemetry {
    constructor(bridge) {
        this.bridge = bridge;
        this.newest = new Map(); // topic: { message, at }
        this.series = new Map(); // name: { times: [], values: [] }
        this.topics = new Set();
    }

    // Keeps the newest message of a topic.
    follow(topic, callback) {
        if (!this.topics.has(topic)) {
            this.topics.add(topic);
            this.bridge.on(topic, (message) => this.take(topic, message));
        }
        if (callback) this.bridge.on(topic, callback);
    }

    // Also keeps the history of one number in it.
    track(name) {
        if (this.series.has(name)) return this.series.get(name);
        const [topic, path] = name.split(' ');
        const history = { times: [], values: [], topic, path: path.split('.') };
        this.series.set(name, history);
        this.follow(topic);
        return history;
    }

    take(topic, message) {
        const at = performance.now() / 1000;
        this.newest.set(topic, { message, at });
        for (const history of this.series.values()) {
            if (history.topic !== topic) continue;
            const value = history.path.reduce(
                (part, key) => part?.[key],
                message,
            );
            if (value === undefined) continue;
            history.times.push(at);
            history.values.push(Number(value));
            while (history.times[0] < at - KEEP_S) {
                history.times.shift();
                history.values.shift();
            }
        }
    }

    get(topic) {
        return this.newest.get(topic)?.message;
    }
    ageOf(topic) {
        return (
            performance.now() / 1000 - (this.newest.get(topic)?.at ?? -Infinity)
        );
    }
}
