// Makes a smooth chunk of ground from columns with holes and stray points.

import { HATCH, HATCHED, FILLED, HOLE, SEEN, SKIRT, UNKNOWN, WIDE } from './layout.js';

const STRAY_M = 0.06; // that a stray point stands above what is around it
const LONG_AGO = -1e6;
const BESIDE = [-1, 1, -WIDE, WIDE];
const AROUND = [-2, -1, 0, 1, 2]
    .flatMap((y) => [-2, -1, 0, 1, 2].map((x) => y * WIDE + x))
    .filter(Boolean);

const isKnown = (height) => height === height; // NaN isn't

// A chunk with a margin around it, where the holes of its neighbours begin
export class Patch {
    constructor() {
        const size = WIDE * WIDE;
        this.height = new Float32Array(size);
        this.seenAt = new Float32Array(size);
        this.kind = new Uint8Array(size);
        this.isQueued = new Uint8Array(size);
        this.mean = new Float32Array(size);
        this.newest = new Float32Array(size);
    }

    clear() {
        this.height.fill(NaN);
        this.seenAt.fill(LONG_AGO);
        this.kind.fill(UNKNOWN);
    }

    set(index, height, seenAt) {
        this.height[index] = height;
        this.seenAt[index] = seenAt;
        this.kind[index] = SEEN;
    }

    // A column that stands out, with nothing beside it to hold it up
    removeStrays() {
        const { height } = this;
        const strays = [];

        for (let y = 2; y < WIDE - 2; y++) {
            for (let x = 2; x < WIDE - 2; x++) {
                const at = y * WIDE + x;
                const own = height[at];
                if (!BESIDE.some((step) => own - height[at + step] > STRAY_M))
                    continue;

                let known = 0;
                let beside = 0;
                for (const step of AROUND) {
                    const other = height[at + step];
                    known += isKnown(other);
                    beside += other > own - STRAY_M;
                }
                if (known > 4 && beside < 3) strays.push(at);
            }
        }

        for (const at of strays) {
            height[at] = NaN;
            this.kind[at] = UNKNOWN;
        }
    }

    // Outwards from the known ground, ring by ring, each column the mean of its
    // known neighbours
    fillHoles() {
        this.isQueued.fill(0);
        let ring = [];

        for (let at = WIDE; at < WIDE * (WIDE - 1); at++)
            if (
                !isKnown(this.height[at]) &&
                BESIDE.some((step) => isKnown(this.height[at + step]))
            )
                this.queue(ring, at);

        for (let reach = 1; reach <= SKIRT && ring.length; reach++) {
            for (const at of ring) this.average(at);

            const next = [];
            for (const at of ring) {
                this.height[at] = this.mean[at];
                this.seenAt[at] = this.newest[at];
                this.kind[at] =
                    reach <= HOLE ? FILLED : reach <= HATCH ? HATCHED : UNKNOWN;
            }
            for (const at of ring)
                for (const step of BESIDE) this.queue(next, at + step);
            ring = next;
        }
    }

    queue(ring, at) {
        const x = at % WIDE;
        const isInside =
            x > 0 && x < WIDE - 1 && at >= WIDE && at < WIDE * (WIDE - 1);
        if (!isInside || this.isQueued[at] || isKnown(this.height[at])) return;

        this.isQueued[at] = 1;
        ring.push(at);
    }

    average(at) {
        let total = 0;
        let count = 0;
        let newest = LONG_AGO;

        for (const step of BESIDE) {
            const height = this.height[at + step];
            if (!isKnown(height)) continue;
            total += height;
            count++;
            newest = Math.max(newest, this.seenAt[at + step]);
        }

        this.mean[at] = total / count;
        this.newest[at] = newest;
    }
}
