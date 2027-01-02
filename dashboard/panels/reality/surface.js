// The ground, from perception's surface patches (msgs/msg/SurfacePatch.msg), and
// over it what the robot thinks of it (TerrainGrid.msg).

import * as THREE from '../../vendor/three/three.module.js';
import { now } from './history.js';
import { Patch } from './holes.js';
import {
    ACROSS,
    AREA,
    HATCHED,
    PLAN_CELL_M,
    PLAN_CELLS,
    SIDE,
    SKIRT,
    SLOTS,
    WIDE,
} from './layout.js';
import { groundMaterials } from './surface_material.js';

const HEIGHT_UNKNOWN = -32768;
const COST_UNKNOWN = 255;
const KIND_ROCK = 1,
    KIND_CRATER = 2,
    KIND_STEEP = 4;
const LONG_AGO = -1e6;

const within = (value) => value & (SIDE - 1);
const slotOf = (x, y) => (y & (ACROSS - 1)) * ACROSS + (x & (ACROSS - 1));

export class Surface {
    constructor(parent) {
        const size = SLOTS * AREA;
        this.height = new Float32Array(size).fill(NaN);
        this.seenAt = new Float32Array(size);
        this.listedIn = new Uint32Array(size);
        this.round = 0;
        this.owner = Array(SLOTS).fill(null); // which chunk [x, y] a slot holds
        this.changed = new Set();
        this.drawn = new Set();
        this.patch = new Patch();
        this.cell = 0.02;

        this.texels = new Float32Array(4 * size);
        this.ground = new THREE.DataArrayTexture(this.texels, SIDE, SIDE, SLOTS);
        this.ground.type = THREE.FloatType;
        this.ground.needsUpdate = true;
        this.plan = new THREE.DataTexture(
            new Float32Array(2 * PLAN_CELLS * PLAN_CELLS),
            PLAN_CELLS,
            PLAN_CELLS,
            THREE.RGFormat,
            THREE.FloatType,
        );
        this.plan.needsUpdate = true;
        this.uniforms = {
            ground: { value: this.ground },
            plan: { value: this.plan },
            planFromHere: { value: new THREE.Matrix3() },
            cell: { value: this.cell },
            now: { value: 0 },
            layer: { value: 0 },
            top: { value: 1e9 }, // higher than this is cut off: walls, people
            arena: { value: new THREE.Vector4() }, // none yet
        };
        this.addMesh(parent);
    }

    addMesh(parent) {
        const flat = new THREE.PlaneGeometry(SIDE, SIDE, SIDE, SIDE);
        flat.translate(SIDE / 2, SIDE / 2, 0);

        this.geometry = new THREE.InstancedBufferGeometry();
        this.geometry.index = flat.index;
        this.geometry.attributes = { ...flat.attributes };
        this.chunks = new THREE.InstancedBufferAttribute(
            new Float32Array(2 * SLOTS),
            2,
        );
        this.geometry.setAttribute('chunk', this.chunks);
        this.geometry.instanceCount = 0;

        const { looks, shadow } = groundMaterials(this.uniforms);
        const mesh = new THREE.Mesh(this.geometry, looks);
        mesh.customDepthMaterial = shadow;
        mesh.castShadow = mesh.receiveShadow = true;
        mesh.frustumCulled = false;
        parent.add(mesh);
    }

    clear() {
        this.owner.fill(null);
        this.height.fill(NaN);
        this.changed.clear();
        this.drawn.clear();
        this.geometry.instanceCount = 0;
    }

    // --- What comes in ---

    take(message) {
        const { x, y, height_mm: heights, is_complete: isComplete } = message;
        const time = now();
        this.cell = this.uniforms.cell.value = message.resolution_m;
        this.round += isComplete;

        for (let i = 0; i < x.length; i++) {
            const [chunkX, chunkY] = [x[i] >> 6, y[i] >> 6];
            const at =
                this.claim(chunkX, chunkY) * AREA +
                within(y[i]) * SIDE +
                within(x[i]);
            const height =
                heights[i] === HEIGHT_UNKNOWN ? NaN : heights[i] / 1000;
            const before = this.height[at];
            if (isComplete) {
                this.listedIn[at] = this.round;
                if (height === before) continue;
            }

            // What was there before this page looked is old, for all it knows
            this.height[at] = height;
            this.seenAt[at] =
                isComplete && before !== before ? LONG_AGO : time;
            this.touch(chunkX, chunkY, within(x[i]), within(y[i]));
        }

        if (isComplete) this.dropUnlisted();
    }

    // Not among all columns that there are: a patch was missed
    dropUnlisted() {
        this.owner.forEach((owner, slot) => {
            if (!owner) return;
            for (let i = 0; i < AREA; i++) {
                const at = slot * AREA + i;
                const isGone =
                    this.height[at] === this.height[at] &&
                    this.listedIn[at] !== this.round;
                if (!isGone) continue;
                this.height[at] = NaN;
                this.touch(...owner, i % SIDE, Math.floor(i / SIDE));
            }
        });
    }

    // The slot for a chunk, emptied first if another one was there
    claim(x, y) {
        const slot = slotOf(x, y);
        const owner = this.owner[slot];
        if (!owner || owner[0] !== x || owner[1] !== y) {
            this.owner[slot] = [x, y];
            this.height.fill(NaN, slot * AREA, (slot + 1) * AREA);
            this.changed.add(slot);
        }

        return slot;
    }

    find(x, y) {
        const slot = slotOf(x, y);
        const owner = this.owner[slot];
        return owner && owner[0] === x && owner[1] === y ? slot : -1;
    }

    // This chunk has to be made again, and those next to it whose holes reach here
    touch(chunkX, chunkY, x, y) {
        const from = (at) => (at < SKIRT ? -1 : 0);
        const to = (at) => (at >= SIDE - SKIRT ? 1 : 0);
        for (let j = from(y); j <= to(y); j++)
            for (let i = from(x); i <= to(x); i++)
                this.changed.add(this.claim(chunkX + i, chunkY + j));
    }

    // What the robot drives by, in its own odometry's frame (planFromHere leads
    // there): 0 to 1 is a cost, above that it is blocked
    cover(grid) {
        const data = this.plan.image.data;
        data.fill(0);
        const first = [grid.origin_x_m, grid.origin_y_m].map((origin) =>
            Math.round(origin / PLAN_CELL_M),
        );

        for (let i = 0; i < grid.cost.length; i++) {
            if (grid.cost[i] === COST_UNKNOWN) continue;
            const x = first[0] + (i % grid.width);
            const y = first[1] + Math.floor(i / grid.width);
            const at =
                2 *
                ((y & (PLAN_CELLS - 1)) * PLAN_CELLS + (x & (PLAN_CELLS - 1)));
            const kind = grid.kind[i];
            data[at] =
                kind & KIND_ROCK
                    ? 2
                    : kind & KIND_CRATER
                      ? 3
                      : kind & KIND_STEEP
                        ? 4
                        : grid.cost[i] / 254;
            data[at + 1] = 1;
        }

        this.plan.needsUpdate = true;
    }

    // --- What goes to the graphics card ---

    refresh() {
        if (!this.changed.size) return;

        for (const slot of this.changed) {
            if (this.make(slot)) this.drawn.add(slot);
            else this.drawn.delete(slot);
            this.ground.addLayerUpdate(slot);
        }
        this.changed.clear();
        this.ground.needsUpdate = true;

        let count = 0;
        for (const slot of this.drawn) {
            const [x, y] = this.owner[slot];
            this.chunks.array.set([x * SIDE, y * SIDE], 2 * count++);
        }
        this.chunks.needsUpdate = true;
        this.geometry.instanceCount = count;
    }

    // Returns whether there is anything to draw in this chunk
    make(slot) {
        const { patch } = this;
        const [chunkX, chunkY] = this.owner[slot];
        patch.clear();
        for (let j = -1; j <= 1; j++)
            for (let i = -1; i <= 1; i++)
                this.copyInto(patch, this.find(chunkX + i, chunkY + j), i, j);
        patch.removeStrays();
        patch.fillHoles();

        let isAnything = false;
        let to = 4 * slot * AREA;
        for (let y = 0; y < SIDE; y++) {
            for (let x = 0; x < SIDE; x++, to += 4) {
                const at = (y + SKIRT) * WIDE + x + SKIRT;
                const height = patch.height[at];
                this.texels[to] = height === height ? height : 0;
                this.texels[to + 1] = patch.seenAt[at];
                this.texels[to + 2] = patch.kind[at];
                isAnything ||= patch.kind[at] > 0;
            }
        }

        return isAnything;
    }

    // The part of a neighbour (i, j) that the margin shows, or all of the middle
    copyInto(patch, slot, i, j) {
        if (slot < 0) return;
        const range = (side) =>
            side < 0 ? [SIDE - SKIRT, SIDE] : side > 0 ? [0, SKIRT] : [0, SIDE];
        const [x0, x1] = range(i);
        const [y0, y1] = range(j);

        for (let y = y0; y < y1; y++) {
            for (let x = x0; x < x1; x++) {
                const at = slot * AREA + y * SIDE + x;
                const height = this.height[at];
                if (height !== height) continue;
                const to =
                    (y + j * SIDE + SKIRT) * WIDE + x + i * SIDE + SKIRT;
                patch.set(to, height, this.seenAt[at]);
            }
        }
    }

    // The ground's height at a place in the odometry's frame, NaN if unknown
    heightAt(x, y) {
        const [a, b] = [Math.floor(x / this.cell), Math.floor(y / this.cell)];
        const slot = this.find(a >> 6, b >> 6);
        if (slot < 0) return NaN;
        const at = 4 * (slot * AREA + within(b) * SIDE + within(a));
        const kind = this.texels[at + 2];
        return kind && kind !== HATCHED ? this.texels[at] : NaN;
    }
}
