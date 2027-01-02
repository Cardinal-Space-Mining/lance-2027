// The robot from its CAD, with tracks, scoops and hopper where the motors say that
// they are. Without a CAD (LANCE-3) it is boxes of its outline.

import * as THREE from '../../vendor/three/three.module.js';
import { History } from './history.js';
import { loadMesh } from './models.js';

const TURN = 2 * Math.PI;
const PARTS = ['base', 'hopper', 'shoe', 'flat', 'scoop'];
const LEFT = 0,
    RIGHT = 1,
    TRENCHER = 2,
    LIFT = 4;
const STALLED = 0xaa1500;

const modulo = (a, b) => ((a % b) + b) % b;
const mix = (a, b, share) => a + (b - a) * share;

// A belt around wheels [x, z, radius], in the order in which it runs over them. It
// goes round an arc of each wheel, then straight on to the next.
export class Loop {
    constructor(wheels) {
        const next = (i) => wheels[(i + 1) % wheels.length];
        const spans = wheels.map(([x, z, radius], i) => {
            const [toX, toZ, toRadius] = next(i);
            const [dx, dz, dr] = [toX - x, toZ - z, toRadius - radius];
            const apart = Math.hypot(dx, dz);
            return {
                leaves: Math.atan2(dz, dx) + Math.acos(-dr / apart),
                length: Math.sqrt(apart * apart - dr * dr),
            };
        });

        this.pieces = [];
        this.length = 0;
        wheels.forEach(([x, z, radius], i) => {
            const arrives = spans.at(i - 1).leaves;
            const { leaves, length } = spans[i];
            const arc = modulo(arrives - leaves, TURN) * radius;
            const wheel = { x, z, radius };
            this.add({ ...wheel, angle: arrives, isArc: true }, arc);
            this.add({ ...wheel, angle: leaves, isArc: false }, length);
        });
    }

    add(piece, length) {
        this.pieces.push({ ...piece, from: this.length });
        this.length += length;
    }

    // [x, z, which way is out] so far along the belt
    at(distance) {
        const along = modulo(distance, this.length);
        const { x, z, radius, angle, isArc, from } = this.pieces.findLast(
            (piece) => piece.from <= along,
        );
        const offset = along - from;
        const out = isArc ? angle - offset / radius : angle;
        const straight = isArc ? 0 : offset;
        return [
            x + radius * Math.cos(out) + straight * Math.sin(out),
            z + radius * Math.sin(out) - straight * Math.cos(out),
            out,
        ];
    }
}

function many(mesh, count, parent) {
    const copies = new THREE.InstancedMesh(
        mesh.geometry,
        mesh.material.clone(),
        count,
    );
    copies.castShadow = copies.receiveShadow = true;
    copies.frustumCulled = false;
    parent.add(copies);
    return copies;
}

function put(copies, index, x, y, z, pitch) {
    const place = new THREE.Matrix4().makeRotationY(pitch);
    copies.setMatrixAt(index, place.setPosition(x, y, z));
    copies.instanceMatrix.needsUpdate = true;
}

export class Robot {
    constructor(parent, config) {
        this.facts = config.robots[config.robot];
        this.motion = config.motion;
        this.group = new THREE.Group();
        this.group.visible = false;
        parent.add(this.group);

        this.hopper = new THREE.Group();
        this.hopper.position.set(...this.facts.hopper_hinge_m);
        this.group.add(this.hopper);

        this.poses = new History();
        this.motors = new History();
        this.isReady = false;
        if (PARTS.every((part) => config.models.includes(part))) this.load();
        else this.addBoxes();
    }

    async load() {
        const [base, hopper, shoe, flat, scoop] = await Promise.all(
            PARTS.map((part) => loadMesh(part)),
        );
        const { motion } = this;
        this.group.add(base);
        this.hopper.add(hopper);
        this.track = new Loop(motion.track_wheels);
        this.ladder = new Loop(motion.ladder_wheels);

        // Shoes and flat pieces take turns along a track
        const half = motion.num_shoes / 2;
        this.sides = [LEFT, RIGHT].map((motor) => ({
            motor,
            y: motor === LEFT ? motion.track_y_m : -motion.track_y_m,
            shoes: many(shoe, half, this.group),
            flats: many(flat, half, this.group),
        }));
        this.scoops = many(scoop, motion.num_scoops, this.hopper);
        this.isReady = true;
    }

    addBoxes() {
        const look = new THREE.MeshStandardMaterial({ color: 0x8a9096 });
        for (const [rear, front, half] of this.facts.outline_m) {
            const box = new THREE.Mesh(
                new THREE.BoxGeometry(front - rear, 2 * half, 0.25),
                look,
            );
            box.position.set((rear + front) / 2, 0, 0.17);
            box.castShadow = box.receiveShadow = true;
            this.group.add(box);
        }
    }

    takePose({ position, orientation }) {
        this.poses.add({
            place: new THREE.Vector3(position.x, position.y, position.z),
            turn: new THREE.Quaternion(
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            ),
        });
    }

    takeMotors(states) {
        this.motors.add(
            Array.from(states.motors, (motor) => motor.position_turns),
        );
    }

    // control: the newest ControlState, which knows what is stalled
    update(control) {
        const pose = this.poses.around();
        if (pose) {
            const { before, after, share } = pose;
            this.group.visible = true;
            this.group.position.lerpVectors(before.place, after.place, share);
            this.group.quaternion.slerpQuaternions(
                before.turn,
                after.turn,
                share,
            );
        }

        const motors = this.motors.around();
        if (!motors) return;
        const turns = motors.before.map((before, motor) =>
            mix(before, motors.after[motor], motors.share),
        );
        this.tilt(turns[LIFT]);
        if (this.isReady) {
            this.runTracks(turns, control);
            this.runScoops(turns[TRENCHER], control);
        }
    }

    // Nearly a straight line between its ends
    tilt(lift) {
        const [lowest, highest] = this.facts.hopper_range_rad;
        this.hopper.rotation.y = -mix(lowest, highest, lift);
    }

    runTracks(turns, control) {
        const { num_shoes: count, shoe_lift_m: lift } = this.motion;
        const isStalled = [
            control?.is_left_track_stalled,
            control?.is_right_track_stalled,
        ];

        for (const { motor, y, shoes, flats } of this.sides) {
            const travel = turns[motor] * this.facts.track_m_per_motor_turn;
            for (let i = 0; i < count; i++) {
                const along = (i * this.track.length) / count + travel;
                const [x, z, out] = this.track.at(along);
                const isFlat = i % 2;
                const inwards = isFlat ? lift : 0;
                put(
                    isFlat ? flats : shoes,
                    i >> 1,
                    x - inwards * Math.cos(out),
                    y,
                    z - inwards * Math.sin(out),
                    -Math.PI / 2 - out,
                );
            }
            shoes.material.emissive.setHex(isStalled[motor] ? STALLED : 0);
        }
    }

    runScoops(turns, control) {
        const {
            num_scoops: count,
            scoop_y_m: sides,
            scoop_pitch_rad: pitch,
            ladder_wheel_m: wheel,
        } = this.motion;
        const travel =
            (-turns * TURN * wheel) / this.facts.trencher_gearing;

        for (let i = 0; i < count; i++) {
            const along = (i * this.ladder.length) / count + travel;
            const [x, z, out] = this.ladder.at(along);
            put(this.scoops, i, x, sides[i % 2], z, Math.PI / 2 - out + pitch);
        }
        this.scoops.material.emissive.setHex(
            control?.is_trencher_stalled ? STALLED : 0,
        );
    }
}
