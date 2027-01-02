// The arena: its walls from the CAD, its zones as lines. Only right once the robot
// has seen the boards, so it isn't there before.

import * as THREE from '../../vendor/three/three.module.js';
import { loadMesh, Ribbon } from './models.js';

const ZONES = {
    whole: 0xe8eaea,
    excavation: 0xffcf4d,
    construction: 0x7ac1ff,
    berm: 0xff6756,
};
const LINE_M = 0.02;

// In the place of the CAD's floor, which would look like measured ground
const HATCHED_FLOOR = {
    vertexShader: `
        varying vec3 place;
        void main() {
            place = position;
            gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.);
        }`,
    fragmentShader: `
        varying vec3 place;
        void main() {
            float stripe = step(.5, fract((place.x + place.y) * 9.));
            gl_FragColor = vec4(mix(vec3(.05, .06, .08), vec3(.075, .09, .117), stripe), 1.);
        }`,
    depthWrite: false,
};

export class Arena {
    constructor(parent, config) {
        this.group = new THREE.Group();
        this.group.visible = false;
        parent.add(this.group);

        const zones = config.arenas[config.arena];
        this.addFloor(zones.whole);
        for (const [name, colour] of Object.entries(ZONES))
            this.addZone(zones[name], colour);
        if (config.models.includes('arena')) this.addWalls();
    }

    addFloor([x0, y0, x1, y1]) {
        const plane = new THREE.PlaneGeometry(x1 - x0, y1 - y0);
        plane.translate((x0 + x1) / 2, (y0 + y1) / 2, 0);
        const floor = new THREE.Mesh(
            plane,
            new THREE.ShaderMaterial(HATCHED_FLOOR),
        );
        floor.renderOrder = -1; // behind everything: the real ground may be lower
        this.group.add(floor);
    }

    addZone([x0, y0, x1, y1], colour) {
        const line = new Ribbon(this.group, colour, LINE_M, 0.8);
        const z = 0.04; // over the soil, mostly
        const corners = [
            [x0, y0, z],
            [x1, y0, z],
            [x1, y1, z],
            [x0, y1, z],
        ];
        // Each corner twice, close together, so that the band doesn't cut it
        const places = corners.flatMap((corner, i) => {
            const next = corners[(i + 1) % 4];
            const near = (share) =>
                corner.map((value, axis) => value + (next[axis] - value) * share);
            return [near(0), near(0.001), near(0.999)];
        });
        line.follow([...places, corners[0]]);
    }

    async addWalls() {
        const walls = await loadMesh('arena', {
            transparent: true,
            opacity: 0.5,
            depthWrite: false,
        });
        walls.castShadow = false;
        this.group.add(walls);
    }
}
