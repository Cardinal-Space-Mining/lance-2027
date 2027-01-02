// Meshes from /models/NAME (dashboard/models.py), and simple shapes.

import * as THREE from '../../vendor/three/three.module.js';

// A number of triangles, nine floats for each, then three bytes of colour
export async function loadMesh(name, look = {}) {
    const answer = await fetch(`models/${name}`);
    if (!answer.ok) throw new Error(`no mesh ${name}`);
    const data = await answer.arrayBuffer();
    const count = new Uint32Array(data, 0, 1)[0];
    const places = new Float32Array(data, 4, 9 * count);
    const colourOfTriangle = new Uint8Array(data, 4 + 36 * count, 3 * count);

    const colours = new Uint8Array(9 * count);
    for (let i = 0; i < colours.length; i++)
        colours[i] = colourOfTriangle[3 * Math.floor(i / 9) + (i % 3)];

    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(places, 3));
    geometry.setAttribute(
        'color',
        new THREE.BufferAttribute(colours, 3, true),
    );
    geometry.computeVertexNormals();
    const mesh = new THREE.Mesh(
        geometry,
        new THREE.MeshStandardMaterial({
            vertexColors: true,
            roughness: 0.65,
            metalness: 0.15,
            side: THREE.DoubleSide,
            ...look,
        }),
    );
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
}

// A flat band along places [x, y, z]: lines are one pixel wide in a browser
export class Ribbon {
    constructor(parent, colour, width, opacity = 1) {
        this.width = width;
        this.mesh = new THREE.Mesh(
            new THREE.BufferGeometry(),
            new THREE.MeshBasicMaterial({
                color: colour,
                side: THREE.DoubleSide,
                transparent: opacity < 1,
                opacity,
            }),
        );
        this.mesh.frustumCulled = false;
        parent.add(this.mesh);
    }

    follow(places) {
        const corners = [];
        places.forEach(([x, y, z], i) => {
            const [x0, y0] = places[Math.max(0, i - 1)];
            const [x1, y1] = places[Math.min(places.length - 1, i + 1)];
            const length = Math.hypot(x1 - x0, y1 - y0) || 1;
            const aside = this.width / 2 / length;
            const [dx, dy] = [-(y1 - y0) * aside, (x1 - x0) * aside];
            corners.push(x + dx, y + dy, z, x - dx, y - dy, z);
        });

        const index = [];
        for (let i = 0; i + 1 < places.length; i++) {
            const a = 2 * i;
            index.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
        }

        const geometry = this.mesh.geometry;
        geometry.setAttribute(
            'position',
            new THREE.Float32BufferAttribute(corners, 3),
        );
        geometry.setIndex(index);
        this.mesh.visible = places.length > 1;
    }
}

// The robot's outline as seen from above, closed
export function outlineOf(robot, z) {
    const side = robot.outline_m.flatMap(([rear, front, half]) => [
        [rear, half, z],
        [front, half, z],
    ]);
    const other = side.map(([x, y]) => [x, -y, z]).reverse();
    return [...side, ...other, side[0]];
}
