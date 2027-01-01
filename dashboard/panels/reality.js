// The ground, the robot and its route in 3D.
//
// PLACEHOLDER. TO PORT: the reality view of csm-dev's
// notebook/2026-12-reality-view (three.js, CAD models, steps in colour, arena).
// This one draws the terrain grid as points, in plain canvas, to show what goes
// where: the camera obeys /station/view, the robot's outline comes from
// robot_model.cpp through /config.json.

const HEIGHT_UNKNOWN = -32768,
    KIND_ROCK = 1;
const TERRAIN = ['/station/perception/terrain', '/perception/terrain'];
const POSE = ['/station/perception/pose', '/perception/pose'];
const CAMERAS = {
    'Behind the robot': { distance: 3.4, pitch: 0.55, yaw: 0, follow: true },
    'From above': { distance: 9, pitch: 1.5, yaw: 0, follow: false },
};

const headingOf = (q) =>
    Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));

export function reality(element, { robot }, telemetry) {
    element.innerHTML = '<canvas></canvas><div class="note"></div>';
    const canvas = element.querySelector('canvas'),
        note = element.querySelector('.note');
    const pen = canvas.getContext('2d');
    let name = 'Behind the robot',
        camera = { ...CAMERAS[name], panX: 0, panY: 0 },
        last = performance.now();
    [...TERRAIN, ...POSE, '/autonomy/state'].forEach((topic) =>
        telemetry.follow(topic),
    );
    const first = (topics) =>
        topics.map((topic) => telemetry.get(topic)).find(Boolean);

    telemetry.follow('/station/view', (view) => {
        const step = 0.05;
        camera.yaw += view.orbit * 1.75 * step;
        camera.distance = Math.min(
            20,
            Math.max(1.2, camera.distance * 0.3 ** (view.zoom * step)),
        );
        camera.panX += view.pan_x * 2 * step;
        camera.panY += view.pan_y * 2 * step;
        if (view.action === 1)
            name =
                Object.keys(CAMERAS)[
                    (Object.keys(CAMERAS).indexOf(name) + 1) % 2
                ];
        if (view.action === 1 || view.action === 2)
            camera = { ...CAMERAS[name], panX: 0, panY: 0 };
    });

    return () => {
        const width = Math.round(canvas.clientWidth),
            height = Math.round(canvas.clientHeight);
        if (canvas.width !== width || canvas.height !== height) {
            canvas.width = width;
            canvas.height = height;
        }
        const grid = first(TERRAIN),
            pose = first(POSE);
        pen.fillStyle = '#101315';
        pen.fillRect(0, 0, width, height);
        if (!grid || !pose) {
            note.textContent = 'Waiting for perception';
            return;
        }

        const at = pose.odom_from_base.position,
            heading = headingOf(pose.odom_from_base.orientation);
        const yaw = camera.yaw + (camera.follow ? heading : Math.PI / 2);
        const [cosYaw, sinYaw, cosPitch, sinPitch] = [
            Math.cos(yaw),
            Math.sin(yaw),
            Math.cos(camera.pitch),
            Math.sin(camera.pitch),
        ];
        const focal = height * 0.95;
        // A place on the ground to the screen: turn, tilt, divide by the distance
        const project = (x, y, z) => {
            const dx = x - at.x,
                dy = y - at.y;
            const ahead = dx * cosYaw + dy * sinYaw - camera.panY,
                left = -dx * sinYaw + dy * cosYaw + camera.panX;
            const depth =
                ahead * cosPitch - (z - at.z) * sinPitch + camera.distance;
            const up = ahead * sinPitch + (z - at.z) * cosPitch;
            return depth < 0.3
                ? null
                : [
                      width / 2 - (left / depth) * focal,
                      height * 0.52 - (up / depth) * focal,
                      depth,
                  ];
        };

        const image = pen.getImageData(0, 0, width, height),
            pixels = new Uint32Array(image.data.buffer);
        const nearest = new Float32Array(width * height).fill(Infinity);
        for (let row = 0, cell = 0; row < grid.height; row++) {
            for (let column = 0; column < grid.width; column++, cell++) {
                if (grid.height_mm[cell] === HEIGHT_UNKNOWN) continue;
                const z = grid.height_mm[cell] / 1000;
                const spot = project(
                    grid.origin_x_m + (column + 0.5) * grid.resolution_m,
                    grid.origin_y_m + (row + 0.5) * grid.resolution_m,
                    z,
                );
                if (!spot) continue;
                const half = Math.max(
                    1,
                    Math.ceil((grid.resolution_m * focal) / spot[2] / 2),
                );
                // Lit from the left, by the slope towards the next cell
                const beside =
                    column + 1 < grid.width
                        ? grid.height_mm[cell + 1]
                        : HEIGHT_UNKNOWN;
                const slope =
                    beside === HEIGHT_UNKNOWN
                        ? 0
                        : (grid.height_mm[cell] - beside) /
                          1000 /
                          grid.resolution_m;
                const light = Math.min(
                    1.25,
                    Math.max(0.45, 0.82 + z * 0.9 + slope * 0.5),
                );
                const isRock = grid.kind[cell] & KIND_ROCK;
                const [r, g, b] = isRock ? [226, 116, 78] : [168, 163, 152];
                const colour =
                    0xff000000 |
                    (Math.min(255, b * light) << 16) |
                    (Math.min(255, g * light) << 8) |
                    Math.min(255, r * light);
                const x0 = Math.max(0, Math.round(spot[0]) - half),
                    x1 = Math.min(width - 1, Math.round(spot[0]) + half);
                const y0 = Math.max(0, Math.round(spot[1]) - half),
                    y1 = Math.min(height - 1, Math.round(spot[1]) + half);
                for (let y = y0; y <= y1; y++)
                    for (let x = x0; x <= x1; x++) {
                        const pixel = y * width + x;
                        if (spot[2] < nearest[pixel]) {
                            nearest[pixel] = spot[2];
                            pixels[pixel] = colour;
                        }
                    }
            }
        }
        pen.putImageData(image, 0, 0);

        const draw = (points, colour, close) => {
            pen.strokeStyle = colour;
            pen.lineWidth = 2.5;
            pen.beginPath();
            points
                .map((point) => project(...point))
                .filter(Boolean)
                .forEach(([x, y], index) =>
                    pen[index ? 'lineTo' : 'moveTo'](x, y),
                );
            if (close) pen.closePath();
            pen.stroke();
        };
        const [c, s] = [Math.cos(heading), Math.sin(heading)];
        const body = (x, y, z) => [
            at.x + c * x - s * y,
            at.y + s * x + c * y,
            at.z + z,
        ];
        for (const [rear, front, half] of robot.outline_m) {
            for (const z of [0.05, 0.35])
                draw(
                    [
                        body(rear, -half, z),
                        body(front, -half, z),
                        body(front, half, z),
                        body(rear, half, z),
                    ],
                    '#3fc8b4',
                    true,
                );
        }
        const path = telemetry.get('/autonomy/state')?.path ?? [];
        if (path.length)
            draw(
                path.map((point) => [point.x_m, point.y_m, at.z + 0.03]),
                '#3fc8b4',
            );
        note.textContent = `${name}. Placeholder drawing: the three.js view goes here`;
        last = performance.now();
    };
}
