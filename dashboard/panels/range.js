// The scan as the sensor sees it: 14 layers x 360 columns, near is bright.
// Nothing computed, so it still works when perception doesn't.

const LAYERS = 14,
    COLUMNS = 360;
// Where each layer's first column points (degrees), from src/lidar/scan.cpp
const FIRST = [
    170, 159, 156, 185, 156, 160, 169, 349, 339, 335, 6, 333, 337, 349,
];

export function range(element, _, telemetry) {
    element.innerHTML =
        '<h2>Raw LiDAR, the robot\'s front in the middle<b></b></h2><canvas width="360" height="14" style="image-rendering:pixelated"></canvas>';
    const pen = element.querySelector('canvas').getContext('2d');
    const note = element.querySelector('b');
    const image = pen.createImageData(COLUMNS, LAYERS);
    telemetry.follow('/lidar/scan');

    return () => {
        const scan = telemetry.get('/lidar/scan');
        if (!scan) {
            note.textContent = 'no scan';
            return;
        }
        let returns = 0;
        for (let layer = 0; layer < LAYERS; layer++) {
            for (let column = 0; column < COLUMNS; column++) {
                const beam = layer * COLUMNS + column;
                // The sensor hangs upside down: layer 0 looks up, angles go to the right
                const across = (180 + FIRST[layer] + column) % 360;
                const pixel = (layer * COLUMNS + across) * 4;
                const distance = scan.range_mm[beam] / 1000,
                    flags = scan.flags[beam];
                const light = distance
                    ? 255 * Math.exp(-distance / 3.2) + 18
                    : 0;
                returns += distance > 0;
                const colour =
                    flags & 1
                        ? [255, 90, 77]
                        : flags & 6
                          ? [120, 70, 160]
                          : [light, light, light * 0.95];
                image.data.set([...colour, 255], pixel);
            }
        }
        pen.putImageData(image, 0, 0);
        note.textContent = `${returns} returns`;
    };
}
