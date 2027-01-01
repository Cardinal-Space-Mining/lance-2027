// Lines over the last minute. TO PORT: uPlot, if this gets too simple.

const COLOURS = ['#8fb8ff', '#ffb638', '#3fc8b4', '#e48fd0'];

export function plot(element, { title, lines }, telemetry) {
    element.innerHTML = `<h2>${title}<span></span></h2><canvas></canvas>`;
    const legend = element.querySelector('span');
    const canvas = element.querySelector('canvas');
    const histories = lines.map((line) => telemetry.track(line.series));

    return () => {
        const scale = devicePixelRatio,
            width = canvas.clientWidth,
            height = canvas.clientHeight;
        if (
            canvas.width !== width * scale ||
            canvas.height !== height * scale
        ) {
            canvas.width = width * scale;
            canvas.height = height * scale;
        }
        const pen = canvas.getContext('2d');
        pen.setTransform(scale, 0, 0, scale, 0, 0);
        pen.clearRect(0, 0, width, height);

        const values = histories.flatMap((history) => history.values);
        if (!values.length) {
            pen.fillStyle = '#98a2a8';
            pen.font = '13px system-ui';
            pen.fillText('No data yet', 4, 20);
            return;
        }
        let low = Math.min(0, ...values),
            high = Math.max(...values);
        if (high - low < 1e-3) high = low + 1;
        const now = performance.now() / 1000;
        const x = (time) => width - ((now - time) / 60) * (width - 44);
        const y = (value) =>
            height - 6 - ((value - low) / (high - low)) * (height - 16);

        pen.font = '11px ui-monospace, monospace';
        for (const value of [low, (low + high) / 2, high]) {
            pen.strokeStyle = '#2a3136';
            pen.beginPath();
            pen.moveTo(40, y(value));
            pen.lineTo(width, y(value));
            pen.stroke();
            pen.fillStyle = '#98a2a8';
            pen.fillText(value.toPrecision(3), 0, y(value) + 4);
        }
        pen.lineWidth = 1.6;
        histories.forEach((history, index) => {
            pen.strokeStyle = COLOURS[index];
            pen.beginPath();
            history.times.forEach((time, k) =>
                pen[k ? 'lineTo' : 'moveTo'](x(time), y(history.values[k])),
            );
            pen.stroke();
        });
        legend.innerHTML = histories
            .map(
                (history, index) =>
                    `<b style="color:${COLOURS[index]}">${lines[index].label} ${history.values.at(-1)?.toFixed(1) ?? '–'}</b>`,
            )
            .join(' ');
    };
}
