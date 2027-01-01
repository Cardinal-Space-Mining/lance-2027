// What a driver has to know without searching: is everything well, what is
// autonomy doing, what does the radio cost, how are we scoring.

const TASKS = [
    'Idle',
    'Localizing',
    'Driving to dig',
    'Digging',
    'Driving to dump',
    'Dumping',
    'Recovering',
];
const row = (name, value, state = '') =>
    `<div class="row ${state}"><span>${name}</span><span>${value}</span></div>`;
const escape = (text) =>
    text.replace(
        /[&<>]/g,
        (sign) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[sign],
    );

export function side(element, _, telemetry) {
    [
        '/autonomy/state',
        '/station/link',
        '/station/stats',
        '/control/state',
    ].forEach((topic) => telemetry.follow(topic));
    const nodes = new Map();
    telemetry.follow('/status', (status) =>
        nodes.set(status.node, { ...status, at: performance.now() }),
    );

    return () => {
        let html = '<div class="block"><h2>Programs <b>CPU</b></h2>';
        for (const node of [...nodes.values()].sort((a, b) =>
            a.node.localeCompare(b.node),
        )) {
            const isSilent = performance.now() - node.at > 3000;
            const state =
                isSilent || node.level === 2
                    ? 'stop'
                    : node.level === 1
                      ? 'look'
                      : '';
            html += row(
                node.node,
                isSilent ? 'silent' : `${node.cpu_percent.toFixed(0)} %`,
                state,
            );
            if (node.reason)
                html += `<div class="why">${escape(node.reason)}</div>`;
        }
        html += nodes.size
            ? '</div>'
            : '<div class="why">None heard yet</div></div>';

        const autonomy = telemetry.get('/autonomy/state');
        if (autonomy) {
            html +=
                `<div class="block"><h2>Autonomy</h2>${row(TASKS[autonomy.task], autonomy.task ? `${autonomy.task_time_s.toFixed(0)} of ${autonomy.task_time_limit_s.toFixed(0)} s` : '')}` +
                row('Cycles', autonomy.cycles_done) +
                row('Recoveries', autonomy.recoveries) +
                (autonomy.reason
                    ? `<div class="why">${escape(autonomy.reason)}</div>`
                    : '') +
                '</div>';
        }
        const stats = telemetry.get('/station/stats');
        if (stats) {
            html +=
                '<div class="block"><h2>Points, estimated</h2>' +
                row('Berm', `${stats.berm_l.toFixed(0)} L`) +
                row('Autonomy', stats.points_autonomy.toFixed(0)) +
                row('Bandwidth', stats.points_bandwidth.toFixed(0)) +
                row('Energy', stats.points_energy.toFixed(0)) +
                row('Together', stats.points_total.toFixed(0)) +
                '</div>';
        }
        const link = telemetry.get('/station/link');
        if (link) {
            html += `<div class="block"><h2>Radio <b>${(link.down_kbps + link.up_kbps).toFixed(0)} kbps</b></h2>`;
            for (const channel of link.channels) {
                html += row(
                    channel.name,
                    `${channel.kbps.toFixed(0)} / ${channel.budget_kbps.toFixed(0)}`,
                    channel.kbps > channel.budget_kbps ? 'look' : '',
                );
            }
            html += '</div>';
        }
        element.innerHTML = html;
    };
}
