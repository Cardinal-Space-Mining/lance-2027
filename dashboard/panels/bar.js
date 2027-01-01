// The line on top: who is in command, why it stands still, and the run's totals.

const MODES = ['Disabled', 'Driving', 'Autonomous', 'STOPPED'];
const figure = (value, label) =>
    `<div class="figure">${value}<small>${label}</small></div>`;

export function bar(element, { source }, telemetry) {
    [
        '/control/state',
        '/station/stats',
        '/station/link',
        '/motors/states',
    ].forEach((topic) => telemetry.follow(topic));
    return () => {
        const control = telemetry.get('/control/state'),
            stats = telemetry.get('/station/stats');
        const link = telemetry.get('/station/link'),
            motors = telemetry.get('/motors/states');
        const left = 900 - (stats?.run_time_s ?? 0);
        element.innerHTML =
            `<div class="mode" data-mode="${control?.mode ?? 0}">${control ? MODES[control.mode] : source === 'replay' ? 'Recording' : 'No robot'}</div>` +
            `<div class="reason">${control?.reason ?? ''}</div>` +
            figure(
                `${Math.floor(left / 60)}:${String(Math.floor(left % 60)).padStart(2, '0')}`,
                'left',
            ) +
            figure(
                `${(control?.energy_used_wh ?? 0).toFixed(1)} Wh`,
                'energy',
            ) +
            figure(
                `${(stats?.bandwidth_mbps ?? 0).toFixed(2)} Mbps`,
                'average',
            ) +
            figure(`${motors?.bus_voltage_v.toFixed(1) ?? '–'} V`, 'battery') +
            figure(
                link ? `${link.round_trip_ms.toFixed(0)} ms` : '–',
                'radio delay',
            );
    };
}
