// The pages of telemetry along the bottom, switched with Y on the controller.
// To add one, or a plot, or a number to a plot: add a line here.

const motor = (index, field) => `/motors/states motors.${index}.${field}`;
const TRACKS = [
    [0, 'left'],
    [1, 'right'],
];
const TOOLS = [
    [2, 'trencher'],
    [3, 'hopper belt'],
];
const lines = (motors, field) =>
    motors.map(([index, label]) => ({ series: motor(index, field), label }));

export const PAGES = [
    {
        name: 'Driving',
        panels: [
            { kind: 'range' },
            {
                kind: 'plot',
                title: 'Tracks, motor turns a second',
                lines: lines(TRACKS, 'velocity_rps'),
            },
            {
                kind: 'plot',
                title: 'Tracks, stator A',
                lines: lines(TRACKS, 'stator_current_a'),
            },
        ],
    },
    {
        name: 'Digging',
        panels: [
            {
                kind: 'plot',
                title: 'Scoops and belt, motor turns a second',
                lines: lines(TOOLS, 'velocity_rps'),
            },
            {
                kind: 'plot',
                title: 'Scoops and belt, stator A',
                lines: lines(TOOLS, 'stator_current_a'),
            },
            {
                kind: 'plot',
                title: 'Hopper angle, rad',
                lines: [
                    {
                        series: '/control/state hopper_angle_rad',
                        label: 'angle',
                    },
                ],
            },
        ],
    },
    {
        name: 'Health',
        panels: [
            {
                kind: 'plot',
                title: 'Motors, °C',
                lines: [
                    ...lines(TRACKS, 'temperature_c'),
                    ...lines(TOOLS, 'temperature_c'),
                ],
            },
            {
                kind: 'plot',
                title: 'Battery, V',
                lines: [
                    { series: '/motors/states bus_voltage_v', label: 'bus' },
                ],
            },
            {
                kind: 'plot',
                title: 'Radio, kbps',
                lines: [
                    { series: '/station/link down_kbps', label: 'down' },
                    { series: '/station/link up_kbps', label: 'up' },
                ],
            },
        ],
    },
];
