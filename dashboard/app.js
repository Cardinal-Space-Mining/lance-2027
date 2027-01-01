// Puts the panels in their places and draws them. Every panel is a function
// panel(element, settings, telemetry) that returns its own draw().

import { Bridge } from './bridge.js';
import { PAGES } from './pages.js';
import { bar } from './panels/bar.js';
import { plot } from './panels/plot.js';
import { range } from './panels/range.js';
import { reality } from './panels/reality.js';
import { side } from './panels/side.js';
import { Telemetry } from './telemetry.js';

const PANELS = { plot, range };
const NEXT_PAGE = 3,
    TOGGLE_HELP = 4;
const byId = (id) => document.getElementById(id);

const config = await (await fetch('config.json')).json();
const bridge = new Bridge(`ws://${location.hostname}:${config.bridge_port}`);
const telemetry = new Telemetry(bridge);

const fixed = [
    bar(byId('bar'), { source: config.source }, telemetry),
    reality(byId('view'), { robot: config.robots[config.robot] }, telemetry),
    side(byId('side'), {}, telemetry),
];
let page = -1,
    drawPage = [];

function nextPage() {
    page = (page + 1) % PAGES.length;
    byId('page').innerHTML = '';
    drawPage = PAGES[page].panels.map((settings) => {
        const element = document.createElement('div');
        byId('page').append(element);
        return PANELS[settings.kind](element, settings, telemetry);
    });
}
function toggleHelp() {
    const help = byId('help');
    if (help.open) help.close();
    else help.showModal();
}

// History is kept from the start, also for pages that aren't open yet
for (const { panels } of PAGES)
    for (const { lines = [] } of panels)
        lines.forEach((line) => telemetry.track(line.series));
nextPage();
byId('help').innerHTML = config.controls_html;
telemetry.follow('/station/view', (view) => {
    if (view.action === NEXT_PAGE) nextPage();
    if (view.action === TOGGLE_HELP) toggleHelp();
});
// The same two without a controller
addEventListener('keydown', (event) => {
    if (event.key === 'y') nextPage();
    if (event.key === 'h') toggleHelp();
});

// What is old is worse than what is missing: say so across the picture
function checkAge() {
    const alarm = byId('alarm');
    const reason = !bridge.isOpen
        ? "No connection to mission control's programs"
        : telemetry.ageOf('/lidar/scan') > 1.5
          ? 'No LiDAR from the robot: this picture is old'
          : '';
    alarm.hidden = !reason;
    alarm.textContent = reason;
}

const FRAME_MS = 1000 / 20;
setInterval(() => {
    checkAge();
    for (const draw of [...fixed, ...drawPage]) draw();
}, FRAME_MS);
