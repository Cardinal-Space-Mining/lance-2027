// Takes a picture of the dashboard of a running launch, without opening a window:
//
//   pixi run picture OUT.png [--slot N] [--wait SECONDS] [--page PAGES_ON]
//                            [--keys KEYS]
//
// --keys presses some on the page: c for the next camera, l for the next layer.
// Errors on the page are printed.
//
// For agents, to see what they changed, and for pull requests. Needs Chrome,
// Chromium, Brave or Edge, or its path in BROWSER_BINARY. It uses a profile of its
// own and stops only the browser it started. Asks through the debugging port
// because Brave's --screenshot hangs.
import { spawn } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const words = process.argv.slice(2);
const option = (name, fallback) =>
    words.includes(name) ? words[words.indexOf(name) + 1] : fallback;
const output = words[0];
if (!output || output.startsWith('--')) {
    console.error(
        'pixi run picture OUT.png [--slot N] [--wait SECONDS] [--page PAGES_ON] [--keys KEYS]',
    );
    process.exit(2);
}
const slot = Number(option('--slot', process.env.ROS_DOMAIN_ID ?? 0));
const wait = Number(option('--wait', 4)) * 1000;
const url = `http://localhost:${8080 + slot}`;

const BROWSERS = [
    process.env.BROWSER_BINARY,
    '/opt/brave.com/brave/brave',
    '/usr/bin/google-chrome',
    '/usr/bin/chromium',
    '/usr/bin/microsoft-edge',
    '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
    '/Applications/Brave Browser.app/Contents/MacOS/Brave Browser',
    '/Applications/Chromium.app/Contents/MacOS/Chromium',
];
const binary = BROWSERS.find((path) => path && existsSync(path));
if (!binary) {
    console.error('picture: no browser found. Set BROWSER_BINARY');
    process.exit(1);
}
try {
    await fetch(url);
} catch {
    console.error(
        `picture: no dashboard at ${url}. Is a launch running in slot ${slot}?`,
    );
    process.exit(1);
}

const profile = mkdtempSync(join(tmpdir(), 'lance-picture-'));
const browser = spawn(binary, [
    '--headless=new',
    // The 3D view needs WebGL: on the graphics card, or slowly without one
    '--ignore-gpu-blocklist',
    '--enable-unsafe-swiftshader',
    ...(process.platform === 'linux'
        ? ['--use-angle=vulkan', '--enable-features=Vulkan']
        : []),
    '--hide-scrollbars',
    '--no-first-run',
    '--password-store=basic',
    '--use-mock-keychain',
    `--user-data-dir=${profile}`,
    '--remote-debugging-port=0',
    'about:blank',
]);
function stop(code) {
    browser.once('exit', () => {
        try {
            rmSync(profile, {
                recursive: true,
                force: true,
                maxRetries: 10,
                retryDelay: 200,
            });
        } catch {
            /* its helpers still write: leave it to /tmp */
        }
        process.exit(code);
    });
    browser.kill();
}
setTimeout(() => {
    console.error('picture: gave up');
    stop(1);
}, wait + 30_000);

const port = await new Promise((found) => {
    let log = '';
    browser.stderr.on('data', (text) => {
        log += text;
        const match = log.match(/DevTools listening on ws:\/\/[^:]+:(\d+)/);
        if (match) found(match[1]);
    });
});
const targets = await (await fetch(`http://127.0.0.1:${port}/json`)).json();
const socket = new WebSocket(
    targets.find((target) => target.type === 'page').webSocketDebuggerUrl,
);
await new Promise((open) => {
    socket.onopen = open;
});
let lastId = 0;
const answers = new Map();
socket.onmessage = ({ data }) => {
    const message = JSON.parse(data);
    answers.get(message.id)?.(message.result);
    const { exceptionDetails: thrown, type, args } = message.params ?? {};
    if (thrown) console.error(thrown.exception?.description ?? thrown.text);
    if (type === 'error' || type === 'warning')
        console.error(...args.map((part) => part.value ?? part.description));
};
const ask = (method, params = {}) =>
    new Promise((answer) => {
        answers.set(++lastId, answer);
        socket.send(JSON.stringify({ id: lastId, method, params }));
    });

await ask('Emulation.setDeviceMetricsOverride', {
    width: 1600,
    height: 940,
    deviceScaleFactor: 1,
    mobile: false,
});
await ask('Runtime.enable');
await ask('Page.navigate', { url });
await new Promise((later) => setTimeout(later, wait));
const pages = 'y'.repeat(Number(option('--page', 0)));
for (const key of pages + option('--keys', ''))
    await ask('Runtime.evaluate', {
        expression: `dispatchEvent(new KeyboardEvent('keydown', { key: '${key}' }))`,
    });
await new Promise((later) => setTimeout(later, 800));
const { data } = await ask('Page.captureScreenshot');
writeFileSync(output, Buffer.from(data, 'base64'));
console.log(`${output}: the dashboard of slot ${slot}`);
stop(0);
