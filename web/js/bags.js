// The bags page: recordings in each machine's bag_recordings/, pulled into
// this workspace's bag_recordings/ (what `sync.sh pull --bags` did).

import { useEffect, useState } from 'preact/hooks';
import { html, formatBytes, formatDuration, getJson, postJson, StatusDot }
    from './common.js';


const PULLED_LABELS = {
    yes: html`<span class="pill good">pulled</span>`,
    partial: html`<span class="pill warn">partly pulled</span>`,
    no: html`<span class="pill">not pulled</span>`,
    here: html`<span class="pill">this machine</span>`,
};

const PULLED_TEXT = { partial: 'partly pulled', no: 'not pulled',
    here: 'on this machine' };

function formatStart(seconds) {
    if (!seconds) return '–';
    return new Date(seconds * 1000).toLocaleString([], {
        year: 'numeric', month: 'short', day: 'numeric',
        hour: '2-digit', minute: '2-digit' });
}

export function DiskBar({ disk }) {
    if (!disk) return null;
    const used = disk.total_bytes - disk.free_bytes;
    const percent = 100 * used / disk.total_bytes;
    const level = percent > 90 ? 'bad' : percent > 75 ? 'warn' : '';
    return html`
        <div class="disk">
            <span class="muted">Disk</span>
            <div class="bar wide"><div class=${level}
                style=${`width: ${percent}%`}></div></div>
            <span>${formatBytes(disk.free_bytes)} free of
                ${' ' + formatBytes(disk.total_bytes)}</span>
        </div>`;
}

function BagTable({ machineId, machineLabel, listing, onChanged,
                   onLaunched }) {
    const [selected, setSelected] = useState({});
    const [error, setError] = useState(null);
    const bags = [...listing.bags].sort((a, b) =>
        (b.start_s || b.modified_s) - (a.start_s || a.modified_s));
    const isLocal = bags.some((bag) => bag.pulled === 'here')
        || listing.is_local;
    const chosen = bags.filter((bag) => selected[bag.name]);

    async function pull() {
        try {
            const run = await postJson(`/api/machines/${machineId}/bags/pull`,
                { names: chosen.map((bag) => bag.name) });
            onLaunched(run.run_id);
        } catch (failure) {
            setError(failure.message);
        }
    }

    // Delete bags on the machine. One not (completely) pulled here is gone
    // for good, so the question says which those are.
    async function remove(toDelete) {
        const unpulled = toDelete.filter((bag) => bag.pulled !== 'yes');
        const size = formatBytes(toDelete.reduce((total, bag) =>
            total + bag.size_bytes, 0));
        const what = toDelete.length === 1 ? toDelete[0].name
            : `${toDelete.length} bags`;
        const one = toDelete.length === 1;
        const lines = [`Delete ${what} (${size}) from ${machineLabel}?`];
        if (unpulled.length === 0) {
            lines.push(one ? 'A complete copy is on this machine.'
                : 'A complete copy of each is on this machine.');
        } else if (isLocal) {
            lines.push(`${one ? 'It\'s' : 'They\'re'} gone for good: this `
                + 'is the only copy Orca knows of.');
        } else {
            lines.push(`${unpulled.length === toDelete.length ? 'Not'
                : `${unpulled.length} of them not`} pulled to this machine `
                + `(completely): deleting loses ${one ? 'it' : 'them'} for `
                + 'good.'
                + (unpulled.length <= 5 ? '\n' + unpulled.map((bag) =>
                    `  ${bag.name} (${PULLED_TEXT[bag.pulled]})`).join('\n')
                    : ''));
        }
        if (!window.confirm(lines.join('\n\n'))) return;
        setError(null);
        try {
            for (const bag of toDelete) {
                await postJson(`/api/machines/${machineId}/bags/delete`,
                    { name: bag.name, unpulled: bag.pulled !== 'yes' });
            }
        } catch (failure) {
            setError(failure.message);
        }
        setSelected({});
        onChanged();
    }

    if (bags.length === 0) {
        return html`<div class="placeholder">No bags in
            <span class="mono">${' ' + listing.directory}</span></div>`;
    }
    return html`
        ${error && html`<div class="error-banner">${error}</div>`}
        <div class="table-wide"><table class="table">
            <thead><tr>
                <th></th><th>Bag</th><th>Started</th><th>Length</th>
                <th>Size</th><th>Messages</th><th>Topics</th><th>Here</th>
                <th></th>
            </tr></thead>
            <tbody>${bags.map((bag) => html`
                <tr key=${bag.name}>
                    <td><input type="checkbox"
                        checked=${!!selected[bag.name]}
                        onChange=${() => setSelected((previous) => ({
                            ...previous, [bag.name]: !previous[bag.name] }))}
                        /></td>
                    <td class="mono">${bag.name}</td>
                    <td>${formatStart(bag.start_s)}</td>
                    <td>${bag.duration_s != null
                        ? formatDuration(bag.duration_s) : '–'}</td>
                    <td>${formatBytes(bag.size_bytes)}</td>
                    <td>${bag.message_count != null
                        ? bag.message_count.toLocaleString() : '–'}</td>
                    <td title=${bag.topics.join('\n')}>${bag.topics.length}</td>
                    <td>${PULLED_LABELS[bag.pulled]}</td>
                    <td><button class="button small danger"
                        title=${bag.pulled === 'yes' ? 'A complete copy is '
                            + 'here' : 'Not pulled here: gone for good'}
                        onClick=${() => remove([bag])}>${isLocal ? 'Delete'
                            : bag.pulled === 'yes' ? 'Delete there'
                            : 'Delete'}</button></td>
                </tr>`)}</tbody>
        </table></div>
        <div class="button-row">
            ${!isLocal && html`<button class="button primary"
                disabled=${chosen.length === 0} onClick=${pull}>${chosen.length
                    ? `Pull ${chosen.length} bag${chosen.length > 1 ? 's' : ''}`
                    + ` (${formatBytes(chosen.reduce((total, bag) =>
                        total + bag.size_bytes, 0))})`
                    : 'Choose bags to pull'}</button>`}
            ${chosen.length > 0 && html`<button class="button danger"
                onClick=${() => remove(chosen)}>Delete ${chosen.length}
                ${chosen.length > 1 ? ' bags' : ' bag'}</button>`}
            ${!isLocal && html`<span class="faint">Into this workspace's
                bag_recordings/; an interrupted pull resumes where it
                stopped.</span>`}
        </div>`;
}

export function BagsView({ state, selectedId, onSelect, onLaunched }) {
    const machines = state.machines.filter((entry) => entry.machine.workspace);
    const current = machines.find((entry) => entry.machine.id === selectedId)
        || machines.find((entry) => !entry.machine.is_local
            && entry.connection.state === 'online')
        || machines[0];
    const [listing, setListing] = useState(null);
    const [error, setError] = useState(null);
    const [version, setVersion] = useState(0);
    const machineId = current && current.machine.id;
    const isOnline = current && current.connection.state === 'online';
    // Refresh when a run finishes (e.g. a pull).
    const numFinished = state.runs.filter((run) =>
        run.state === 'finished').length;

    useEffect(() => {
        setError(null);
        if (!machineId || !isOnline) return;
        getJson(`/api/machines/${machineId}/bags`)
            .then((result) => setListing({ ...result, machineId,
                is_local: current.machine.is_local }))
            .catch((failure) => setError(failure.message));
    }, [machineId, isOnline, version, numFinished]);

    return html`
        <div class="page-head"><div>
            <h1>Bags</h1>
            <p>Recordings in each machine's <span class="mono">
                bag_recordings/</span> (robot and client presets record
                there).</p>
        </div></div>
        <div class="machine-tabs">
            ${machines.map((entry) => html`
                <button class="process-tab ${entry === current ? 'active'
                    : ''}" onClick=${() => onSelect(entry.machine.id)}>
                    <${StatusDot} state=${entry.connection.state} />
                    <span><b>${entry.machine.label}</b></span>
                </button>`)}
        </div>
        <section class="panel">
            ${!isOnline ? html`<div class="placeholder">${current
                ? `${current.machine.label} is ${current.connection.state}.`
                : 'No machines with a workspace.'}</div>`
            : error ? html`<div class="error-banner">${error}</div>`
            : !listing || listing.machineId !== machineId
                ? html`<div class="placeholder">Reading bags…</div>`
            : html`
                <${DiskBar} disk=${listing.disk} />
                <${BagTable} machineId=${machineId}
                    machineLabel=${current.machine.label} listing=${listing}
                    onChanged=${() => setVersion(version + 1)}
                    onLaunched=${onLaunched} />`}
        </section>`;
}
