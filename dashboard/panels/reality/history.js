// Messages come 20 times a second, and the picture is drawn more often. So it is
// drawn a little late, between the message before and the one after.

const LATE_S = 0.07;
const LONGEST_STEP_S = 0.5;

export const now = () => performance.now() / 1000;

export class History {
    constructor() {
        this.entries = [];
    }

    add(value) {
        this.entries.push({ at: now(), value });
        if (this.entries.length > 20) this.entries.shift();
    }

    // { before, after, share }: where between the two it is now. Null: nothing yet
    around() {
        const { entries } = this;
        if (!entries.length) return null;

        const moment = now() - LATE_S;
        while (entries.length > 2 && entries[1].at <= moment) entries.shift();

        const [before, after = before] = entries;
        const step = after.at - before.at;
        const share =
            step > 0 && step < LONGEST_STEP_S
                ? Math.min(1, Math.max(0, (moment - before.at) / step))
                : 1;
        return { before: before.value, after: after.value, share };
    }
}
