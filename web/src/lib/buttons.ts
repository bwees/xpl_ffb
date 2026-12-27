export type Board = 'top' | 'bottom';
export type Channel = { board: Board; channel: number };
export type Hat = { name: string; up: Channel; down: Channel; left: Channel; right: Channel };

export const BOARDS: Board[] = ['top', 'bottom'];
export const CHANNEL_COUNT = 16;

const top = (channel: number): Channel => ({ board: 'top', channel });
const bottom = (channel: number): Channel => ({ board: 'bottom', channel });

export const HATS: Hat[] = [
	{ name: 'Main 1', up: top(9), down: top(11), left: top(10), right: top(8) },
	{ name: 'Main 2', up: top(5), down: top(7), left: top(4), right: top(6) },
	{ name: 'Main 3', up: top(2), down: top(3), left: top(1), right: top(0) },
	{ name: 'Side', up: bottom(2), down: bottom(3), left: bottom(1), right: bottom(0) }
];

export const BUTTONS: { name: string; source: Channel }[] = [
	{ name: 'T1', source: top(12) },
	{ name: 'T2', source: top(13) },
	{ name: 'T3', source: top(14) },
	{ name: 'T4', source: top(15) },
	{ name: 'E1', source: bottom(4) },
	{ name: 'E2', source: bottom(5) }
];
