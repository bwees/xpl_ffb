import { type AxisState, ONE, RIPPLE_POINTS } from './protocol';

const STATES_PER_SECOND = 100;
const ENCODER_STEPS = 16384;
const SPEED_WINDOW = 8;
const ELECTRICAL_STEPS = 65536;

export type Sweep = { amplitude: number; speed: number; settleStates: number };
export type Leg = Sweep & { direction: 1 | -1; samples: AxisState[] };
export type Ripple = { constant: number[]; withTorque: number[] };

export const SLOW_SWEEP: Sweep = { amplitude: 0.15, speed: 0.15, settleStates: 60 };
export const RIPPLE_SWEEP: Sweep = { amplitude: 0.3, speed: 0.15, settleStates: 60 };
export const DRAG_SWEEPS: Sweep[] = [
	{ amplitude: 0.6, speed: 0.5, settleStates: 40 },
	{ amplitude: 0.6, speed: 1.5, settleStates: 40 }
];

export const RIPPLE_PASSES = 6;
const RIPPLE_GAIN = 0.7;
const RIPPLE_HARMONICS = 6;

const DEAD_TIMES = [2500, 3000, 3250, 3500, 3750, 4000, 4500];
const CLOSE_TO_BEST = 1.15;
export const DEAD_TIME_MARGIN = 250;
export const DEAD_TIME_TRIALS = DEAD_TIMES.length;

const BACK_EMF_SHARES = [0.25, 0.45, 0.65];
const MAX_ROUGHNESS_GAIN = 1.25;
const MAX_DRAG_GAIN = 1.25;
const MAX_DRAG_SHARE = 0.8;
export const BACK_EMF_TRIALS = BACK_EMF_SHARES.length + 1;

const mean = (values: number[]) => values.reduce((sum, value) => sum + value, 0) / values.length;
export const clamp = (value: number, minimum: number, maximum: number) =>
	Math.min(maximum, Math.max(minimum, value));
const wrapEncoder = (steps: number) =>
	((steps + 1.5 * ENCODER_STEPS) % ENCODER_STEPS) - ENCODER_STEPS / 2;

export const statesFor = (distance: number, speed: number) =>
	Math.ceil((Math.abs(distance) / speed) * STATES_PER_SECOND);

export function traceOf({ direction, speed, settleStates, samples }: Leg) {
	const positionPerWindow = (SPEED_WINDOW / STATES_PER_SECOND) * speed * direction * ONE;
	return samples
		.slice(settleStates)
		.map(
			({ position }, i) =>
				(position - samples[i + settleStates - SPEED_WINDOW].position) / positionPerWindow
		);
}

export function roughnessOf(legs: Leg[]) {
	return Math.sqrt(mean(legs.flatMap(traceOf).map((speed) => (speed - 1) ** 2)));
}

function turnsPerSecondOf({ samples }: Leg) {
	const steps = samples
		.slice(1)
		.map(({ rawEncoder }, i) => wrapEncoder(rawEncoder - samples[i].rawEncoder));
	return Math.abs(mean(steps) / ENCODER_STEPS) * STATES_PER_SECOND;
}

function averageOf(legs: Leg[], torqueLimitMillivolts: number) {
	const settled = legs.map((leg) => ({ ...leg, samples: leg.samples.slice(leg.settleStates) }));
	const torques = settled.flatMap(({ direction, samples }) =>
		samples.map(({ torque }) => (torque / ONE) * direction)
	);
	return {
		turnsPerSecond: mean(settled.map(turnsPerSecondOf)),
		millivolts: mean(torques) * torqueLimitMillivolts
	};
}

export function dragOf(slow: Leg[], fast: Leg[], torqueLimitMillivolts: number) {
	const low = averageOf(slow, torqueLimitMillivolts);
	const high = averageOf(fast, torqueLimitMillivolts);
	return (high.millivolts - low.millivolts) / (high.turnsPerSecond - low.turnsPerSecond);
}

export const NO_RIPPLE: Ripple = {
	constant: Array(RIPPLE_POINTS).fill(0),
	withTorque: Array(RIPPLE_POINTS).fill(0)
};

function cycleTorques(leg: Leg) {
	const points = Array.from({ length: RIPPLE_POINTS }, (): number[] => []);
	for (const { electricalAngle, torque } of leg.samples.slice(leg.settleStates)) {
		const point = Math.round((electricalAngle / ELECTRICAL_STEPS) * RIPPLE_POINTS);
		points[point % RIPPLE_POINTS].push(torque / ONE);
	}
	const average = mean(points.flat());
	return points.map((torques) => (torques.length > 0 ? mean(torques) - average : 0));
}

function lowHarmonics(points: number[]) {
	const angleOf = (i: number) => (2 * Math.PI * i) / points.length;
	const kernel = points.map((_, i) => {
		const harmonics = Array.from({ length: RIPPLE_HARMONICS }, (_, k) =>
			Math.cos((k + 1) * angleOf(i))
		);
		return (2 / points.length) * harmonics.reduce((sum, value) => sum + value, 0);
	});
	return points.map((_, i) =>
		points.reduce((sum, value, j) => sum + value * kernel[Math.abs(i - j)], 0)
	);
}

export function rippleOf([up, down]: Leg[], torqueLimitMillivolts: number, isInverted: boolean) {
	const [upwards, downwards] = [cycleTorques(up), cycleTorques(down)];
	const sign = isInverted ? -1 : 1;
	const half = torqueLimitMillivolts / 2;
	return {
		constant: lowHarmonics(upwards.map((torque, i) => sign * half * (torque + downwards[i]))),
		withTorque: lowHarmonics(upwards.map((torque, i) => half * (torque - downwards[i])))
	};
}

const addRipple = (ripple: Ripple, step: Ripple): Ripple => ({
	constant: ripple.constant.map((value, i) => value + RIPPLE_GAIN * step.constant[i]),
	withTorque: ripple.withTorque.map((value, i) => value + RIPPLE_GAIN * step.withTorque[i])
});

export async function findRipples(
	count: number,
	measure: (ripples: Ripple[]) => Promise<{ roughness: number; remaining: Ripple[] }>
) {
	let ripples = Array<Ripple>(count).fill(NO_RIPPLE);
	let best = { ripples, roughness: Infinity };
	for (let pass = 0; pass < RIPPLE_PASSES; pass++) {
		const { roughness, remaining } = await measure(ripples);
		if (roughness < best.roughness) {
			best = { ripples, roughness };
		}
		ripples = ripples.map((ripple, i) => addRipple(ripple, remaining[i]));
	}
	return best.ripples;
}

export async function findDeadTime(measure: (value: number) => Promise<number>) {
	const trials: { value: number; roughness: number }[] = [];
	for (const value of DEAD_TIMES) {
		trials.push({ value, roughness: await measure(value) });
	}
	const highestRoughness = Math.min(...trials.map(({ roughness }) => roughness)) * CLOSE_TO_BEST;
	return trials.find(({ roughness }) => roughness <= highestRoughness)!.value;
}

type Feel = { roughness: number; drag: number };

export function isImprovement(before: Feel, after: Feel) {
	const isSmoother = after.roughness < before.roughness && after.drag < before.drag * MAX_DRAG_GAIN;
	const isEasierToTurn =
		after.drag < before.drag * MAX_DRAG_SHARE &&
		after.roughness < before.roughness * MAX_ROUGHNESS_GAIN;
	return isSmoother || isEasierToTurn;
}

export async function findBackEmf(total: number, measure: (value: number) => Promise<number[]>) {
	const highestRoughness = (await measure(0)).map((roughness) => roughness * MAX_ROUGHNESS_GAIN);
	let best = 0;
	for (const share of BACK_EMF_SHARES) {
		const value = Math.round(total * share);
		if ((await measure(value)).some((roughness, i) => roughness > highestRoughness[i])) {
			break;
		}
		best = value;
	}
	return best;
}
