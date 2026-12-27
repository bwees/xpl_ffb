import { expect, test } from 'vitest';
import {
	dragOf,
	findBackEmf,
	findDeadTime,
	findRipples,
	isImprovement,
	type Leg,
	type Ripple,
	rippleOf,
	roughnessOf
} from './motor-tuning';
import { ONE, RIPPLE_POINTS } from './protocol';

const TORQUE_LIMIT = 2000;
const TURNS_PER_FULL_SCALE = 0.15;

function leg(direction: 1 | -1, speed: number, millivolts: number, jump = 0): Leg {
	const samples = Array.from({ length: 200 }, (_, i) => {
		const moved = (direction * speed * i) / 100 + jump * Math.sin(i / 5);
		return {
			position: moved * ONE,
			velocity: 0,
			torque: ((direction * millivolts) / TORQUE_LIMIT) * ONE,
			rawEncoder: Math.round((((moved * TURNS_PER_FULL_SCALE) % 1) + 1) * 16384) % 16384,
			encoderErrors: 0,
			electricalAngle: 0
		};
	});
	return { amplitude: 1, settleStates: 40, direction, speed, samples };
}

test('roughness is zero at a constant speed and increases with jumps', () => {
	const smooth = roughnessOf([leg(1, 0.15, 0), leg(-1, 0.15, 0)]);
	expect(smooth).toBeCloseTo(0);
	expect(roughnessOf([leg(1, 0.15, 0, 0.01)])).toBeGreaterThan(0.2);
});

test('drag is the added torque for each added turn per second', () => {
	const at = (speed: number) => {
		const millivolts = 150 + 2400 * speed * TURNS_PER_FULL_SCALE;
		return [leg(1, speed, millivolts), leg(-1, speed, millivolts)];
	};
	expect(dragOf(at(0.5), at(1.5), TORQUE_LIMIT)).toBeCloseTo(2400, -2);
});

test('the ripple is found and removed', async () => {
	const real = (i: number) => {
		const angle = (2 * Math.PI * i) / RIPPLE_POINTS;
		return { constant: 60 * Math.sin(angle), withTorque: 40 * Math.cos(2 * angle) };
	};
	const legWith = (direction: 1 | -1, { constant, withTorque }: Ripple): Leg => {
		const samples = leg(direction, 0.15, 0).samples.map((sample, i) => {
			const point = i % RIPPLE_POINTS;
			const missing =
				real(point).constant -
				constant[point] +
				direction * (300 + real(point).withTorque - withTorque[point]);
			const electricalAngle = (point * 65536) / RIPPLE_POINTS;
			return { ...sample, electricalAngle, torque: (missing / TORQUE_LIMIT) * ONE };
		});
		return { ...leg(direction, 0.15, 0), settleStates: 8, samples };
	};
	const [found] = await findRipples(1, async ([ripple]) => {
		const remaining = rippleOf([legWith(1, ripple), legWith(-1, ripple)], TORQUE_LIMIT, false);
		return {
			roughness: Math.max(...remaining.constant, ...remaining.withTorque),
			remaining: [remaining]
		};
	});
	found.constant.forEach((value, i) => expect(value).toBeCloseTo(real(i).constant, -1));
	found.withTorque.forEach((value, i) => expect(value).toBeCloseTo(real(i).withTorque, -1));
});

test('back-EMF stops before the motion becomes rough', async () => {
	const measured: number[] = [];
	const found = await findBackEmf(1000, async (value) => {
		measured.push(value);
		return [1, value > 500 ? 2 : 1];
	});
	expect(found).toBe(450);
	expect(measured).toEqual([0, 250, 450, 650]);
});

test('a result can be a little worse in one value only when the other is better', () => {
	const before = { roughness: 0.08, drag: 2000 };
	expect(isImprovement(before, { roughness: 0.09, drag: 300 })).toBe(true);
	expect(isImprovement(before, { roughness: 0.09, drag: 2000 })).toBe(false);
	expect(isImprovement(before, { roughness: 0.11, drag: 300 })).toBe(false);
	expect(isImprovement(before, { roughness: 0.07, drag: 2200 })).toBe(true);
	expect(isImprovement(before, { roughness: 0.07, drag: 4000 })).toBe(false);
});

test('dead time is the lowest value that is close to the smoothest', async () => {
	expect(await findDeadTime(async (value) => Math.max(0.2, 0.2 + (4400 - value) / 5000))).toBe(
		4500
	);
});
