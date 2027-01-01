import { toast } from 'svelte-sonner';
import {
	BACK_EMF_TRIALS,
	clamp,
	DEAD_TIME_MARGIN,
	DEAD_TIME_TRIALS,
	DRAG_SWEEPS,
	dragOf,
	findBackEmf,
	findDeadTime,
	findRipples,
	isImprovement,
	NO_RIPPLE,
	type Leg,
	type Ripple,
	RIPPLE_PASSES,
	RIPPLE_SWEEP,
	rippleOf,
	roughnessOf,
	SLOW_SWEEP,
	statesFor,
	type Sweep,
	traceOf
} from './motor-tuning';
import { type AxisEffect, type AxisState, FAULT_NAMES, ONE, StickState } from './protocol';
import { INVERT_SETTINGS, SettingId } from './settings';
import type { Stick } from './stick.svelte';

const STIFF_MILLIVOLTS = { stiffness: 12000, damping: 800 };
const SOFT_SPRING = { stiffness: 2 * ONE, damping: ONE / 20 };
const MAX_GAIN = 0xffff;
const APPROACH_SPEED = 0.5;
const TOTAL_SWEEPS =
	2 * (1 + DRAG_SWEEPS.length) + DEAD_TIME_TRIALS + RIPPLE_PASSES + 2 * BACK_EMF_TRIALS;

const NO_EFFECT: AxisEffect = {
	stiffness: 0,
	centre: 0,
	centreForce: 0,
	damping: 0,
	friction: 0,
	constantTorque: 0,
	shakeAmplitude: 0,
	shakeDecihertz: 0
};

type Spring = Pick<AxisEffect, 'stiffness' | 'damping'>;
type Tuning = { deadTime: number; ripples: Ripple[]; backEmf: number };
export type TuningResult = Tuning & { roughness: number; drag: number; trace: number[] };
export type Version = 'before' | 'after';
export type TuningResults = Record<Version, TuningResult>;

export class AutoTune {
	phase = $state<'closed' | 'ready' | 'measuring' | 'review'>('closed');
	results = $state.raw<TuningResults>();
	live = $state<Version>('after');

	readonly #stick: Stick;
	#centres: number[] = [];
	#sweeps = $state(0);
	readonly isBetter = $derived(
		!!this.results && isImprovement(this.results.before, this.results.after)
	);
	readonly progress = $derived((this.#sweeps / TOTAL_SWEEPS) * 100);

	constructor(stick: Stick) {
		this.#stick = stick;
	}

	open = () => (this.phase = 'ready');

	stop = () => this.#stick.stop();

	measure = async () => {
		this.#sweeps = 0;
		this.phase = 'measuring';
		let original: Tuning | undefined;
		try {
			original = await this.#tuning();
			const { axes } = await this.#nextState();
			this.#centres = axes.map(({ position }) => position / ONE);
			const before = await this.#measureResult();
			await this.#writeRipples(this.#motors().map(() => NO_RIPPLE));
			await this.#tuneSettings(before.backEmf + before.drag);
			this.results = { before, after: await this.#measureResult() };
			this.live = 'after';
			this.phase = 'review';
		} catch (error) {
			this.phase = 'closed';
			toast.error(error instanceof Error ? error.message : String(error));
			if (original) {
				await this.#apply(original).catch(() => {});
			}
		} finally {
			this.#stick.drive();
		}
	};

	compare = async (version: Version) => {
		try {
			await this.#apply(this.results![version]);
			this.live = version;
			return true;
		} catch (error) {
			toast.error(error instanceof Error ? error.message : String(error));
			return false;
		}
	};

	discard = async () => {
		await this.compare('before');
		this.phase = 'closed';
	};

	approve = async () => {
		if (await this.compare('after')) {
			this.phase = 'closed';
			await this.#stick.saveAndRestart();
		}
	};

	#setting(id: SettingId) {
		const setting = this.#stick.settings.get(id);
		if (!setting) {
			throw new Error('The stick is not connected');
		}
		return setting;
	}

	async #tuning(): Promise<Tuning> {
		const ripples: Ripple[] = [];
		for (const axis of this.#motors()) {
			ripples.push(await this.#stick.readRipple(axis));
		}
		return {
			ripples,
			deadTime: this.#setting(SettingId.DeadTime).value,
			backEmf: this.#setting(SettingId.BackEmf).value
		};
	}

	async #write(id: SettingId, value: number) {
		const { minimum, maximum } = this.#setting(id);
		await this.#stick.writeSetting(id, clamp(value, minimum, maximum));
	}

	async #apply({ deadTime, ripples, backEmf }: Tuning) {
		await this.#write(SettingId.DeadTime, deadTime);
		await this.#write(SettingId.BackEmf, backEmf);
		await this.#writeRipples(ripples);
	}

	async #writeRipples(ripples: Ripple[]) {
		for (const [i, axis] of this.#motors().entries()) {
			await this.#stick.writeRipple(axis, ripples[i]);
		}
	}

	async #tuneSettings(totalBackEmf: number) {
		await this.#write(SettingId.BackEmf, 0);
		const smoothest = await findDeadTime((value) => this.#roughnessWith(SettingId.DeadTime, value));
		const deadTime = smoothest - DEAD_TIME_MARGIN;
		await this.#write(SettingId.DeadTime, deadTime);

		const motors = this.#motors();
		const { value: limit } = this.#setting(SettingId.TorqueLimit);
		const ripples = await findRipples(motors.length, async (candidates) => {
			await this.#writeRipples(candidates);
			const legs = await this.#sweep(RIPPLE_SWEEP);
			return {
				roughness: roughnessOf(legs.flat()),
				remaining: motors.map((axis, i) => rippleOf(legs[i], limit, this.#isInverted(axis)))
			};
		});
		await this.#writeRipples(ripples);

		await this.#write(SettingId.DeadTime, smoothest);
		const backEmf = await findBackEmf(totalBackEmf, async (value) => [
			await this.#roughnessWith(SettingId.BackEmf, value),
			await this.#roughnessWith(SettingId.BackEmf, value, SOFT_SPRING)
		]);
		await this.#write(SettingId.BackEmf, backEmf);
		await this.#write(SettingId.DeadTime, deadTime);
	}

	#isInverted(axis: number) {
		return this.#setting(INVERT_SETTINGS[axis].id).value !== 0;
	}

	async #roughnessWith(id: SettingId, value: number, spring?: Spring) {
		await this.#write(id, value);
		return roughnessOf((await this.#sweep(SLOW_SWEEP, spring)).flat());
	}

	async #measureResult(): Promise<TuningResult> {
		const slow = await this.#sweep(SLOW_SWEEP);
		const [low, high] = [await this.#sweep(DRAG_SWEEPS[0]), await this.#sweep(DRAG_SWEEPS[1])];
		const { value: limit } = this.#setting(SettingId.TorqueLimit);
		return {
			...(await this.#tuning()),
			roughness: roughnessOf(slow.flat()),
			drag: dragOf(low.flat(), high.flat(), limit),
			trace: traceOf(slow[0][0])
		};
	}

	async #sweep(sweep: Sweep, spring = this.#stiffSpring()): Promise<Leg[][]> {
		const { amplitude, speed } = sweep;
		const motors = this.#motors();
		await this.#moveTo(-amplitude, APPROACH_SPEED, spring);
		const legs: Leg[][] = motors.map(() => []);
		for (const direction of [1, -1] as const) {
			const states = await this.#moveTo(direction * amplitude, speed, spring);
			motors.forEach((axis, i) =>
				legs[i].push({ ...sweep, direction, samples: states.map((axes) => axes[axis]) })
			);
		}
		this.#sweeps++;
		return legs;
	}

	async #moveTo(target: number, speed: number, spring: Spring) {
		const from = this.#centres;
		const distance = Math.max(...this.#motors().map((axis) => Math.abs(target - from[axis])));
		const count = statesFor(distance, speed);
		const states: AxisState[][] = [];
		for (let i = 1; i <= count; i++) {
			this.#centres = from.map((start) => start + ((target - start) * i) / count);
			this.#stick.drive(
				this.#centres.map((centre) => ({ ...NO_EFFECT, ...spring, centre: centre * ONE }))
			);
			states.push((await this.#nextState()).axes);
		}
		return states;
	}

	#motors() {
		const axes = this.#stick.info?.axes ?? [];
		return axes.flatMap(({ hasMotor }, axis) => (hasMotor ? [axis] : []));
	}

	#stiffSpring(): Spring {
		const { value: limit } = this.#setting(SettingId.TorqueLimit);
		const gain = (millivolts: number) => Math.min(MAX_GAIN, (millivolts / limit) * ONE);
		return {
			stiffness: gain(STIFF_MILLIVOLTS.stiffness),
			damping: gain(STIFF_MILLIVOLTS.damping)
		};
	}

	async #nextState() {
		const state = await this.#stick.nextState();
		if (state.state === StickState.Fault) {
			throw new Error(FAULT_NAMES[state.fault]);
		}
		if (state.state !== StickState.Active) {
			throw new Error('The motors are off');
		}
		return state;
	}
}
