import { SvelteMap } from 'svelte/reactivity';
import { toast } from 'svelte-sonner';
import type { Channel } from './buttons';
import { clamp, type Ripple } from './motor-tuning';
import {
	type AxisEffect,
	Command,
	decodeHeader,
	decodeInfo,
	decodeResult,
	decodeRipple,
	decodeSetting,
	decodeState,
	encodeCommand,
	encodeGetInfo,
	encodeGetRipple,
	encodeGetSetting,
	encodeSetEffects,
	encodeSetRipple,
	encodeSetSetting,
	type Info,
	MessageType,
	ONE,
	PROTOCOL_VERSION,
	RESULT_NAMES,
	RIPPLE_CHUNK,
	RIPPLE_POINTS,
	RIPPLE_STEP_MILLIVOLTS,
	RipplePart,
	type Setting,
	type State,
	StickState
} from './protocol';
import { reportErrors } from './report-errors';
import { INVERT_SETTINGS, SETTINGS } from './settings';
import type { Frame, StickLink } from './stick-link';

const REPLY_TIMEOUT_MS = 500;
const STATES_PER_EFFECT = 2;
const STATES_PER_INFO = 20;
const PERCENT = ONE / 100;
const DECIHERTZ = 10;
const INT8_MAX = 127;

const ENERGISED = [StickState.MotorCheck, StickState.Active, StickState.Calibrating];

export type EffectSliders = {
	stiffness: number;
	centre: number;
	centreForce: number;
	damping: number;
	friction: number;
	constantTorque: number;
	shakeAmplitude: number;
	shakeHertz: number;
};

const defaultSliders = (): EffectSliders => ({
	stiffness: 100,
	centre: 0,
	centreForce: 0,
	damping: 5,
	friction: 0,
	constantTorque: 0,
	shakeAmplitude: 0,
	shakeHertz: 12
});

const toEffect = (sliders: EffectSliders): AxisEffect => ({
	stiffness: sliders.stiffness * PERCENT,
	centre: sliders.centre * PERCENT,
	centreForce: sliders.centreForce * PERCENT,
	damping: sliders.damping * PERCENT,
	friction: sliders.friction * PERCENT,
	constantTorque: sliders.constantTorque * PERCENT,
	shakeAmplitude: sliders.shakeAmplitude * PERCENT,
	shakeDecihertz: sliders.shakeHertz * DECIHERTZ
});

export class Stick {
	readonly effects = $state([defaultSliders(), defaultSliders()]);
	readonly settings = new SvelteMap<number, Setting>();

	state = $state.raw<State>();
	info = $state.raw<Info>();
	isConnected = $state(false);
	sendsEffects = $state(false);

	readonly isEnergised = $derived(!!this.state && ENERGISED.includes(this.state.state));

	readonly #link: StickLink;
	#sequence = 0;
	#stateCount = 0;
	#replies: Partial<Record<number, (frame: DataView) => void>> = {};
	#nextState?: PromiseWithResolvers<State>;
	#drivenEffects?: AxisEffect[];

	constructor(link: StickLink) {
		this.#link = link;
	}

	get isSupported() {
		return this.#link.isSupported;
	}

	get connect() {
		const { connect } = this.#link;
		return connect && (() => reportErrors(connect));
	}

	listen() {
		return this.#link.listen({
			onOpen: this.#onOpen,
			onClose: this.#onClose,
			onFrame: this.#onFrame
		});
	}

	start = () => reportErrors(() => this.#command(Command.MotorsOn));

	stop = () => {
		this.sendsEffects = false;
		return reportErrors(() => this.#command(Command.MotorsOff));
	};

	calibrate = () => {
		this.sendsEffects = false;
		return reportErrors(() => this.#command(Command.Calibrate));
	};

	save = () =>
		reportErrors(async () => {
			await this.#command(Command.SaveSettings);
			toast.success('Saved');
		});

	saveAndRestart = () =>
		reportErrors(async () => {
			await this.#command(Command.MotorsOff);
			while (this.isEnergised) {
				await this.nextState();
			}
			await this.#command(Command.SaveSettings);
			await this.#command(Command.MotorsOn);
			toast.success('Saved');
		});

	changeSetting = (id: number, value: number) => reportErrors(() => this.writeSetting(id, value));

	async writeSetting(id: number, value: number) {
		try {
			await this.#request((sequence) => encodeSetSetting(sequence, id, value));
		} finally {
			await this.#loadSetting(id);
		}
	}

	async readRipple(axis: number): Promise<Ripple> {
		const readPart = async (part: RipplePart) => {
			const points: number[] = [];
			for (let first = 0; first < RIPPLE_POINTS; first += RIPPLE_CHUNK) {
				const place = { axis, part, first };
				points.push(
					...decodeRipple(await this.#request((sequence) => encodeGetRipple(sequence, place)))
				);
			}
			return points.map((point) => point * RIPPLE_STEP_MILLIVOLTS);
		};
		return {
			constant: await readPart(RipplePart.Constant),
			withTorque: await readPart(RipplePart.WithTorque)
		};
	}

	async writeRipple(axis: number, { constant, withTorque }: Ripple) {
		const writePart = async (part: RipplePart, millivolts: number[]) => {
			const points = millivolts.map((value) =>
				clamp(Math.round(value / RIPPLE_STEP_MILLIVOLTS), -INT8_MAX, INT8_MAX)
			);
			for (let first = 0; first < RIPPLE_POINTS; first += RIPPLE_CHUNK) {
				await this.#request((sequence) =>
					encodeSetRipple(
						sequence,
						{ axis, part, first },
						points.slice(first, first + RIPPLE_CHUNK)
					)
				);
			}
		};
		await writePart(RipplePart.Constant, constant);
		await writePart(RipplePart.WithTorque, withTorque);
	}

	nextState() {
		this.#nextState ??= Promise.withResolvers<State>();
		return this.#nextState.promise;
	}

	drive(effects?: AxisEffect[]) {
		this.#drivenEffects = effects;
	}

	changeEffect(axis: number, key: keyof EffectSliders, value: number) {
		if (this.effects[axis][key] !== value) {
			this.effects[axis][key] = value;
			this.sendsEffects = true;
		}
	}

	isPressed({ board, channel }: Channel) {
		return (((this.state?.rawButtons[board] ?? 0) >> channel) & 1) === 1;
	}

	#onOpen = async () => {
		this.isConnected = true;
		await this.#loadInfo();
		for (const { id } of [...SETTINGS, ...INVERT_SETTINGS]) {
			await this.#loadSetting(id);
		}
	};

	#onClose = () => {
		this.#nextState?.reject(new Error('The stick is not connected'));
		this.#nextState = undefined;
		this.#drivenEffects = undefined;
		this.#replies = {};
		this.settings.clear();
		this.state = undefined;
		this.info = undefined;
		this.isConnected = false;
		this.sendsEffects = false;
	};

	#onFrame = (data: DataView) => {
		const { version, type, sequence } = decodeHeader(data);
		if (version === PROTOCOL_VERSION && type === MessageType.State) {
			this.state = decodeState(data);
			this.#onState();
			this.#nextState?.resolve(this.state);
			this.#nextState = undefined;
		} else {
			this.#replies[sequence]?.(data);
		}
	};

	#onState() {
		this.#stateCount++;
		const effects =
			this.#drivenEffects ?? (this.sendsEffects ? this.effects.map(toEffect) : undefined);
		if (effects && this.#stateCount % STATES_PER_EFFECT === 0) {
			reportErrors(async () => {
				try {
					await this.#link.send(encodeSetEffects(this.#nextSequence(), effects));
				} catch (error) {
					this.sendsEffects = false;
					throw error;
				}
			});
		}
		if (this.#stateCount % STATES_PER_INFO === 0) {
			this.#loadInfo().catch(() => {});
		}
	}

	#nextSequence() {
		this.#sequence = (this.#sequence + 1) & 0xff;
		return this.#sequence;
	}

	async #request(encode: (sequence: number) => Frame) {
		const sequence = this.#nextSequence();
		const { promise, resolve, reject } = Promise.withResolvers<DataView>();
		const timeout = setTimeout(
			() => reject(new Error('The stick did not reply')),
			REPLY_TIMEOUT_MS
		);
		this.#replies[sequence] = resolve;
		try {
			await this.#link.send(encode(sequence));
			const reply = await promise;
			const { version, type } = decodeHeader(reply);
			if (version !== PROTOCOL_VERSION) {
				throw new Error(`The stick uses protocol version ${version}`);
			}
			if (type === MessageType.Result) {
				const { code } = decodeResult(reply);
				if (code !== 0) {
					throw new Error(RESULT_NAMES[code]);
				}
			}
			return reply;
		} finally {
			clearTimeout(timeout);
			delete this.#replies[sequence];
		}
	}

	async #command(command: Command) {
		await this.#request((sequence) => encodeCommand(sequence, command));
	}

	async #loadInfo() {
		this.info = decodeInfo(await this.#request(encodeGetInfo));
	}

	async #loadSetting(id: number) {
		const setting = decodeSetting(
			await this.#request((sequence) => encodeGetSetting(sequence, id))
		);
		this.settings.set(id, setting);
	}
}
