import { z } from 'zod';
import { reportErrors } from './report-errors';

const TUNING_PATH = '/api/tuning';
const FLIGHT_PATH = '/api/flight';
const POLL_MS = 200;

const axisTuningSchema = z.object({
	springParked: z.number(),
	springCruise: z.number(),
	centreForce: z.number(),
	damping: z.number(),
	friction: z.number(),
	trim: z.number()
});

const tuningSchema = z.object({
	cruiseKnots: z.number(),
	pitch: axisTuningSchema,
	roll: axisTuningSchema,
	forcePerG: z.number(),
	stallShake: z.number(),
	groundRumble: z.number()
});

const flightDataSchema = z.object({
	indicatedKnots: z.number(),
	normalG: z.number(),
	elevatorTrim: z.number(),
	isLive: z.boolean()
});

export type AxisTuning = z.infer<typeof axisTuningSchema>;
export type Tuning = z.infer<typeof tuningSchema>;
export type FlightData = z.infer<typeof flightDataSchema>;
export type AircraftTuning = Omit<Tuning, 'pitch' | 'roll'>;

const TUNED_AXES = ['pitch', 'roll'] as const;

async function request(path: string, init?: RequestInit): Promise<unknown> {
	const response = await fetch(path, init);
	if (!response.ok) {
		throw new Error(await response.text());
	}
	return response.json();
}

function putTuning(tuning: Tuning) {
	return request(TUNING_PATH, { method: 'PUT', body: JSON.stringify(tuning) });
}

export class Flight {
	tuning = $state<Tuning>();
	data = $state.raw<FlightData>();

	#isChanged = false;
	#isSaving = false;

	listen() {
		const poll = setInterval(() => this.#poll(), POLL_MS);
		return () => clearInterval(poll);
	}

	axis(axis: number) {
		return this.tuning?.[TUNED_AXES[axis]];
	}

	changeAxis(axis: number, key: keyof AxisTuning, value: number) {
		const tuning = this.axis(axis);
		if (tuning && tuning[key] !== value) {
			tuning[key] = value;
			this.#save();
		}
	}

	change(key: keyof AircraftTuning, value: number) {
		if (this.tuning && this.tuning[key] !== value) {
			this.tuning[key] = value;
			this.#save();
		}
	}

	importProfile(file: File) {
		return reportErrors(async () => {
			const profile = tuningSchema.safeParse(JSON.parse(await file.text()));
			if (!profile.success) {
				throw new Error(z.prettifyError(profile.error));
			}
			await putTuning(profile.data);
			this.tuning = profile.data;
		});
	}

	async #poll() {
		try {
			this.data = flightDataSchema.parse(await request(FLIGHT_PATH));
			this.tuning ??= tuningSchema.parse(await request(TUNING_PATH));
		} catch {
			this.data = undefined;
			this.tuning = undefined;
		}
	}

	async #save() {
		this.#isChanged = true;
		if (this.#isSaving) {
			return;
		}
		this.#isSaving = true;
		await reportErrors(async () => {
			while (this.#isChanged && this.tuning) {
				this.#isChanged = false;
				await putTuning(this.tuning);
			}
		});
		this.#isSaving = false;
	}
}
