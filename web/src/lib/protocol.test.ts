import { readFileSync } from 'node:fs';
import { expect, test } from 'vitest';
import {
	Command,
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
	MessageType,
	RIPPLE_CHUNK,
	RipplePart,
	StickState
} from './protocol';

const goldenFrames = new Map(
	readFileSync('../host/internal/protocol/testdata/frames.txt', 'utf8')
		.trim()
		.split('\n')
		.map((line) => line.split(' ') as [string, string])
);

const golden = (name: string) => Buffer.from(goldenFrames.get(name)!, 'hex');

const goldenView = (name: string) => {
	const bytes = golden(name);
	return new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
};

const RIPPLE_PLACE = { axis: 1, part: RipplePart.WithTorque, first: 32 };
const RIPPLE_VALUES = Array.from({ length: RIPPLE_CHUNK }, (_, i) => i * 7 - 100);

test('requests have the documented bytes', () => {
	const effects = [
		{
			stiffness: 20000,
			centre: -2500,
			damping: 1500,
			friction: 300,
			constantTorque: -4000,
			shakeAmplitude: 800,
			shakeDecihertz: 125,
			centreForce: 600
		},
		{
			stiffness: 65535,
			centre: 10000,
			damping: 0,
			friction: 0,
			constantTorque: 32767,
			shakeAmplitude: 0,
			shakeDecihertz: 0,
			centreForce: 0
		}
	];
	const requests = {
		set_effects: encodeSetEffects(7, effects),
		calibrate: encodeCommand(8, Command.Calibrate),
		get_setting: encodeGetSetting(9, 2),
		set_setting: encodeSetSetting(10, 1, 250),
		get_info: encodeGetInfo(11),
		get_ripple: encodeGetRipple(12, RIPPLE_PLACE),
		set_ripple: encodeSetRipple(12, RIPPLE_PLACE, RIPPLE_VALUES)
	};
	for (const [name, frame] of Object.entries(requests)) {
		expect(Buffer.from(frame).toString('hex'), name).toBe(goldenFrames.get(name));
	}
});

test('device frames are decoded', () => {
	expect(decodeState(goldenView('state'))).toEqual({
		state: StickState.Active,
		fault: 0,
		hostActive: true,
		effectsSequence: 7,
		axes: [
			{
				position: -5000,
				velocity: 1500,
				torque: -10000,
				rawEncoder: 16383,
				encoderErrors: 70000,
				electricalAngle: 0x4000
			},
			{
				position: 10000,
				velocity: -32768,
				torque: 2500,
				rawEncoder: 1,
				encoderErrors: 0,
				electricalAngle: 0xc000
			}
		],
		rawButtons: { top: 0x8001, bottom: 0x0020 },
		longestTickMicroseconds: 42,
		lateTicks: 3
	});
	expect(decodeInfo(goldenView('info'))).toEqual({
		firmwareMajor: 1,
		firmwareMinor: 0,
		torqueLimitMillivolts: 2500,
		maximumMillivolts: 4500,
		axes: [
			{ hasMotor: true, isCalibrated: true, halfTravelCentidegrees: 7450 },
			{ hasMotor: false, isCalibrated: false, halfTravelCentidegrees: 0 }
		]
	});
	expect(decodeSetting(goldenView('setting'))).toEqual({
		id: 2,
		value: 3500,
		minimum: 0,
		maximum: 6000
	});
	expect(decodeRipple(goldenView('ripple'))).toEqual(RIPPLE_VALUES);
	expect(decodeResult(goldenView('result'))).toEqual({
		requestType: MessageType.SetSetting,
		code: 3
	});
});
