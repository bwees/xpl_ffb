export const PROTOCOL_VERSION = 2;
export const FRAME_SIZE = 64;
export const ONE = 10000;
export const AXES = ['Pitch', 'Roll'] as const;

const HEADER_SIZE = 4;
const EFFECT_SIZE = 16;
const AXIS_STATES = 4;
const AXIS_STATE_SIZE = 12;
const ELECTRICAL_ANGLES = 36;
const AXIS_INFO_SIZE = 4;

export enum MessageType {
	SetEffects = 0x01,
	Command = 0x02,
	GetSetting = 0x03,
	SetSetting = 0x04,
	GetInfo = 0x05,
	GetRipple = 0x06,
	SetRipple = 0x07,
	State = 0x81,
	Info = 0x82,
	Setting = 0x83,
	Result = 0x84,
	Ripple = 0x85
}

export enum Command {
	MotorsOn = 1,
	MotorsOff = 2,
	Calibrate = 3,
	SaveSettings = 4
}

export enum StickState {
	MotorsOff,
	NotCalibrated,
	MotorCheck,
	Active,
	Calibrating,
	CalibrationDone,
	Fault
}

export const STATE_NAMES = [
	'Motors off',
	'Not calibrated',
	'Motor check',
	'Active',
	'Calibrating',
	'Calibration done',
	'Fault'
];

export const FAULT_NAMES = [
	'None',
	'Encoder lost',
	'Loop late',
	'Too fast',
	'Outside travel',
	'Motor does not respond',
	'Motor misaligned',
	'Calibration: no motion',
	'Calibration: no end stop',
	'Calibration: motion not consistent',
	'Calibration: host stopped'
];

export const RESULT_NAMES = [
	'OK',
	'Wrong protocol version',
	'Unknown message',
	'Invalid value',
	'Motors are on',
	'Busy'
];

export type AxisEffect = {
	stiffness: number;
	centre: number;
	damping: number;
	friction: number;
	constantTorque: number;
	shakeAmplitude: number;
	shakeDecihertz: number;
	centreForce: number;
};

export enum RipplePart {
	Constant,
	WithTorque
}

export const RIPPLE_POINTS = 64;
export const RIPPLE_CHUNK = 32;
export const RIPPLE_STEP_MILLIVOLTS = 4;

export type RipplePlace = { axis: number; part: RipplePart; first: number };

export type AxisState = ReturnType<typeof decodeAxisState>;
export type State = ReturnType<typeof decodeState>;
export type Info = ReturnType<typeof decodeInfo>;
export type Setting = ReturnType<typeof decodeSetting>;

function encode(type: MessageType, sequence: number, write?: (payload: DataView) => void) {
	const frame = new Uint8Array(FRAME_SIZE);
	frame.set([PROTOCOL_VERSION, type, sequence]);
	write?.(new DataView(frame.buffer, HEADER_SIZE));
	return frame;
}

export function encodeSetEffects(sequence: number, effects: AxisEffect[]) {
	return encode(MessageType.SetEffects, sequence, (payload) => {
		effects.forEach((effect, axis) => {
			const offset = axis * EFFECT_SIZE;
			payload.setUint16(offset, effect.stiffness, true);
			payload.setInt16(offset + 2, effect.centre, true);
			payload.setUint16(offset + 4, effect.damping, true);
			payload.setUint16(offset + 6, effect.friction, true);
			payload.setInt16(offset + 8, effect.constantTorque, true);
			payload.setUint16(offset + 10, effect.shakeAmplitude, true);
			payload.setUint16(offset + 12, effect.shakeDecihertz, true);
			payload.setUint16(offset + 14, effect.centreForce, true);
		});
	});
}

export function encodeCommand(sequence: number, command: Command) {
	return encode(MessageType.Command, sequence, (payload) => payload.setUint8(0, command));
}

export function encodeGetSetting(sequence: number, id: number) {
	return encode(MessageType.GetSetting, sequence, (payload) => payload.setUint8(0, id));
}

export function encodeSetSetting(sequence: number, id: number, value: number) {
	return encode(MessageType.SetSetting, sequence, (payload) => {
		payload.setUint8(0, id);
		payload.setInt32(4, value, true);
	});
}

export function encodeGetInfo(sequence: number) {
	return encode(MessageType.GetInfo, sequence);
}

function writeRipplePlace(payload: DataView, { axis, part, first }: RipplePlace) {
	payload.setUint8(0, axis);
	payload.setUint8(1, part);
	payload.setUint8(2, first);
}

export function encodeGetRipple(sequence: number, place: RipplePlace) {
	return encode(MessageType.GetRipple, sequence, (payload) => writeRipplePlace(payload, place));
}

export function encodeSetRipple(sequence: number, place: RipplePlace, points: number[]) {
	return encode(MessageType.SetRipple, sequence, (payload) => {
		writeRipplePlace(payload, place);
		points.forEach((point, i) => payload.setInt8(4 + i, point));
	});
}

export function decodeHeader(frame: DataView) {
	return {
		version: frame.getUint8(0),
		type: frame.getUint8(1) as MessageType,
		sequence: frame.getUint8(2)
	};
}

function payloadOf(frame: DataView) {
	return new DataView(frame.buffer, frame.byteOffset + HEADER_SIZE);
}

function decodeAxisState(payload: DataView, axis: number) {
	const offset = AXIS_STATES + axis * AXIS_STATE_SIZE;
	return {
		position: payload.getInt16(offset, true),
		velocity: payload.getInt16(offset + 2, true),
		torque: payload.getInt16(offset + 4, true),
		rawEncoder: payload.getUint16(offset + 6, true),
		encoderErrors: payload.getUint32(offset + 8, true),
		electricalAngle: payload.getUint16(ELECTRICAL_ANGLES + 2 * axis, true)
	};
}

export function decodeState(frame: DataView) {
	const payload = payloadOf(frame);
	return {
		state: payload.getUint8(0) as StickState,
		fault: payload.getUint8(1),
		hostActive: payload.getUint8(2) !== 0,
		effectsSequence: payload.getUint8(3),
		axes: AXES.map((_, axis) => decodeAxisState(payload, axis)),
		rawButtons: { top: payload.getUint16(28, true), bottom: payload.getUint16(30, true) },
		longestTickMicroseconds: payload.getUint16(32, true),
		lateTicks: payload.getUint16(34, true)
	};
}

export function decodeInfo(frame: DataView) {
	const payload = payloadOf(frame);
	return {
		firmwareMajor: payload.getUint8(0),
		firmwareMinor: payload.getUint8(1),
		torqueLimitMillivolts: payload.getUint16(2, true),
		maximumMillivolts: payload.getUint16(4, true),
		axes: AXES.map((_, axis) => {
			const offset = 6 + axis * AXIS_INFO_SIZE;
			return {
				hasMotor: payload.getUint8(offset) !== 0,
				isCalibrated: payload.getUint8(offset + 1) !== 0,
				halfTravelCentidegrees: payload.getUint16(offset + 2, true)
			};
		})
	};
}

export function decodeSetting(frame: DataView) {
	const payload = payloadOf(frame);
	return {
		id: payload.getUint8(0),
		value: payload.getInt32(4, true),
		minimum: payload.getInt32(8, true),
		maximum: payload.getInt32(12, true)
	};
}

export function decodeRipple(frame: DataView) {
	const payload = payloadOf(frame);
	return Array.from({ length: RIPPLE_CHUNK }, (_, i) => payload.getInt8(4 + i));
}

export function decodeResult(frame: DataView) {
	const payload = payloadOf(frame);
	return { requestType: payload.getUint8(0) as MessageType, code: payload.getUint8(1) };
}
