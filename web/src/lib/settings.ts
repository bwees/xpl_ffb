export enum SettingId {
	TorqueLimit,
	BackEmf,
	DeadTime,
	Calibration,
	InvertPitch,
	InvertRoll,
	DefaultStiffness,
	DefaultDamping,
	DefaultFriction
}

export const SETTINGS = [
	{ id: SettingId.TorqueLimit, label: 'Torque limit', unit: 'mV' },
	{ id: SettingId.Calibration, label: 'Calibration', unit: 'mV' },
	{ id: SettingId.BackEmf, label: 'Back-EMF', unit: 'mV/rps' },
	{ id: SettingId.DeadTime, label: 'Dead time', unit: 'ns' },
	{ id: SettingId.DefaultStiffness, label: 'Default stiffness', unit: '' },
	{ id: SettingId.DefaultDamping, label: 'Default damping', unit: '' },
	{ id: SettingId.DefaultFriction, label: 'Default friction', unit: '' }
];

export const INVERT_SETTINGS = [
	{ id: SettingId.InvertPitch, label: 'Invert pitch' },
	{ id: SettingId.InvertRoll, label: 'Invert roll' }
];
