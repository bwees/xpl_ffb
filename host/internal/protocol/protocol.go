// Package protocol is the host side of docs/protocol.md.
package protocol

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"math"
)

const (
	Version   = 2
	FrameSize = 64
	One       = 10000
	AxisCount = 2
	Pitch     = 0
	Roll      = 1

	headerSize = 4
)

type MessageType uint8

const (
	TypeSetEffects MessageType = 0x01
	TypeCommand    MessageType = 0x02
	TypeGetSetting MessageType = 0x03
	TypeSetSetting MessageType = 0x04
	TypeGetInfo    MessageType = 0x05
	TypeState      MessageType = 0x81
	TypeInfo       MessageType = 0x82
	TypeSetting    MessageType = 0x83
	TypeResult     MessageType = 0x84
)

type CommandCode uint8

const (
	MotorsOn CommandCode = iota + 1
	MotorsOff
	Calibrate
	SaveSettings
	EnterBootloader
)

type StateCode uint8

const (
	StateMotorsOff StateCode = iota
	StateNotCalibrated
	StateMotorCheck
	StateActive
	StateCalibrating
	StateCalibrationDone
	StateFault
)

func (s StateCode) String() string {
	return name(uint8(s), "motors off", "not calibrated", "motor check", "active", "calibrating", "calibration done", "fault")
}

func (s StateCode) IsEnergised() bool {
	return s == StateMotorCheck || s == StateActive || s == StateCalibrating
}

type FaultCode uint8

func (f FaultCode) String() string {
	return name(uint8(f), "none", "encoder lost", "loop late", "too fast", "outside travel", "motor does not respond",
		"motor is misaligned", "calibration: no motion", "calibration: no end stop", "calibration: motion is not consistent",
		"calibration: host stopped")
}

type ResultCode uint8

const ResultOk ResultCode = 0

func (r ResultCode) String() string {
	return name(uint8(r), "ok", "wrong protocol version", "unknown message", "invalid value", "motors are on", "busy")
}

var SettingNames = []string{
	"torque-limit-mv", "back-emf-mv-per-rps", "dead-time-ns", "calibration-mv",
	"pitch-inverted", "roll-inverted", "default-stiffness", "default-damping", "default-friction",
}

func name(value uint8, names ...string) string {
	if int(value) < len(names) {
		return names[value]
	}
	return fmt.Sprintf("unknown (%d)", value)
}

type Frame [FrameSize]byte

type Header struct {
	Version  uint8
	Type     MessageType
	Sequence uint8
	_        uint8
}

type AxisEffect struct {
	Stiffness      uint16
	Centre         int16
	Damping        uint16
	Friction       uint16
	ConstantTorque int16
	ShakeAmplitude uint16
	ShakeDecihertz uint16
	CentreForce    uint16
}

type Effects [AxisCount]AxisEffect

func Unsigned(value float64) uint16 {
	return uint16(min(max(math.Round(value*One), 0), math.MaxUint16))
}

func Signed(value float64) int16 {
	return int16(min(max(math.Round(value*One), math.MinInt16), math.MaxInt16))
}

type Command struct {
	Code CommandCode
}

type SettingRequest struct {
	ID    uint8
	_     [3]uint8
	Value int32
}

type AxisState struct {
	Position      int16
	Velocity      int16
	Torque        int16
	RawEncoder    uint16
	EncoderErrors uint32
}

type State struct {
	State                   StateCode
	Fault                   FaultCode
	HostActive              bool
	EffectsSequence         uint8
	Axes                    [AxisCount]AxisState
	RawButtonsTop           uint16
	RawButtonsBottom        uint16
	LongestTickMicroseconds uint16
	LateTicks               uint16
	ElectricalAngles        [AxisCount]uint16
}

type AxisInfo struct {
	HasMotor               bool
	IsCalibrated           bool
	HalfTravelCentidegrees uint16
}

type Info struct {
	FirmwareMajor         uint8
	FirmwareMinor         uint8
	TorqueLimitMillivolts uint16
	MaximumMillivolts     uint16
	Axes                  [AxisCount]AxisInfo
}

type Setting struct {
	ID      uint8
	_       [3]uint8
	Value   int32
	Minimum int32
	Maximum int32
}

type Result struct {
	RequestType MessageType
	Code        ResultCode
}

type Empty struct{}

func Encode(messageType MessageType, sequence uint8, payload any) (Frame, error) {
	var frame Frame
	header := Header{Version: Version, Type: messageType, Sequence: sequence}
	if _, err := binary.Encode(frame[:headerSize], binary.LittleEndian, header); err != nil {
		return frame, err
	}
	_, err := binary.Encode(frame[headerSize:], binary.LittleEndian, payload)
	return frame, err
}

func DecodeHeader(frame Frame) (Header, error) {
	header, err := decode[Header](frame[:])
	if err == nil && header.Version != Version {
		err = fmt.Errorf("the device uses protocol version %d, and this tool uses version %d", header.Version, Version)
	}
	return header, err
}

func DecodePayload[Payload any](frame Frame) (Payload, error) {
	return decode[Payload](frame[headerSize:])
}

func decode[Value any](data []byte) (Value, error) {
	var value Value
	err := binary.Read(bytes.NewReader(data), binary.LittleEndian, &value)
	return value, err
}
