// Package flight changes the flight data of the simulator into forces on the stick.
package flight

import (
	"math"
	"math/rand/v2"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

const (
	percent                = 0.01
	stallShakeMinimumHertz = 4
	stallShakeMaximumHertz = 20
	fullShakeDegrees       = 4
	rumbleMinimumHertz     = 8
	rumbleMaximumHertz     = 25
	rumbleHertzPerMetre    = 0.5
	fullRumbleSpeed        = 25
	fullCentreForce        = 0.35
)

// Data has the signs of X-Plane: a positive value is nose up or right.
type Data struct {
	IndicatedKnots      float64 `json:"indicatedKnots"`
	GroundSpeed         float64 `json:"groundSpeed"`
	NormalG             float64 `json:"normalG"`
	AngleOfAttack       float64 `json:"angleOfAttack"`
	StallWarningDegrees float64 `json:"stallWarningDegrees"`
	ElevatorTrim        float64 `json:"elevatorTrim"`
	AileronTrim         float64 `json:"aileronTrim"`
	OnGround            bool    `json:"onGround"`
	Paused              bool    `json:"paused"`
}

func (d Data) trim(axis int) float64 {
	if axis == protocol.Pitch {
		return d.ElevatorTrim
	}
	return d.AileronTrim
}

func (t Tuning) axis(axis int) AxisTuning {
	if axis == protocol.Pitch {
		return t.Pitch
	}
	return t.Roll
}

func (t Tuning) Effects(data Data) protocol.Effects {
	var effects protocol.Effects
	for axis := range effects {
		tuning := t.axis(axis)
		partOfCruise := data.IndicatedKnots / t.CruiseKnots
		effects[axis] = protocol.AxisEffect{
			Stiffness:   protocol.Unsigned(tuning.spring(partOfCruise)),
			Centre:      protocol.Signed(t.centre(axis, data)),
			Damping:     protocol.Unsigned(tuning.Damping * percent),
			Friction:    protocol.Unsigned(tuning.Friction * percent),
			CentreForce: protocol.Unsigned(tuning.centreForce(partOfCruise)),
		}
		amplitude, hertz := t.shake(axis, data)
		effects[axis].ShakeAmplitude = protocol.Unsigned(amplitude)
		effects[axis].ShakeDecihertz = uint16(hertz * 10)
	}
	effects[protocol.Pitch].ConstantTorque = protocol.Signed(t.ForcePerG * percent * (1 - data.NormalG))
	return effects
}

// The force on a control surface increases with the square of the airspeed.
func (a AxisTuning) spring(partOfCruise float64) float64 {
	return (a.SpringParked + (a.SpringCruise-a.SpringParked)*partOfCruise*partOfCruise) * percent
}

// Without airspeed there is no force on a control surface, and the stick stays where it is.
func (a AxisTuning) centreForce(partOfCruise float64) float64 {
	part := partOfCruise / fullCentreForce
	return a.CentreForce * percent * min(part*part, 1)
}

func (t Tuning) centre(axis int, data Data) float64 {
	return t.axis(axis).Trim * percent * data.trim(axis)
}

func (t Tuning) shake(axis int, data Data) (amplitude, hertz float64) {
	switch {
	case data.Paused:
		return 0, 0
	case data.OnGround:
		level := min(data.GroundSpeed/fullRumbleSpeed, 1)
		return t.GroundRumble * percent * level, min(rumbleMinimumHertz+data.GroundSpeed*rumbleHertzPerMetre, rumbleMaximumHertz)
	case axis == protocol.Pitch:
		return t.stallShake(data)
	default:
		return 0, 0
	}
}

// The rough air of a stalled wing hits the elevator with no regular rhythm. StallShake is the mean amplitude.
func (t Tuning) stallShake(data Data) (amplitude, hertz float64) {
	level := min(max((data.AngleOfAttack-data.StallWarningDegrees)/fullShakeDegrees, 0), 1)
	return 2 * rand.Float64() * t.StallShake * percent * level,
		stallShakeMinimumHertz + rand.Float64()*(stallShakeMaximumHertz-stallShakeMinimumHertz)
}

// Deflection is the control input for the simulator. The simulator adds the trim to it, but the trim is already in the
// position of the stick.
func (t Tuning) Deflection(axis int, position float64, data Data) float64 {
	return math.Max(-1, math.Min(1, position-t.centre(axis, data)))
}
