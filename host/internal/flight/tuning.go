package flight

import (
	"errors"
	"fmt"
)

// AxisTuning is in percent. 100 is the torque limit of the stick, and for Trim it is the full travel of the stick.
type AxisTuning struct {
	SpringParked float64 `json:"springParked"`
	SpringCruise float64 `json:"springCruise"`
	CentreForce  float64 `json:"centreForce"`
	Damping      float64 `json:"damping"`
	Friction     float64 `json:"friction"`
	Trim         float64 `json:"trim"`
}

type Tuning struct {
	CruiseKnots  float64    `json:"cruiseKnots"`
	Pitch        AxisTuning `json:"pitch"`
	Roll         AxisTuning `json:"roll"`
	ForcePerG    float64    `json:"forcePerG"`
	StallShake   float64    `json:"stallShake"`
	GroundRumble float64    `json:"groundRumble"`
}

func DefaultTuning() Tuning {
	return Tuning{
		CruiseKnots:  140,
		Pitch:        AxisTuning{SpringParked: 20, SpringCruise: 120, Damping: 10, Friction: 3, Trim: 30},
		Roll:         AxisTuning{SpringParked: 15, SpringCruise: 80, Damping: 8, Friction: 3, Trim: 20},
		StallShake:   20,
		GroundRumble: 5,
	}
}

func (t Tuning) Validate() error {
	return errors.Join(
		within("cruiseKnots", t.CruiseKnots, 40, 500),
		t.Pitch.validate("pitch"),
		t.Roll.validate("roll"),
		within("forcePerG", t.ForcePerG, 0, 50),
		within("stallShake", t.StallShake, 0, 50),
		within("groundRumble", t.GroundRumble, 0, 50),
	)
}

func (a AxisTuning) validate(axis string) error {
	return errors.Join(
		within(axis+".springParked", a.SpringParked, 0, 200),
		within(axis+".springCruise", a.SpringCruise, 0, 400),
		within(axis+".centreForce", a.CentreForce, 0, 30),
		within(axis+".damping", a.Damping, 0, 50),
		within(axis+".friction", a.Friction, 0, 50),
		within(axis+".trim", a.Trim, 0, 100),
	)
}

func within(name string, value, minimum, maximum float64) error {
	if value >= minimum && value <= maximum {
		return nil
	}
	return fmt.Errorf("%s must be from %g to %g", name, minimum, maximum)
}
