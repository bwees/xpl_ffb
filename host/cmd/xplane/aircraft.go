package main

/*
#include "XPLMDataAccess.h"
*/
import "C"

import (
	"math"

	"github.com/bwees/xpl_ffb/host/internal/flight"
	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

type controlRefs struct {
	override   C.XPLMDataRef
	deflection C.XPLMDataRef
	isOurs     bool
}

type aircraft struct {
	indicatedKnots, groundSpeed, normalG, angleOfAttack, stallWarning C.XPLMDataRef
	elevatorTrim, aileronTrim, onGround, paused                       C.XPLMDataRef
	controls                                                          [protocol.AxisCount]controlRefs
}

func findAircraft() *aircraft {
	a := &aircraft{
		indicatedKnots: find("sim/flightmodel/position/indicated_airspeed"),
		groundSpeed:    find("sim/flightmodel/position/groundspeed"),
		normalG:        find("sim/flightmodel/forces/g_nrml"),
		angleOfAttack:  find("sim/flightmodel/position/alpha"),
		stallWarning:   find("sim/aircraft/overflow/acf_stall_warn_alpha"),
		elevatorTrim:   find("sim/cockpit2/controls/elevator_trim"),
		aileronTrim:    find("sim/cockpit2/controls/aileron_trim"),
		onGround:       find("sim/flightmodel/failures/onground_any"),
		paused:         find("sim/time/paused"),
	}
	a.controls[protocol.Pitch] = controlRefs{
		override:   find("sim/operation/override/override_joystick_pitch"),
		deflection: find("sim/joystick/yoke_pitch_ratio"),
	}
	a.controls[protocol.Roll] = controlRefs{
		override:   find("sim/operation/override/override_joystick_roll"),
		deflection: find("sim/joystick/yoke_roll_ratio"),
	}
	return a
}

func find(path string) (ref C.XPLMDataRef) {
	withCString(path, func(text *C.char) { ref = C.XPLMFindDataRef(text) })
	if ref == nil {
		log("X-Plane has no " + path)
	}
	return ref
}

func (a *aircraft) data() flight.Data {
	return flight.Data{
		IndicatedKnots:      number(a.indicatedKnots),
		GroundSpeed:         number(a.groundSpeed),
		NormalG:             number(a.normalG),
		AngleOfAttack:       number(a.angleOfAttack),
		StallWarningDegrees: number(a.stallWarning),
		ElevatorTrim:        number(a.elevatorTrim),
		AileronTrim:         number(a.aileronTrim),
		OnGround:            C.XPLMGetDatai(a.onGround) != 0,
		Paused:              C.XPLMGetDatai(a.paused) != 0,
	}
}

// X-Plane can give NaN after a crash.
func number(ref C.XPLMDataRef) float64 {
	value := float64(C.XPLMGetDataf(ref))
	if math.IsNaN(value) || math.IsInf(value, 0) {
		return 0
	}
	return value
}

func (a *aircraft) control(controls [protocol.AxisCount]flight.Control) {
	for axis, control := range controls {
		refs := &a.controls[axis]
		refs.setOverride(control.IsKnown)
		if control.IsKnown {
			C.XPLMSetDataf(refs.deflection, C.float(control.Deflection))
		}
	}
}

func (a *aircraft) release() {
	for axis := range a.controls {
		a.controls[axis].setOverride(false)
	}
}

func (c *controlRefs) setOverride(isOurs bool) {
	if c.isOurs == isOurs {
		return
	}
	c.isOurs = isOurs
	value := C.int(0)
	if isOurs {
		value = 1
	}
	C.XPLMSetDatai(c.override, value)
}
