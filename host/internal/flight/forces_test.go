package flight

import (
	"encoding/json"
	"errors"
	"math"
	"os"
	"path/filepath"
	"testing"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

func TestSpringIncreasesWithTheSquareOfTheAirspeed(t *testing.T) {
	tuning := Tuning{CruiseKnots: 100, Pitch: AxisTuning{SpringParked: 20, SpringCruise: 120}}
	for knots, want := range map[float64]uint16{0: 2000, 50: 4500, 100: 12000, 1000: math.MaxUint16} {
		if got := tuning.Effects(Data{IndicatedKnots: knots})[protocol.Pitch].Stiffness; got != want {
			t.Errorf("stiffness at %g kt: %d, want %d", knots, got, want)
		}
	}
}

func TestCentreForceStartsWithTheAirspeed(t *testing.T) {
	tuning := Tuning{CruiseKnots: 100, Roll: AxisTuning{CentreForce: 8}}
	for knots, want := range map[float64]uint16{0: 0, 17.5: 200, 35: 800, 100: 800} {
		if got := tuning.Effects(Data{IndicatedKnots: knots})[protocol.Roll].CentreForce; got != want {
			t.Errorf("centre force at %g kt: %d, want %d", knots, got, want)
		}
	}
}

func TestTrimMovesTheStickAndNotTheControlInput(t *testing.T) {
	tuning := Tuning{CruiseKnots: 100, Pitch: AxisTuning{Trim: 40}}
	data := Data{ElevatorTrim: 0.5, NormalG: 1}
	if got := tuning.Effects(data)[protocol.Pitch].Centre; got != 2000 {
		t.Errorf("centre %d, want 2000", got)
	}
	if got := tuning.Deflection(protocol.Pitch, 0.2, data); math.Abs(got) > 1e-9 {
		t.Errorf("a trimmed stick gives a deflection of %g, want 0", got)
	}
	if got := tuning.Deflection(protocol.Pitch, -1, data); got != -1 {
		t.Errorf("full forward gives %g, want -1", got)
	}
}

func TestAPullIsHeavierWithMoreG(t *testing.T) {
	effects := Tuning{CruiseKnots: 100, ForcePerG: 10}.Effects(Data{NormalG: 3})
	if got := effects[protocol.Pitch].ConstantTorque; got != -2000 {
		t.Errorf("pitch torque at 3 G: %d, want -2000", got)
	}
	if got := effects[protocol.Roll].ConstantTorque; got != 0 {
		t.Errorf("roll torque at 3 G: %d, want 0", got)
	}
}

func TestShake(t *testing.T) {
	tuning := Tuning{CruiseKnots: 100, StallShake: 20, GroundRumble: 10}
	for name, test := range map[string]struct {
		data Data
		want uint16
	}{
		"below the stall warning": {Data{AngleOfAttack: 9, StallWarningDegrees: 10}, 0},
		"paused in a stall":       {Data{AngleOfAttack: 30, StallWarningDegrees: 10, Paused: true}, 0},
		"parked":                  {Data{OnGround: true, AngleOfAttack: 30}, 0},
		"take-off roll":           {Data{OnGround: true, GroundSpeed: 50}, 1000},
	} {
		if got := tuning.Effects(test.data)[protocol.Pitch].ShakeAmplitude; got != test.want {
			t.Errorf("%s: shake %d, want %d", name, got, test.want)
		}
	}
}

func TestStallShakeIsUnevenAndOnlyOnPitch(t *testing.T) {
	const samples = 10000
	tuning := Tuning{CruiseKnots: 100, StallShake: 20}
	for angleOfAttack, want := range map[float64]float64{12: 1000, 30: 2000} {
		sum, rhythms := 0.0, map[uint16]bool{}
		for range samples {
			effects := tuning.Effects(Data{AngleOfAttack: angleOfAttack, StallWarningDegrees: 10})
			sum += float64(effects[protocol.Pitch].ShakeAmplitude)
			rhythms[effects[protocol.Pitch].ShakeDecihertz] = true
			if got := effects[protocol.Roll].ShakeAmplitude; got != 0 {
				t.Fatalf("roll shake %d, want 0", got)
			}
		}
		if mean := sum / samples; math.Abs(mean-want) > want/20 {
			t.Errorf("mean shake at %g°: %g, want %g", angleOfAttack, mean, want)
		}
		if len(rhythms) < 100 {
			t.Errorf("only %d different frequencies at %g°", len(rhythms), angleOfAttack)
		}
	}
}

func TestDefaultTuningIsValid(t *testing.T) {
	if err := DefaultTuning().Validate(); err != nil {
		t.Error(err)
	}
	if err := (Tuning{CruiseKnots: math.NaN()}).Validate(); err == nil {
		t.Error("a tuning with no number for the cruise speed is valid")
	}
}

func TestProfilesAreValid(t *testing.T) {
	files, err := filepath.Glob("../../../profiles/*.json")
	if err != nil || len(files) == 0 {
		t.Fatalf("found %d profiles: %v", len(files), err)
	}
	for _, file := range files {
		content, err := os.Open(file)
		if err != nil {
			t.Fatal(err)
		}
		defer content.Close()
		var tuning Tuning
		decoder := json.NewDecoder(content)
		decoder.DisallowUnknownFields()
		if err := errors.Join(decoder.Decode(&tuning), tuning.Validate()); err != nil {
			t.Errorf("%s: %v", file, err)
		}
	}
}
