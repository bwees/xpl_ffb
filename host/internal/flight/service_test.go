package flight

import (
	"path/filepath"
	"testing"
	"testing/synctest"
	"time"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

type fakeStick struct{ effectSets int }

func (s *fakeStick) SetEffects(protocol.Effects) error { s.effectSets++; return nil }

func (s *fakeStick) Position(axis int) (float64, bool) { return 0.5, axis == protocol.Pitch }

func TestForcesStopWhenTheSimulatorStops(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		stick := &fakeStick{}
		service, _ := NewService(stick, filepath.Join(t.TempDir(), "tuning.json"))
		go service.Run(t.Context())
		service.Step(Data{})
		time.Sleep(10 * dataLifetime)
		if most := int(dataLifetime / effectsInterval); stick.effectSets == 0 || stick.effectSets > most {
			t.Errorf("the stick got %d effect sets, want 1 to %d", stick.effectSets, most)
		}
	})
}

func TestOnlyAnAxisWithAKnownPositionControlsTheAircraft(t *testing.T) {
	service, _ := NewService(&fakeStick{}, filepath.Join(t.TempDir(), "tuning.json"))
	controls := service.Step(Data{})
	if pitch := controls[protocol.Pitch]; !pitch.IsKnown || pitch.Deflection != 0.5 {
		t.Errorf("pitch: %+v", pitch)
	}
	if controls[protocol.Roll].IsKnown {
		t.Error("roll controls the aircraft")
	}
}

func TestTheTuningStaysAfterARestart(t *testing.T) {
	file := filepath.Join(t.TempDir(), "tuning.json")
	service, _ := NewService(&fakeStick{}, file)
	want := DefaultTuning()
	want.Pitch.SpringCruise = 200
	if err := service.SetTuning(want); err != nil {
		t.Fatal(err)
	}
	restarted, err := NewService(&fakeStick{}, file)
	if err != nil || restarted.Tuning() != want {
		t.Errorf("got %+v, %v", restarted.Tuning(), err)
	}
}
