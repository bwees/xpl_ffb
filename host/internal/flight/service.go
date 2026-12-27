package flight

import (
	"context"
	"encoding/json"
	"errors"
	"io/fs"
	"os"
	"sync"
	"time"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

const (
	effectsInterval = 20 * time.Millisecond
	dataLifetime    = 500 * time.Millisecond
	fileMode        = 0o644
)

type Stick interface {
	SetEffects(protocol.Effects) error
	Position(axis int) (position float64, known bool)
}

// Control is the input for one axis of the aircraft. Without a known position, the simulator keeps its own input.
type Control struct {
	Deflection float64
	IsKnown    bool
}

type Service struct {
	stick Stick
	file  string

	saving sync.Mutex
	mu     sync.Mutex
	tuning Tuning
	data   Data
	dataAt time.Time
}

// NewService uses the default tuning if it cannot read the file. The error is then only a warning.
func NewService(stick Stick, file string) (*Service, error) {
	tuning, err := load(file)
	return &Service{stick: stick, file: file, tuning: tuning}, err
}

func load(file string) (Tuning, error) {
	content, err := os.ReadFile(file)
	if errors.Is(err, fs.ErrNotExist) {
		return DefaultTuning(), nil
	}
	if err != nil {
		return DefaultTuning(), err
	}
	tuning := DefaultTuning()
	if err := errors.Join(json.Unmarshal(content, &tuning), tuning.Validate()); err != nil {
		return DefaultTuning(), err
	}
	return tuning, nil
}

// Run sends the forces to the stick while the simulator supplies data.
func (s *Service) Run(ctx context.Context) {
	ticker := time.NewTicker(effectsInterval)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
			if data, isLive := s.Data(); isLive {
				// The link connects again by itself, and the stick has a safe default spring.
				_ = s.stick.SetEffects(s.Tuning().Effects(data))
			}
		}
	}
}

func (s *Service) Step(data Data) [protocol.AxisCount]Control {
	s.mu.Lock()
	s.data, s.dataAt = data, time.Now()
	tuning := s.tuning
	s.mu.Unlock()
	var controls [protocol.AxisCount]Control
	for axis := range controls {
		if position, known := s.stick.Position(axis); known {
			controls[axis] = Control{Deflection: tuning.Deflection(axis, position, data), IsKnown: true}
		}
	}
	return controls
}

func (s *Service) Data() (data Data, isLive bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.data, time.Since(s.dataAt) < dataLifetime
}

func (s *Service) Tuning() Tuning {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.tuning
}

func (s *Service) SetTuning(tuning Tuning) error {
	s.saving.Lock()
	defer s.saving.Unlock()
	s.mu.Lock()
	s.tuning = tuning
	s.mu.Unlock()
	content, err := json.MarshalIndent(tuning, "", "  ")
	if err != nil {
		return err
	}
	temporary := s.file + ".new"
	if err := os.WriteFile(temporary, content, fileMode); err != nil {
		return err
	}
	return os.Rename(temporary, s.file)
}
