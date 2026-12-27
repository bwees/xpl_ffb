package link

import (
	"errors"
	"testing"
	"testing/synctest"
	"time"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

type fakeStick struct {
	toHost chan protocol.Frame
	sent   chan protocol.Frame
}

func (s *fakeStick) ReadWithTimeout(frame []byte, _ time.Duration) (int, error) {
	next, open := <-s.toHost
	if !open {
		return 0, errors.New("unplugged")
	}
	return copy(frame, next[:]), nil
}

func (s *fakeStick) Write(report []byte) (int, error) {
	s.sent <- protocol.Frame(report[1:])
	return len(report), nil
}

func (s *fakeStick) Close() error { return nil }

func encode(t *testing.T, messageType protocol.MessageType, sequence uint8, payload any) protocol.Frame {
	t.Helper()
	frame, err := protocol.Encode(messageType, sequence, payload)
	if err != nil {
		t.Fatal(err)
	}
	return frame
}

func connected(t *testing.T) (*Link, *fakeStick) {
	t.Helper()
	fake := &fakeStick{toHost: make(chan protocol.Frame), sent: make(chan protocol.Frame, 100)}
	l := New(func() (Device, error) {
		select {
		case <-t.Context().Done():
			return nil, ErrNotConnected
		default:
			return fake, nil
		}
	})
	go l.Run(t.Context())
	synctest.Wait()
	return l, fake
}

func sentTypes(fake *fakeStick) []protocol.MessageType {
	var types []protocol.MessageType
	for len(fake.sent) > 0 {
		frame := <-fake.sent
		types = append(types, protocol.MessageType(frame[1]))
	}
	return types
}

func TestEachPageGetsTheReplyToItsOwnRequest(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		l, fake := connected(t)
		defer close(fake.toHost)
		first, _ := l.Attach()
		second, _ := l.Attach()
		const samePageSequence = 9
		first.Send(encode(t, protocol.TypeGetSetting, samePageSequence, protocol.SettingRequest{ID: 1}))
		second.Send(encode(t, protocol.TypeGetSetting, samePageSequence, protocol.SettingRequest{ID: 2}))
		for range 2 {
			request := <-fake.sent
			asked, _ := protocol.DecodePayload[protocol.SettingRequest](request)
			fake.toHost <- encode(t, protocol.TypeSetting, request[sequenceByte], protocol.Setting{ID: asked.ID})
		}
		for id, client := range map[uint8]*Client{1: first, 2: second} {
			reply := <-client.Frames
			setting, _ := protocol.DecodePayload[protocol.Setting](reply)
			if setting.ID != id || reply[sequenceByte] != samePageSequence {
				t.Errorf("the page that asked for setting %d got setting %d with sequence %d", id, setting.ID, reply[sequenceByte])
			}
		}
	})
}

func TestEffectsOfAPageReplaceTheEffectsOfTheSimulatorForAShortTime(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		l, fake := connected(t)
		defer close(fake.toHost)
		page, _ := l.Attach()
		page.Send(encode(t, protocol.TypeSetEffects, 0, protocol.Effects{}))
		l.SetEffects(protocol.Effects{})
		synctest.Wait()
		if got := len(sentTypes(fake)); got != 1 {
			t.Errorf("the stick got %d effect sets, want only the one from the page", got)
		}
		time.Sleep(clientEffectsHold)
		l.SetEffects(protocol.Effects{})
		synctest.Wait()
		if got := len(sentTypes(fake)); got != 1 {
			t.Errorf("the stick got %d effect sets after the page stopped, want 1", got)
		}
	})
}

func TestTheLinkIsSilentDuringACalibration(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		l, fake := connected(t)
		defer close(fake.toHost)
		fake.toHost <- encode(t, protocol.TypeState, 0, protocol.State{State: protocol.StateCalibrating})
		time.Sleep(infoInterval)
		fake.toHost <- encode(t, protocol.TypeState, 0, protocol.State{State: protocol.StateCalibrating})
		l.SetEffects(protocol.Effects{})
		synctest.Wait()
		if types := sentTypes(fake); len(types) != 0 {
			t.Errorf("the link sent %v", types)
		}
	})
}

func TestPositionNeedsAMotorAndACalibration(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		l, fake := connected(t)
		defer close(fake.toHost)
		state := protocol.State{}
		state.Axes[protocol.Pitch].Position = 5000
		fake.toHost <- encode(t, protocol.TypeState, 0, state)
		request := <-fake.sent
		info := protocol.Info{}
		info.Axes[protocol.Pitch] = protocol.AxisInfo{HasMotor: true, IsCalibrated: true}
		fake.toHost <- encode(t, protocol.TypeInfo, request[sequenceByte], info)
		synctest.Wait()
		if position, known := l.Position(protocol.Pitch); position != 0.5 || !known {
			t.Errorf("pitch %g, known %t", position, known)
		}
		if _, known := l.Position(protocol.Roll); known {
			t.Error("the roll position is known without a motor")
		}
	})
}

func TestPagesDisconnectWithTheStick(t *testing.T) {
	synctest.Test(t, func(t *testing.T) {
		l, fake := connected(t)
		page, _ := l.Attach()
		close(fake.toHost)
		if _, open := <-page.Frames; open {
			t.Error("the page got a frame")
		}
		if _, err := l.Attach(); !errors.Is(err, ErrNotConnected) {
			t.Errorf("a page can attach without a stick: %v", err)
		}
	})
}
