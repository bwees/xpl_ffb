// Package stick talks to the control interface of the force feedback stick.
package stick

import (
	"errors"
	"fmt"
	"time"

	"github.com/sstallion/go-hid"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

const (
	vendorID     = 0x1209
	productID    = 0x0001
	usagePage    = 0xFF00
	noReportID   = 0
	replyTimeout = 500 * time.Millisecond
)

var ErrNotFound = errors.New("the stick is not connected, or this user has no access to it")

type Stick struct {
	device   *hid.Device
	sequence uint8
}

func Open() (*Stick, error) {
	device, err := OpenDevice()
	if err != nil {
		return nil, err
	}
	return &Stick{device: device}, nil
}

func OpenDevice() (*hid.Device, error) {
	if err := hid.Init(); err != nil {
		return nil, err
	}
	allowSharedAccess()
	path := ""
	err := hid.Enumerate(vendorID, productID, func(info *hid.DeviceInfo) error {
		if info.UsagePage == usagePage {
			path = info.Path
		}
		return nil
	})
	if err != nil {
		return nil, err
	}
	if path == "" {
		return nil, ErrNotFound
	}
	return hid.OpenPath(path)
}

func (s *Stick) Close() error { return s.device.Close() }

func (s *Stick) SetEffects(effects protocol.Effects) error {
	_, err := s.send(protocol.TypeSetEffects, effects)
	return err
}

func (s *Stick) Command(code protocol.CommandCode) error {
	return s.expectOk(protocol.TypeCommand, protocol.Command{Code: code})
}

func (s *Stick) ChangeSetting(id uint8, value int32) error {
	return s.expectOk(protocol.TypeSetSetting, protocol.SettingRequest{ID: id, Value: value})
}

func (s *Stick) Setting(id uint8) (protocol.Setting, error) {
	return ask[protocol.Setting](s, protocol.TypeGetSetting, protocol.SettingRequest{ID: id})
}

func (s *Stick) Info() (protocol.Info, error) {
	return ask[protocol.Info](s, protocol.TypeGetInfo, protocol.Empty{})
}

func (s *Stick) State() (protocol.State, error) {
	frame, err := s.wait(func(header protocol.Header) bool { return header.Type == protocol.TypeState })
	if err != nil {
		return protocol.State{}, err
	}
	return protocol.DecodePayload[protocol.State](frame)
}

func (s *Stick) expectOk(messageType protocol.MessageType, payload any) error {
	_, err := ask[protocol.Result](s, messageType, payload)
	return err
}

func ask[Reply any](s *Stick, messageType protocol.MessageType, payload any) (Reply, error) {
	var none Reply
	sequence, err := s.send(messageType, payload)
	if err != nil {
		return none, err
	}
	frame, err := s.wait(func(header protocol.Header) bool {
		return header.Type != protocol.TypeState && header.Sequence == sequence
	})
	if err != nil {
		return none, err
	}
	header, err := protocol.DecodeHeader(frame)
	if err != nil {
		return none, err
	}
	if header.Type == protocol.TypeResult {
		result, err := protocol.DecodePayload[protocol.Result](frame)
		if err != nil {
			return none, err
		}
		if result.Code != protocol.ResultOk {
			return none, fmt.Errorf("the stick refused the request: %s", result.Code)
		}
	}
	return protocol.DecodePayload[Reply](frame)
}

func (s *Stick) send(messageType protocol.MessageType, payload any) (uint8, error) {
	s.sequence++
	frame, err := protocol.Encode(messageType, s.sequence, payload)
	if err != nil {
		return 0, err
	}
	_, err = s.device.Write(append([]byte{noReportID}, frame[:]...))
	return s.sequence, err
}

func (s *Stick) wait(matches func(protocol.Header) bool) (protocol.Frame, error) {
	var frame protocol.Frame
	deadline := time.Now().Add(replyTimeout)
	for time.Now().Before(deadline) {
		if _, err := s.device.ReadWithTimeout(frame[:], replyTimeout); err != nil {
			return frame, err
		}
		header, err := protocol.DecodeHeader(frame)
		if err != nil {
			return frame, err
		}
		if matches(header) {
			return frame, nil
		}
	}
	return frame, errors.New("the stick did not reply")
}
