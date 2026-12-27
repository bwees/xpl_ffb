// Package link shares one stick between the simulator and the web pages.
package link

import (
	"context"
	"errors"
	"runtime"
	"sync"
	"time"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

const (
	noReportID        = 0
	readTimeout       = time.Second
	reconnectInterval = time.Second
	infoInterval      = time.Second
	queueLength       = 64
	sequenceByte      = 2

	// A page that sends effects, such as for Auto tune, replaces the effects of the simulator for this time.
	clientEffectsHold = 500 * time.Millisecond
)

var (
	ErrNotConnected = errors.New("the stick is not connected")
	ErrBusy         = errors.New("the stick is busy")
)

type Device interface {
	ReadWithTimeout(frame []byte, timeout time.Duration) (int, error)
	Write(report []byte) (int, error)
	Close() error
}

type Link struct {
	open func() (Device, error)

	mu              sync.Mutex
	outgoing        chan protocol.Frame
	sequence        uint8
	replies         map[uint8]func(protocol.Frame)
	clients         map[*Client]struct{}
	state           protocol.State
	info            protocol.Info
	clientEffectsAt time.Time
}

// Client gets a copy of each State frame and the replies to its own requests. Frames closes when the stick disconnects.
type Client struct {
	link   *Link
	Frames chan protocol.Frame
}

func New(open func() (Device, error)) *Link { return &Link{open: open} }

// Run keeps the stick open until the context ends.
func (l *Link) Run(ctx context.Context) {
	// hidapi on macOS must find and open the device on one thread.
	runtime.LockOSThread()
	defer runtime.UnlockOSThread()
	for ctx.Err() == nil {
		if device, err := l.open(); err == nil {
			l.serve(ctx, device)
		}
		select {
		case <-ctx.Done():
		case <-time.After(reconnectInterval):
		}
	}
}

func (l *Link) serve(ctx context.Context, device Device) {
	defer device.Close()
	outgoing := make(chan protocol.Frame, queueLength)
	var writer sync.WaitGroup
	writer.Go(func() {
		for frame := range outgoing {
			// If the stick is gone, the read fails too and ends the connection.
			_, _ = device.Write(append([]byte{noReportID}, frame[:]...))
		}
	})
	defer writer.Wait()
	l.connect(outgoing)
	defer l.disconnect()
	l.read(ctx, device)
}

func (l *Link) connect(outgoing chan protocol.Frame) {
	l.mu.Lock()
	defer l.mu.Unlock()
	l.outgoing = outgoing
	l.replies = map[uint8]func(protocol.Frame){}
	l.clients = map[*Client]struct{}{}
}

func (l *Link) disconnect() {
	l.mu.Lock()
	defer l.mu.Unlock()
	close(l.outgoing)
	l.outgoing = nil
	l.state, l.info = protocol.State{}, protocol.Info{}
	for client := range l.clients {
		close(client.Frames)
	}
	l.clients = nil
}

func (l *Link) read(ctx context.Context, device Device) {
	var infoAt time.Time
	for ctx.Err() == nil {
		var frame protocol.Frame
		if _, err := device.ReadWithTimeout(frame[:], readTimeout); err != nil {
			return
		}
		if header, err := protocol.DecodeHeader(frame); err == nil {
			l.dispatch(header, frame)
		}
		if time.Since(infoAt) >= infoInterval {
			infoAt = time.Now()
			l.requestInfo()
		}
	}
}

func (l *Link) dispatch(header protocol.Header, frame protocol.Frame) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if header.Type != protocol.TypeState {
		if reply, found := l.replies[header.Sequence]; found {
			delete(l.replies, header.Sequence)
			reply(frame)
		}
		return
	}
	if state, err := protocol.DecodePayload[protocol.State](frame); err == nil {
		l.state = state
	}
	for client := range l.clients {
		client.deliver(frame)
	}
}

func (l *Link) requestInfo() {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.isCalibrating() {
		return
	}
	frame, err := protocol.Encode(protocol.TypeGetInfo, 0, protocol.Empty{})
	if err != nil {
		return
	}
	_ = l.write(frame, func(reply protocol.Frame) {
		if info, err := protocol.DecodePayload[protocol.Info](reply); err == nil {
			l.info = info
		}
	})
}

// The stick stops a calibration when the page that started it goes away. Frames from the link itself hide that.
func (l *Link) isCalibrating() bool { return l.state.State == protocol.StateCalibrating }

func (l *Link) write(frame protocol.Frame, reply func(protocol.Frame)) error {
	if l.outgoing == nil {
		return ErrNotConnected
	}
	l.sequence++
	frame[sequenceByte] = l.sequence
	delete(l.replies, l.sequence)
	if reply != nil {
		l.replies[l.sequence] = reply
	}
	select {
	case l.outgoing <- frame:
		return nil
	default:
		return ErrBusy
	}
}

func (l *Link) SetEffects(effects protocol.Effects) error {
	frame, err := protocol.Encode(protocol.TypeSetEffects, 0, effects)
	if err != nil {
		return err
	}
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.isCalibrating() || time.Since(l.clientEffectsAt) < clientEffectsHold {
		return nil
	}
	return l.write(frame, nil)
}

// Position is false if the axis has no motor or no calibration, because the centre is then unknown. It is also false
// during a calibration, because the stick then moves to its end stops.
func (l *Link) Position(axis int) (float64, bool) {
	l.mu.Lock()
	defer l.mu.Unlock()
	info := l.info.Axes[axis]
	return float64(l.state.Axes[axis].Position) / protocol.One, info.HasMotor && info.IsCalibrated && !l.isCalibrating()
}

func (l *Link) Attach() (*Client, error) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.outgoing == nil {
		return nil, ErrNotConnected
	}
	client := &Client{link: l, Frames: make(chan protocol.Frame, queueLength)}
	l.clients[client] = struct{}{}
	return client, nil
}

func (c *Client) Detach() {
	c.link.mu.Lock()
	defer c.link.mu.Unlock()
	delete(c.link.clients, c)
}

func (c *Client) Send(frame protocol.Frame) error {
	header, err := protocol.DecodeHeader(frame)
	if err != nil {
		return err
	}
	c.link.mu.Lock()
	defer c.link.mu.Unlock()
	if header.Type == protocol.TypeSetEffects {
		c.link.clientEffectsAt = time.Now()
		return c.link.write(frame, nil)
	}
	return c.link.write(frame, func(reply protocol.Frame) {
		if _, attached := c.link.clients[c]; attached {
			reply[sequenceByte] = header.Sequence
			c.deliver(reply)
		}
	})
}

// A slow page loses frames, so that it does not delay the others.
func (c *Client) deliver(frame protocol.Frame) {
	select {
	case c.Frames <- frame:
	default:
	}
}
