package protocol

import (
	_ "embed"
	"encoding/hex"
	"strings"
	"testing"
)

//go:embed testdata/frames.txt
var goldenFrames string

func golden(t *testing.T, name string) Frame {
	t.Helper()
	for line := range strings.Lines(goldenFrames) {
		key, value, _ := strings.Cut(strings.TrimSpace(line), " ")
		if key == name {
			var frame Frame
			if _, err := hex.Decode(frame[:], []byte(value)); err != nil {
				t.Fatal(err)
			}
			return frame
		}
	}
	t.Fatalf("no golden frame %q", name)
	return Frame{}
}

func TestRequestsHaveTheDocumentedBytes(t *testing.T) {
	requests := map[string]struct {
		messageType MessageType
		sequence    uint8
		payload     any
	}{
		"set_effects": {TypeSetEffects, 7, Effects{
			{20000, -2500, 1500, 300, -4000, 800, 125, 600},
			{65535, 10000, 0, 0, 32767, 0, 0, 0},
		}},
		"calibrate":   {TypeCommand, 8, Command{Calibrate}},
		"get_setting": {TypeGetSetting, 9, SettingRequest{ID: 2}},
		"set_setting": {TypeSetSetting, 10, SettingRequest{ID: 1, Value: 250}},
		"get_info":    {TypeGetInfo, 11, Empty{}},
	}
	for name, request := range requests {
		frame, err := Encode(request.messageType, request.sequence, request.payload)
		if err != nil {
			t.Fatal(name, err)
		}
		if want := golden(t, name); frame != want {
			t.Errorf("%s:\n got %x\nwant %x", name, frame, want)
		}
	}
}

func checkPayload[Payload comparable](t *testing.T, name string, want Payload) {
	t.Helper()
	got, err := DecodePayload[Payload](golden(t, name))
	if err != nil {
		t.Fatal(name, err)
	}
	if got != want {
		t.Errorf("%s:\n got %+v\nwant %+v", name, got, want)
	}
}

func TestDeviceFramesAreDecoded(t *testing.T) {
	checkPayload(t, "state", State{
		State: StateActive, HostActive: true, EffectsSequence: 7,
		Axes:          [AxisCount]AxisState{{-5000, 1500, -10000, 16383, 70000}, {10000, -32768, 2500, 1, 0}},
		RawButtonsTop: 0x8001, RawButtonsBottom: 0x0020, LongestTickMicroseconds: 42, LateTicks: 3, ElectricalAngles: [AxisCount]uint16{0x4000, 0xC000},
	})
	checkPayload(t, "info", Info{
		FirmwareMajor: 1, TorqueLimitMillivolts: 2500, MaximumMillivolts: 4500,
		Axes: [AxisCount]AxisInfo{{HasMotor: true, IsCalibrated: true, HalfTravelCentidegrees: 7450}, {}},
	})
	checkPayload(t, "setting", Setting{ID: 2, Value: 3500, Maximum: 6000})
	checkPayload(t, "result", Result{RequestType: TypeSetSetting, Code: 3})
}

func TestAnotherProtocolVersionIsAnError(t *testing.T) {
	frame := golden(t, "state")
	frame[0] = Version + 1
	if _, err := DecodeHeader(frame); err == nil {
		t.Error("no error for a different protocol version")
	}
}
