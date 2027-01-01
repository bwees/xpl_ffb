// Command ffbctl tests and sets up the force feedback stick.
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"math"
	"os"
	"os/signal"
	"slices"
	"strconv"
	"time"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
	"github.com/bwees/xpl_ffb/host/internal/stick"
)

const (
	effectInterval    = 20 * time.Millisecond
	keepAliveInterval = 200 * time.Millisecond
	printInterval     = 100 * time.Millisecond
	startTimeout      = time.Second
	clearLine         = "\r\033[K"
)

type command struct {
	name string
	help string
	run  func(context.Context, *stick.Stick, []string) error
}

var commands = []command{
	{"info", "show the firmware version and the calibration", showInfo},
	{"state", "show the live state", showState},
	{"buttons", "find the PCB and the channel of each button", findButtons},
	{"calibrate", "find the end stops and the motor angles (the stick moves)", calibrate},
	{"on", "start the motors", send(protocol.MotorsOn)},
	{"off", "stop the motors", send(protocol.MotorsOff)},
	{"effect", "send one effect until Ctrl-C (effect -h shows the flags)", runEffect},
	{"airspeed", "send a spring that changes as the airspeed changes, until Ctrl-C", runAirspeed},
	{"settings", "show all settings", showSettings},
	{"set", "change a setting: set <name> <value>", changeSetting},
	{"save", "save the settings to flash (the motors stop for a moment)", save},
	{"bootloader", "stop the motors and restart as a USB drive", enterBootloader},
}

func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, "error:", err)
		os.Exit(1)
	}
}

func run() error {
	if len(os.Args) < 2 {
		return printUsage()
	}
	index := slices.IndexFunc(commands, func(c command) bool { return c.name == os.Args[1] })
	if index < 0 {
		return printUsage()
	}
	ctx, cancel := signal.NotifyContext(context.Background(), os.Interrupt)
	defer cancel()
	device, err := stick.Open()
	if err != nil {
		return err
	}
	defer device.Close()
	return commands[index].run(ctx, device, os.Args[2:])
}

func printUsage() error {
	fmt.Println("usage: ffbctl <command>")
	for _, c := range commands {
		fmt.Printf("  %-11s %s\n", c.name, c.help)
	}
	return errors.New("give one command from the list")
}

func send(code protocol.CommandCode) func(context.Context, *stick.Stick, []string) error {
	return func(_ context.Context, s *stick.Stick, _ []string) error { return s.Command(code) }
}

func showInfo(_ context.Context, s *stick.Stick, _ []string) error {
	info, err := s.Info()
	if err != nil {
		return err
	}
	fmt.Printf("firmware %d.%d, torque limit %d mV of %d mV\n", info.FirmwareMajor, info.FirmwareMinor,
		info.TorqueLimitMillivolts, info.MaximumMillivolts)
	for i, axis := range info.Axes {
		fmt.Printf("%-5s motor %-5t calibrated %-5t travel ±%.2f° at the motor\n", axisName(i), axis.HasMotor,
			axis.IsCalibrated, float64(axis.HalfTravelCentidegrees)/100)
	}
	return nil
}

func axisName(axis int) string { return [...]string{"pitch", "roll"}[axis] }

func describe(state protocol.State) string {
	pitch, roll := state.Axes[protocol.Pitch], state.Axes[protocol.Roll]
	return fmt.Sprintf("%s | fault: %s | host %t | pitch %+.3f torque %+.2f enc %5d err %d | roll %+.3f torque %+.2f enc %5d err %d | tick %d µs late %d",
		state.State, state.Fault, state.HostActive,
		part(pitch.Position), part(pitch.Torque), pitch.RawEncoder, pitch.EncoderErrors,
		part(roll.Position), part(roll.Torque), roll.RawEncoder, roll.EncoderErrors,
		state.LongestTickMicroseconds, state.LateTicks)
}

func part(value int16) float64 { return float64(value) / protocol.One }

func showState(ctx context.Context, s *stick.Stick, _ []string) error {
	return watch(ctx, s, func(time.Duration) error { return nil })
}

func watch(ctx context.Context, s *stick.Stick, onFrame func(elapsed time.Duration) error) error {
	start := time.Now()
	printedAt := start
	for ctx.Err() == nil {
		if err := onFrame(time.Since(start)); err != nil {
			return err
		}
		state, err := s.State()
		if err != nil {
			return err
		}
		if time.Since(printedAt) >= printInterval {
			printedAt = time.Now()
			fmt.Print(clearLine, describe(state))
		}
	}
	fmt.Println()
	return nil
}

func streamEffects(ctx context.Context, s *stick.Stick, effects func(elapsed time.Duration) protocol.Effects) error {
	sentAt := -effectInterval
	return watch(ctx, s, func(elapsed time.Duration) error {
		if elapsed-sentAt < effectInterval {
			return nil
		}
		sentAt = elapsed
		return s.SetEffects(effects(elapsed))
	})
}

func runEffect(ctx context.Context, s *stick.Stick, args []string) error {
	flags := flag.NewFlagSet("effect", flag.ContinueOnError)
	axis := flags.String("axis", "both", "pitch, roll or both")
	stiffness := flags.Float64("stiffness", 1, "torque at full travel, 0 to 6.5")
	centre := flags.Float64("centre", 0, "trim centre, -1 to 1")
	damping := flags.Float64("damping", 0.05, "torque at one full scale each second, 0 to 6.5")
	centreForce := flags.Float64("centre-force", 0, "torque near the centre, 0 to 1")
	friction := flags.Float64("friction", 0, "0 to 1")
	constant := flags.Float64("constant", 0, "constant torque, -1 to 1")
	shake := flags.Float64("shake", 0, "shake torque, 0 to 1")
	hertz := flags.Float64("hertz", 12, "shake frequency")
	if err := flags.Parse(args); err != nil {
		return err
	}
	effect := protocol.AxisEffect{
		Stiffness: protocol.Unsigned(*stiffness), Centre: protocol.Signed(*centre), Damping: protocol.Unsigned(*damping), Friction: protocol.Unsigned(*friction),
		ConstantTorque: protocol.Signed(*constant), ShakeAmplitude: protocol.Unsigned(*shake), ShakeDecihertz: uint16(*hertz * 10),
		CentreForce: protocol.Unsigned(*centreForce),
	}
	var effects protocol.Effects
	switch *axis {
	case "both":
		effects = protocol.Effects{effect, effect}
	case "pitch":
		effects[protocol.Pitch] = effect
	case "roll":
		effects[protocol.Roll] = effect
	default:
		return fmt.Errorf("unknown axis %q", *axis)
	}
	return streamEffects(ctx, s, func(time.Duration) protocol.Effects { return effects })
}

func runAirspeed(ctx context.Context, s *stick.Stick, _ []string) error {
	const period = 20 * time.Second
	return streamEffects(ctx, s, func(elapsed time.Duration) protocol.Effects {
		airspeed := (1 - math.Cos(2*math.Pi*elapsed.Seconds()/period.Seconds())) / 2
		effect := protocol.AxisEffect{Stiffness: protocol.Unsigned(0.1 + 1.4*airspeed*airspeed), Damping: protocol.Unsigned(0.05)}
		return protocol.Effects{effect, effect}
	})
}

func calibrate(ctx context.Context, s *stick.Stick, _ []string) error {
	fmt.Println("Hold the stick near the centre, then let go when the motors hold it. Keep the motor supply switch in reach. Ctrl-C stops the motors.")
	if err := s.Command(protocol.Calibrate); err != nil {
		return err
	}
	defer fmt.Println()
	startedAt := time.Now()
	keptAliveAt := startedAt
	started := false
	for {
		if ctx.Err() != nil {
			return errors.Join(errors.New("stopped"), s.Command(protocol.MotorsOff))
		}
		if time.Since(keptAliveAt) >= keepAliveInterval {
			keptAliveAt = time.Now()
			if _, err := s.Info(); err != nil {
				return err
			}
		}
		state, err := s.State()
		if err != nil {
			return err
		}
		fmt.Print(clearLine, describe(state))
		switch state.State {
		case protocol.StateCalibrating:
			started = true
		case protocol.StateFault:
			if started || time.Since(startedAt) > startTimeout {
				return fmt.Errorf("the calibration failed: %s", state.Fault)
			}
		default:
			if started {
				fmt.Println()
				return showInfo(ctx, s, nil)
			}
			if time.Since(startedAt) > startTimeout {
				return errors.New("the calibration did not start")
			}
		}
	}
}

func showSettings(_ context.Context, s *stick.Stick, _ []string) error {
	for id, name := range protocol.SettingNames {
		setting, err := s.Setting(uint8(id))
		if err != nil {
			return err
		}
		fmt.Printf("%-20s %6d  (%d to %d)\n", name, setting.Value, setting.Minimum, setting.Maximum)
	}
	return nil
}

func changeSetting(_ context.Context, s *stick.Stick, args []string) error {
	if len(args) != 2 {
		return errors.New("usage: ffbctl set <name> <value>")
	}
	id := slices.Index(protocol.SettingNames, args[0])
	if id < 0 {
		return fmt.Errorf("unknown setting %q", args[0])
	}
	value, err := strconv.ParseInt(args[1], 10, 32)
	if err != nil {
		return err
	}
	return s.ChangeSetting(uint8(id), int32(value))
}

func save(ctx context.Context, s *stick.Stick, _ []string) error {
	if err := stopMotors(ctx, s); err != nil {
		return err
	}
	if err := s.Command(protocol.SaveSettings); err != nil {
		return err
	}
	return s.Command(protocol.MotorsOn)
}

func enterBootloader(ctx context.Context, s *stick.Stick, _ []string) error {
	if err := stopMotors(ctx, s); err != nil {
		return err
	}
	return s.Command(protocol.EnterBootloader)
}

func stopMotors(ctx context.Context, s *stick.Stick) error {
	if err := s.Command(protocol.MotorsOff); err != nil {
		return err
	}
	for ctx.Err() == nil {
		state, err := s.State()
		if err != nil || !state.State.IsEnergised() {
			return err
		}
	}
	return ctx.Err()
}
