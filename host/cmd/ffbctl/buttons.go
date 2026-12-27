package main

import (
	"context"
	"fmt"
	"math/bits"

	"github.com/bwees/xpl_ffb/host/internal/protocol"
	"github.com/bwees/xpl_ffb/host/internal/stick"
)

var buttonNames = []string{
	"Main hat 1 up", "Main hat 1 down", "Main hat 1 left", "Main hat 1 right",
	"Main hat 2 up", "Main hat 2 down", "Main hat 2 left", "Main hat 2 right",
	"Main hat 3 up", "Main hat 3 down", "Main hat 3 left", "Main hat 3 right",
	"Side hat up", "Side hat down", "Side hat left", "Side hat right",
	"T1", "T2", "T3", "T4", "E1", "E2",
}

type channel struct {
	board  string
	number int
}

func pressedChannel(state protocol.State) (channel, bool) {
	if state.RawButtonsTop != 0 {
		return channel{"Top", bits.TrailingZeros16(state.RawButtonsTop)}, true
	}
	if state.RawButtonsBottom != 0 {
		return channel{"Bottom", bits.TrailingZeros16(state.RawButtonsBottom)}, true
	}
	return channel{}, false
}

func findButtons(ctx context.Context, s *stick.Stick, _ []string) error {
	fmt.Println("Press and release each button when its name shows. Ctrl-C stops.")
	seen := map[channel]string{}
	for _, name := range buttonNames {
		fmt.Printf("%-18s ", name)
		pressed, err := waitForPress(ctx, s)
		if err != nil {
			return err
		}
		fmt.Printf("{Board::%s, %d},", pressed.board, pressed.number)
		if other, duplicate := seen[pressed]; duplicate {
			fmt.Printf("  the same channel as %s", other)
		}
		fmt.Println()
		seen[pressed] = name
	}
	return nil
}

func waitForPress(ctx context.Context, s *stick.Stick) (channel, error) {
	released := false
	var pressed *channel
	for ctx.Err() == nil {
		state, err := s.State()
		if err != nil {
			return channel{}, err
		}
		current, isPressed := pressedChannel(state)
		switch {
		case !isPressed && pressed != nil:
			return *pressed, nil
		case !isPressed:
			released = true
		case released && pressed == nil:
			pressed = &current
		}
	}
	return channel{}, ctx.Err()
}
