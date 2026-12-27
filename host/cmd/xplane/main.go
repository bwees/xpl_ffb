// Command xplane is a plugin for X-Plane 11 and 12. Build it with -buildmode=c-shared.
package main

/*
#cgo CFLAGS: -I${SRCDIR}/sdk -DXPLM200 -DXPLM210 -DXPLM300 -DXPLM301
#cgo darwin CFLAGS: -DAPL=1 -DIBM=0 -DLIN=0
#cgo linux CFLAGS: -DAPL=0 -DIBM=0 -DLIN=1
#cgo windows CFLAGS: -DAPL=0 -DIBM=1 -DLIN=0
#cgo darwin LDFLAGS: -Wl,-undefined,dynamic_lookup
#cgo windows LDFLAGS: -L${SRCDIR}/sdk -l:XPLM_64.lib
#include <stdlib.h>
#include <string.h>
#include "XPLMMenus.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

float flightLoop(float sinceLastCall, float sinceLastLoop, int counter, void *context);
*/
import "C"

import (
	"context"
	"net"
	"path/filepath"
	"sync"
	"unsafe"

	"github.com/bwees/xpl_ffb/host/internal/flight"
	"github.com/bwees/xpl_ffb/host/internal/link"
	"github.com/bwees/xpl_ffb/host/internal/server"
	"github.com/bwees/xpl_ffb/host/internal/stick"
)

const (
	name        = "xpl_ffb"
	signature   = "bwees.xpl_ffb"
	description = "Force feedback joystick"

	tuningFile  = "xpl_ffb.json"
	nativePaths = "XPLM_USE_NATIVE_PATHS"
	maximumPath = 4096
	eachFrame   = -1
	succeeded   = 1
	noMenuItem  = -1
	deprecated  = 0
)

type plugin struct {
	aircraft *aircraft
	service  *flight.Service
	menuItem C.int
	stop     func()
}

var running *plugin

func main() {}

//export XPluginStart
func XPluginStart(outName, outSignature, outDescription *C.char) C.int {
	withCString(name, func(text *C.char) { C.strcpy(outName, text) })
	withCString(signature, func(text *C.char) { C.strcpy(outSignature, text) })
	withCString(description, func(text *C.char) { C.strcpy(outDescription, text) })
	withCString(nativePaths, func(feature *C.char) { C.XPLMEnableFeature(feature, 1) })
	return succeeded
}

//export XPluginStop
func XPluginStop() {}

//export XPluginEnable
func XPluginEnable() C.int {
	l := link.New(openStick)
	service, err := flight.NewService(l, filepath.Join(preferences(), tuningFile))
	if err != nil {
		log("the default tuning is in use: " + err.Error())
	}
	ctx, cancel := context.WithCancel(context.Background())
	var tasks sync.WaitGroup
	tasks.Go(func() { l.Run(ctx) })
	tasks.Go(func() { service.Run(ctx) })

	pages := server.New(l, service)
	menuItem := C.int(noMenuItem)
	if listener, err := net.Listen("tcp", ":"+server.Port); err != nil {
		log("the web page is not available: " + err.Error())
	} else {
		tasks.Go(func() { _ = pages.Serve(listener) })
		address := server.Address()
		log("the web page is at " + address)
		withCString(name+": "+address, func(text *C.char) {
			menuItem = C.XPLMAppendMenuItem(C.XPLMFindPluginsMenu(), text, nil, deprecated)
		})
	}

	running = &plugin{
		aircraft: findAircraft(),
		service:  service,
		menuItem: menuItem,
		stop: func() {
			cancel()
			_ = pages.Close()
			tasks.Wait()
		},
	}
	C.XPLMRegisterFlightLoopCallback(C.XPLMFlightLoop_f(C.flightLoop), eachFrame, nil)
	return succeeded
}

//export XPluginDisable
func XPluginDisable() {
	C.XPLMUnregisterFlightLoopCallback(C.XPLMFlightLoop_f(C.flightLoop), nil)
	running.aircraft.release()
	if running.menuItem != noMenuItem {
		C.XPLMRemoveMenuItem(C.XPLMFindPluginsMenu(), running.menuItem)
	}
	running.stop()
	running = nil
}

//export XPluginReceiveMessage
func XPluginReceiveMessage(sender, message C.int, parameter unsafe.Pointer) {}

//export flightLoop
func flightLoop(sinceLastCall, sinceLastLoop C.float, counter C.int, context unsafe.Pointer) C.float {
	running.aircraft.control(running.service.Step(running.aircraft.data()))
	return eachFrame
}

func openStick() (link.Device, error) {
	device, err := stick.OpenDevice()
	if err != nil {
		return nil, err
	}
	return device, nil
}

func preferences() string {
	path := (*C.char)(C.calloc(maximumPath, 1))
	defer C.free(unsafe.Pointer(path))
	C.XPLMGetPrefsPath(path)
	return filepath.Dir(C.GoString(path))
}

func log(message string) {
	withCString(name+": "+message+"\n", func(text *C.char) { C.XPLMDebugString(text) })
}

func withCString(text string, use func(*C.char)) {
	converted := C.CString(text)
	defer C.free(unsafe.Pointer(converted))
	use(converted)
}
