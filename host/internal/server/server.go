// Package server supplies the web page, the tuning, and the stick to browsers on the local network.
package server

import (
	"context"
	"embed"
	"encoding/json"
	"io/fs"
	"net"
	"net/http"
	"time"

	"github.com/coder/websocket"

	"github.com/bwees/xpl_ffb/host/internal/flight"
	"github.com/bwees/xpl_ffb/host/internal/link"
	"github.com/bwees/xpl_ffb/host/internal/protocol"
)

const (
	Port = "8420"

	headerTimeout = 5 * time.Second
	writeTimeout  = 2 * time.Second
	maximumTuning = 4096
	anyPublicHost = "192.0.2.1:9"
)

//go:embed all:dist
var page embed.FS

type controller struct {
	link   *link.Link
	flight *flight.Service
}

type flightResponse struct {
	flight.Data
	IsLive bool `json:"isLive"`
}

func New(l *link.Link, service *flight.Service) *http.Server {
	files, err := fs.Sub(page, "dist")
	if err != nil {
		panic(err)
	}
	c := controller{link: l, flight: service}
	mux := http.NewServeMux()
	mux.Handle("GET /", http.FileServerFS(files))
	mux.HandleFunc("GET /api/tuning", c.getTuning)
	mux.HandleFunc("PUT /api/tuning", c.putTuning)
	mux.HandleFunc("GET /api/flight", c.getFlight)
	mux.HandleFunc("GET /api/stick", c.stick)
	return &http.Server{Handler: mux, ReadHeaderTimeout: headerTimeout}
}

// Address is the URL of the page for other devices on the local network.
func Address() string {
	host := "localhost"
	// UDP sends nothing here. It only selects the network interface.
	if connection, err := net.Dial("udp", anyPublicHost); err == nil {
		defer connection.Close()
		host = connection.LocalAddr().(*net.UDPAddr).IP.String()
	}
	return "http://" + net.JoinHostPort(host, Port)
}

func (c controller) getTuning(w http.ResponseWriter, _ *http.Request) {
	reply(w, c.flight.Tuning())
}

func (c controller) putTuning(w http.ResponseWriter, r *http.Request) {
	var tuning flight.Tuning
	if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, maximumTuning)).Decode(&tuning); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	if err := tuning.Validate(); err != nil {
		http.Error(w, err.Error(), http.StatusUnprocessableEntity)
		return
	}
	if err := c.flight.SetTuning(tuning); err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	reply(w, tuning)
}

func (c controller) getFlight(w http.ResponseWriter, _ *http.Request) {
	data, isLive := c.flight.Data()
	reply(w, flightResponse{Data: data, IsLive: isLive})
}

func reply(w http.ResponseWriter, body any) {
	w.Header().Set("Content-Type", "application/json")
	_ = json.NewEncoder(w).Encode(body)
}

func (c controller) stick(w http.ResponseWriter, r *http.Request) {
	client, err := c.link.Attach()
	if err != nil {
		http.Error(w, err.Error(), http.StatusServiceUnavailable)
		return
	}
	defer client.Detach()
	connection, err := websocket.Accept(w, r, nil)
	if err != nil {
		return
	}
	defer connection.CloseNow()
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	go func() {
		defer connection.CloseNow()
		sendFrames(ctx, connection, client)
	}()
	for {
		_, message, err := connection.Read(ctx)
		if err != nil || len(message) != protocol.FrameSize || client.Send(protocol.Frame(message)) != nil {
			return
		}
	}
}

func sendFrames(ctx context.Context, connection *websocket.Conn, client *link.Client) {
	for {
		select {
		case <-ctx.Done():
			return
		case frame, isConnected := <-client.Frames:
			if !isConnected {
				return
			}
			timeout, cancel := context.WithTimeout(ctx, writeTimeout)
			err := connection.Write(timeout, websocket.MessageBinary, frame[:])
			cancel()
			if err != nil {
				return
			}
		}
	}
}
