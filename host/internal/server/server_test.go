package server

import (
	"net/http"
	"net/http/httptest"
	"path/filepath"
	"strings"
	"testing"

	"github.com/bwees/xpl_ffb/host/internal/flight"
	"github.com/bwees/xpl_ffb/host/internal/link"
)

func TestAnInvalidTuningDoesNotGetToTheStick(t *testing.T) {
	l := link.New(func() (link.Device, error) { return nil, link.ErrNotConnected })
	service, err := flight.NewService(l, filepath.Join(t.TempDir(), "tuning.json"))
	if err != nil {
		t.Fatal(err)
	}
	response := httptest.NewRecorder()
	request := httptest.NewRequest(http.MethodPut, "/api/tuning", strings.NewReader(`{"cruiseKnots": 0}`))
	New(l, service).Handler.ServeHTTP(response, request)
	if response.Code != http.StatusUnprocessableEntity || service.Tuning() != flight.DefaultTuning() {
		t.Errorf("status %d, tuning %+v", response.Code, service.Tuning())
	}
}
