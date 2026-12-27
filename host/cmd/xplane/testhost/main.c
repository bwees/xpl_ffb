#include <dlfcn.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "XPLMDataAccess.h"
#include "XPLMMenus.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

enum { kFramesPerSecond = 60, kNameSize = 256, kMaximumRefs = 32 };

static const double kFlightSeconds = 60;
static const double kTakeoffSeconds = 10;
static const double kStallSeconds = 50;

typedef struct {
  char name[kNameSize];
  float value;
} Ref;

static Ref refs[kMaximumRefs];
static XPLMFlightLoop_f flightLoop;
static volatile sig_atomic_t isStopped;

static Ref *ref(const char *name) {
  for (int i = 0; i < kMaximumRefs; i++) {
    if (refs[i].name[0] == '\0') {
      strncpy(refs[i].name, name, kNameSize - 1);
    }
    if (strcmp(refs[i].name, name) == 0) {
      return &refs[i];
    }
  }
  abort();
}

XPLMDataRef XPLMFindDataRef(const char *name) { return ref(name); }
int XPLMGetDatai(XPLMDataRef data) { return (int)((Ref *)data)->value; }
void XPLMSetDatai(XPLMDataRef data, int value) { ((Ref *)data)->value = value; }
float XPLMGetDataf(XPLMDataRef data) { return ((Ref *)data)->value; }
void XPLMSetDataf(XPLMDataRef data, float value) { ((Ref *)data)->value = value; }
void XPLMEnableFeature(const char *feature, int isEnabled) {}
void XPLMGetPrefsPath(char *path) { strcpy(path, "./Set X-Plane.prf"); }
void XPLMDebugString(const char *text) { fputs(text, stderr); }
XPLMMenuID XPLMFindPluginsMenu(void) { return refs; }
int XPLMAppendMenuItem(XPLMMenuID menu, const char *text, void *item, int unused) { return 0; }
void XPLMRemoveMenuItem(XPLMMenuID menu, int item) {}
void XPLMRegisterFlightLoopCallback(XPLMFlightLoop_f loop, float interval, void *context) { flightLoop = loop; }
void XPLMUnregisterFlightLoopCallback(XPLMFlightLoop_f loop, void *context) { flightLoop = NULL; }

static void fly(double seconds) {
  double time = fmod(seconds, kFlightSeconds);
  int isOnGround = time < kTakeoffSeconds;
  int isStalled = time > kStallSeconds;
  double airborne = time - kTakeoffSeconds;
  double knots = isOnGround ? 7 * time : isStalled ? 45 : fmin(70 + 5 * airborne, 160);
  ref("sim/flightmodel/position/indicated_airspeed")->value = knots;
  ref("sim/flightmodel/position/groundspeed")->value = knots * 0.514;
  ref("sim/flightmodel/forces/g_nrml")->value = isOnGround ? 1 : 1 + 2 * fmax(0, sin(airborne / 3));
  ref("sim/flightmodel/position/alpha")->value = isStalled ? 18 : 4;
  ref("sim/aircraft/overflow/acf_stall_warn_alpha")->value = 14;
  ref("sim/cockpit2/controls/elevator_trim")->value = isOnGround ? 0 : 0.3 * sin(airborne / 8);
  ref("sim/flightmodel/failures/onground_any")->value = isOnGround;
}

static void stop(int signal) { isStopped = 1; }

int main(int count, char **arguments) {
  void *plugin = count == 2 ? dlopen(arguments[1], RTLD_NOW) : NULL;
  if (!plugin) {
    fprintf(stderr, "%s\n", count == 2 ? dlerror() : "usage: testhost <plugin.xpl>");
    return 1;
  }
  int (*start)(char *, char *, char *) = dlsym(plugin, "XPluginStart");
  int (*enable)(void) = dlsym(plugin, "XPluginEnable");
  void (*disable)(void) = dlsym(plugin, "XPluginDisable");
  void (*finish)(void) = dlsym(plugin, "XPluginStop");
  signal(SIGINT, stop);
  signal(SIGTERM, stop);

  char name[kNameSize], signature[kNameSize], description[kNameSize];
  if (!start(name, signature, description) || !enable()) {
    return 1;
  }
  for (int frame = 0; !isStopped; frame++) {
    fly((double)frame / kFramesPerSecond);
    flightLoop(1.0f / kFramesPerSecond, 1.0f / kFramesPerSecond, frame, NULL);
    if (frame % kFramesPerSecond == 0) {
      printf("%3.0f kt  %.1f G  pitch %+.2f (override %d)\n",
             ref("sim/flightmodel/position/indicated_airspeed")->value, ref("sim/flightmodel/forces/g_nrml")->value,
             ref("sim/joystick/yoke_pitch_ratio")->value, (int)ref("sim/operation/override/override_joystick_pitch")->value);
      fflush(stdout);
    }
    usleep(1000000 / kFramesPerSecond);
  }
  disable();
  printf("override %d after stop\n", (int)ref("sim/operation/override/override_joystick_pitch")->value);
  finish();
  return 0;
}
