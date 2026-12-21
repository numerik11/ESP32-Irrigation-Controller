"""Run with python tests/test_scheduler.py using a host C++ compiler or Zig."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / "firmware/ESP32-Irrigation/ESP32-Irrigation.ino").read_text(encoding="utf8")


def definition(signature):
    start = source.index(signature + " {")
    return source[start:source.index("\n}", start) + 2]


harness = r"""
#include <stdint.h>
#include <time.h>
#include <assert.h>
#include <stddef.h>
constexpr int MAX_ZONES = 2;
time_t now = 1700000000, stoppedMinute[MAX_ZONES];
tm clockValue;
time_t fakeTime(void*) {return now;}
tm* fakeLocal(const time_t*, tm* value) {*value = clockValue; return value;}
#define time fakeTime
#define localtime_r fakeLocal
bool zoneActive[2], pendingStart[2], days[2][7] = {{true},{true}};
bool enableStartTime2[2] = {true,true}, blocked;
int startHour[2] = {6,6}, startHour2[2] = {8,8}, startMin[2], startMin2[2];
uint32_t lastScheduleMinute[2][2];
int lastStartSlot[2];
void turnOffZone(int z) {zoneActive[z] = false;}
bool noWaterPeriodActiveNow() {return blocked;}
void cancelStart(int, const char*, bool) {}
void logEvent(int, const char*, const char*, bool) {}
int durationForSlot(int,int) {return 60;}
bool smartRunTime2Allowed(int) {return true;}
int smartWateringDurationForSlot(int,int) {return 60;}
"""
for signature in ("static void cancelQueuedStart(int z)", "static void stopAllWatering()",
                  "bool shouldStartZone(int zone)"):
    harness += "\n" + definition(signature)

harness += r"""
int main() {
  clockValue.tm_year = 126;
  clockValue.tm_hour = 6;
  now = 600;
  assert(!shouldStartZone(0)); // unsynchronised
  now = 1700000000;
  assert(shouldStartZone(0) && lastStartSlot[0] == 1);
  assert(!shouldStartZone(0));
  clockValue.tm_hour = 8;
  assert(shouldStartZone(0) && lastStartSlot[0] == 2);
  clockValue.tm_hour = 6;
  assert(!shouldStartZone(0)); // repeated local hour
  ++clockValue.tm_yday;
  assert(shouldStartZone(0)); // missed midnight
  pendingStart[0] = true;
  clockValue.tm_hour = 8;
  assert(!shouldStartZone(0) && lastStartSlot[0] == 1);
  zoneActive[1] = true;
  stopAllWatering();
  assert(!pendingStart[0] && !zoneActive[1]);
  assert(!shouldStartZone(1)); // OFF arrived before the scheduled tick
  now += 60;
  clockValue.tm_min = startMin2[1] = 1;
  assert(shouldStartZone(1));
  ++clockValue.tm_yday;
  zoneActive[1] = true;
  assert(!shouldStartZone(1));
  zoneActive[1] = false;
  assert(!shouldStartZone(1));
  ++clockValue.tm_yday;
  blocked = true;
  assert(!shouldStartZone(1));
  blocked = false;
  assert(!shouldStartZone(1));
}
"""
with tempfile.TemporaryDirectory() as tmp:
    cpp = Path(tmp) / "scheduler.cpp"
    exe = Path(tmp) / ("scheduler.exe" if os.name == "nt" else "scheduler")
    cpp.write_text(harness, encoding="utf8")
    compiler = [os.environ.get("CXX", "g++")]
    if not shutil.which(compiler[0]):
        compiler = ["zig", "cc"]
    subprocess.run([*compiler, "-std=c++11", str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    print("Scheduler and Stop All checks passed")
