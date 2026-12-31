"""Exercise the firmware's run pairing and duration formatting without a board."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / "firmware/ESP32-Irrigation/ESP32-Irrigation.ino").read_text(encoding="utf8")


def definition(signature):
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2] + "\n"


# Only the small Arduino String interface used by the index is needed here.
harness = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
constexpr int MAX_ZONES = 16;
struct String {
    char data[128];
    String(const char* s="") { assert(strlen(s)<sizeof(data)); strcpy(data,s); }
    const char* c_str() const { return data; }
    size_t length() const { return strlen(data); }
    int lastIndexOf(const char* key) const {
        const char* last=nullptr;
        for (auto p=strstr(data,key); p; p=strstr(p+1,key)) last=p;
        return last ? int(last-data) : -1;
    }
    bool operator!=(const String& other) const { return strcmp(data,other.data)!=0; }
};
"""
harness += definition("static bool readRunTiming(")
harness += definition("static String runDurationText(")
harness += definition("struct RunHistory {") + ";\n"
harness += r"""
int main() {
    assert(!strcmp(runDurationText(0).c_str(), "0s"));
    assert(!strcmp(runDurationText(385).c_str(), "6m 25s"));
    assert(!strcmp(runDurationText(3665).c_str(), "1h 01m 05s"));
    RunHistory h;
    // Interleaved old CSV records, including a scheduled run stopped manually.
    h.append("start",0,"Front",true,false);
    h.append("start",100,"Back",true,true);
    h.append("stop",200,"Front",false,true);
    h.append("stop",300,"Back",false,true);
    assert(h.count==2 && h.entries[0].startId==1 && !h.entries[0].manual);
    assert(h.entries[1].startId==101 && h.entries[1].manual);
    // A second run is a new row even when zone names are identical.
    h.append("start",400,"Front",true,true);
    h.append("start",500,"Front",true,false);
    h.append("stop; Run=501:0:0",600,"Renamed",false,false);
    assert(h.count==4 && h.entries[2].startId==401 && !h.entries[2].stopped);
    h.append("stop; Run=401:180:1",700,"Front",false,true);
    assert(h.count==4 && h.entries[3].manual && h.entries[3].stopped);
    // Missing starts and unmatched events must not consume another zone's run.
    h.append("start",800,"A",true,false);
    h.append("stop",900,"B",false,false);
    assert(h.count==6 && !h.entries[4].stopped && h.entries[5].startId==0);
    h.append("stop; Run=0:10:1",1000,"A",false,true);
    assert(h.count==7 && !h.entries[4].stopped);
    for (unsigned i=0;i<100;i++) {
        h.append("start",1100+i*100,"C",true,false);
        h.append("stop",1150+i*100,"C",false,false);
    }
    assert(h.truncated && h.count==64);
    assert(h.entries[0].startId==4701 && h.entries[63].startId==11001);
    uint32_t id; unsigned long seconds; bool manual;
    assert(readRunTiming("a; Run=20:125:1",id,seconds,manual));
    assert(manual && id==20 && seconds==125);
    assert(!readRunTiming("a; Run=20:125:1bad",id,seconds,manual));
}
"""
with tempfile.TemporaryDirectory() as tmp:
    cpp = Path(tmp) / "events.cpp"
    exe = Path(tmp) / ("events.exe" if os.name == "nt" else "events")
    cpp.write_text(harness, encoding="utf8")
    compiler = [os.environ.get("CXX", "g++")]
    if not shutil.which(compiler[0]):
        compiler = ["zig", "cc"]
    subprocess.run([*compiler, "-std=c++11", str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    print("Run history checks passed")
