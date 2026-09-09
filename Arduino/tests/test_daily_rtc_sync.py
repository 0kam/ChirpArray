#!/usr/bin/env python3
"""Run the sketch's GNSS/daily-sync functions with simulated RTC, GNSS and SD.

Usage: python3 Arduino/tests/test_daily_rtc_sync.py (requires a C++ compiler).
This checks control flow, not receiver accuracy or physical recording timing.
"""
from pathlib import Path
import re
import subprocess
import tempfile

sketch = (Path(__file__).parents[1] / 'timelapse_recorder/timelapse_recorder.ino').read_text()


def function(name):
    match = re.search(r'^\w+ ' + name + r'\([^\n]*\)\n\{', sketch, re.M)
    assert match, name
    depth = 1
    end = match.end()
    while depth:
        depth += (sketch[end] == '{') - (sketch[end] == '}')
        end += 1
    return sketch[match.start():end]


constants = '\n'.join(re.findall(
    r'^.*(?:#define MY_TIMEZONE_IN_SECONDS|static const .* (?:daily_sync_timeout_ms|sync_cleanup_seconds)|static const char \*sync_day_file).*$',
    sketch, re.M))

mocks = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <vector>
#include <iostream>
uint32_t ticks;
int64_t clock_ns;
uint32_t millis() { return ticks; }
void delay(uint32_t ms) { ticks += ms; clock_ns += int64_t(ms) * 1000000; }
const int GPS = 0, QZ_L1CA = 1, QZ_L1S = 2, LED0 = 0;
void ledOn(int) {} void ledOff(int) {}
struct { template<class T> void println(T) {} } Serial;
struct { int kicks = 0; void kick() { ++kicks; } } Watchdog;
class RtcTime {
  uint32_t seconds; long nanos;
  tm parts() const { time_t s = seconds; return *gmtime(&s); }
public:
  RtcTime(uint32_t sec = 0, long ns = 0): seconds(sec), nanos(ns) {}
  RtcTime(int y, int m, int d, int h, int min, int sec, long ns = 0): nanos(ns) {
    tm t = {}; t.tm_year = y-1900; t.tm_mon = m-1; t.tm_mday = d;
    t.tm_hour = h; t.tm_min = min; t.tm_sec = sec; seconds = timegm(&t);
  }
  uint32_t unixtime() const { return seconds; } long nsec() const { return nanos; }
  int year() const { return parts().tm_year+1900; }
  int month() const { return parts().tm_mon+1; } int day() const { return parts().tm_mday; }
  int hour() const { return parts().tm_hour; } int minute() const { return parts().tm_min; }
  int second() const { return parts().tm_sec; }
};
struct {
  int sets = 0;
  RtcTime getTime() { return RtcTime(clock_ns/1000000000, clock_ns%1000000000); }
  void setTime(RtcTime t) { clock_ns = int64_t(t.unixtime())*1000000000+t.nsec(); ++sets; }
} RTC;
struct SpGnssTime { int year, month, day, hour, minute, sec; uint32_t usec; };
struct SpNavData { SpGnssTime time; int type, posDataExist, posFixMode; };
struct {
  int begins = 0, stops = 0, ends = 0, begin_error = 0, start_error = 0, stop_error = 0;
  int type = 1, fix = 3; bool available = true;
  uint32_t read_delay = 0, begin_delay = 0;
  RtcTime utc;
  int begin() { ++begins; delay(begin_delay); return begin_error; }
  void select(int) {} int start() { return start_error; }
  bool isUpdate() { return available; }
  void getNavData(SpNavData *n) {
    delay(read_delay);
    n->type = type; n->posDataExist = 1; n->posFixMode = fix;
    n->time = {utc.year(), utc.month(), utc.day(), utc.hour(), utc.minute(), utc.second(),
               uint32_t(utc.nsec()/1000)};
  }
  int stop() { ++stops; return stop_error; } int end() { ++ends; return 0; }
} Gnss;
std::vector<uint8_t> disk;
bool read_error, write_error;
const int FILE_READ = 0, FILE_WRITE = 1;
struct File {
  bool good; size_t offset = 0;
  File(bool g, size_t p): good(g), offset(p) {}
  explicit operator bool() const { return good; }
  bool seek(uint32_t p) { offset = p; return good; }
  size_t write(const uint8_t *p, size_t n) {
    if (!good || write_error) return 0;
    disk.resize(offset+n); memcpy(disk.data()+offset, p, n); offset += n; return n;
  }
  int read(void *p, size_t n) {
    if (!good || read_error || disk.size() < offset+n) return 0;
    memcpy(p, disk.data()+offset, n); offset += n; return n;
  }
  void flush() {} void close() {}
};
struct {
  bool exists(const char*) { return !disk.empty(); }
  File open(const char*, int mode) { return File{true, mode == FILE_WRITE ? disk.size() : 0}; }
} theSD;
'''

tests = r'''
uint32_t at(int y, int m, int d, int h=0, int min=0, int sec=0) {
  return RtcTime(y,m,d,h,min,sec).unixtime();
}
void reset(uint32_t now = at(2026,9,9,0,5)) {
  ticks = 0; clock_ns = int64_t(now)*1000000000;
  RTC.sets = 0; Watchdog.kicks = 0; Gnss = {}; disk.clear();
  read_error = write_error = false;
  Gnss.utc = RtcTime(now-MY_TIMEZONE_IN_SECONDS, 123456000);
}
uint32_t savedDay() { uint32_t d=0; assert(disk.size()==sizeof(d)); memcpy(&d,disk.data(),sizeof(d)); return d; }
void daily(int gap=285) {
  uint32_t now = RTC.getTime().unixtime(); syncRTCOncePerDay(now-300, now+gap);
}
int main() {
  reset(); daily();
  assert(RTC.sets==1 && RTC.getTime().nsec()==123456000 && savedDay()==20260909);
  assert(Gnss.stops==1 && Gnss.ends==1);
  // SD state survives a reboot (all volatile GNSS state reset).
  Gnss = {}; daily(); assert(Gnss.begins==0);
  reset(); Gnss.available=false; daily();
  assert(ticks==180000 && RTC.sets==0 && Watchdog.kicks>0 && savedDay()==20260909);
  daily(); assert(Gnss.begins==1); // a timeout also consumes today's attempt
  reset(); daily(184); assert(Gnss.begins==0 && disk.empty());
  daily(185); assert(Gnss.begins==1); // smallest complete reception window
  reset(); daily(-1); assert(Gnss.begins==0 && disk.empty());
  reset(); write_error=true; daily(); assert(Gnss.begins==0);
  reset(); disk={1}; daily(); assert(Gnss.begins==0); // truncated state fails closed
  reset(); rememberSyncDay(20260908); read_error=true; daily(); assert(Gnss.begins==0);
  for (int offset : {-5, 5}) {
    reset(); uint32_t now=RTC.getTime().unixtime(), wake=now+285;
    Gnss.utc=RtcTime(now-MY_TIMEZONE_IN_SECONDS+offset); daily();
    assert(RTC.sets==1 && int64_t(wake)-RTC.getTime().unixtime()==285-offset);
  }
  for (int offset : {-300, 280}) { // do not cross the completed slot or next wakeup guard
    reset(); Gnss.utc=RtcTime(RTC.getTime().unixtime()-MY_TIMEZONE_IN_SECONDS+offset);
    daily(); assert(RTC.sets==0);
  }
  reset(); Gnss.type=4; daily(); assert(RTC.sets==0 && ticks==180000);
  reset(); Gnss.fix=1; daily(); assert(RTC.sets==0 && ticks==180000);
  reset(); Gnss.read_delay=180000; daily(); assert(RTC.sets==0); // late fix cannot be applied
  reset(); Gnss.begin_delay=180000; daily(); assert(RTC.sets==0 && Gnss.ends==1);
  reset(); Gnss.begin_error=-1; daily(); assert(RTC.sets==0 && savedDay()==20260909);
  reset(); Gnss.start_error=-1; daily(); assert(RTC.sets==0 && Gnss.ends==1);
  reset(); Gnss.stop_error=-1; daily(); assert(Gnss.ends==1); // always power down
  reset(); Gnss.available=false; ticks=UINT32_MAX-50; daily();
  assert(ticks==uint32_t(UINT32_MAX-50+180000) && RTC.sets==0); // millis rollover
  reset(at(2026,12,31,23,59,59));
  Gnss.utc=RtcTime(at(2027,1,1)-MY_TIMEZONE_IN_SECONDS); daily();
  assert(RTC.sets==1 && savedDay()==20270101); daily(); assert(Gnss.begins==1);
  reset(at(2026,9,9,0,0,1));
  Gnss.utc=RtcTime(at(2026,9,8,23,59,59)-MY_TIMEZONE_IN_SECONDS); daily();
  assert(RTC.sets==1 && savedDay()==20260909); daily(); assert(Gnss.begins==1);
  reset(at(2026,9,10,0,5)); rememberSyncDay(20260909); daily();
  assert(RTC.sets==1 && savedDay()==20260910);
  std::cout << "Daily RTC sync checks passed\n";
}
'''

with tempfile.TemporaryDirectory(prefix='chirparray-rtc-test-') as tmp:
    source = Path(tmp) / 'test.cpp'
    source.write_text(mocks + constants + '\n' + '\n'.join(function(name) for name in
        ('setRTC', 'localDate', 'rememberSyncDay', 'syncRTCOncePerDay')) + tests)
    executable = Path(tmp) / 'test'
    subprocess.run(['c++', '-std=c++11', '-Wall', '-Wextra', str(source), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
