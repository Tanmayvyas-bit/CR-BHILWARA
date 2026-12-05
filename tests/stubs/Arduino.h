// Host-side stand-in for the Arduino core, used only by the DTMS tests.
//
// Time is virtual: g_vt_us advances when the firmware calls millis(), polls
// the serial port, or calls delay(). A test of ten minutes of firmware time
// runs in well under a second, and the fake modem can schedule replies at
// exact simulated times.
#pragma once
#include <string>
#include <deque>
#include <vector>
#include <map>
#include <functional>
#include <cstdio>
#include <cstdarg>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <cctype>
#include <algorithm>

typedef uint8_t byte;
typedef bool boolean;
#define SERIAL_8N1 0x800001c
#define LOW 0
#define HIGH 1
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05

extern uint64_t g_vt_us;
// Each millis() call costs 20 us so busy-wait loops make progress.
inline unsigned long millis() { g_vt_us += 20; return (unsigned long)(g_vt_us / 1000); }
inline void delay(unsigned long ms) { g_vt_us += (uint64_t)ms * 1000; }

// Simulated GPIO. Outputs read back what was written. Tests can supply
// input levels (e.g. contactor feedback) through `readHook`, and observe
// writes through `writeHook`.
struct GpioSim
{
  int level[64] = {};
  int mode[64] = {};
  std::function<int(int pin)> readHook;            // return -1 to use `level`
  std::function<void(int pin, int value)> writeHook;
};
inline GpioSim &gpio() { static GpioSim g; return g; }

inline void pinMode(int pin, int m) { gpio().mode[pin] = m; }
inline void digitalWrite(int pin, int v)
{
  gpio().level[pin] = v ? HIGH : LOW;
  if (gpio().writeHook) gpio().writeHook(pin, v ? HIGH : LOW);
}
inline int digitalRead(int pin)
{
  if (gpio().readHook) { int r = gpio().readHook(pin); if (r >= 0) return r; }
  return gpio().level[pin];
}
inline bool isDigit(char c) { return c >= '0' && c <= '9'; }

template <class T, class U> auto _amin(T a, U b) -> decltype(a < b ? a : b) { return a < b ? a : b; }
template <class T, class U> auto _amax(T a, U b) -> decltype(a > b ? a : b) { return a > b ? a : b; }
#define min(a, b) _amin((a), (b))
#define max(a, b) _amax((a), (b))

class String {
 public:
  std::string s;
  String() {}
  String(const char* p) : s(p ? p : "") {}
  String(const char* p, unsigned int n) : s(p ? p : "", p ? n : 0) {}
  String(const std::string& p) : s(p) {}
  String(char c) : s(1, c) {}
  String(int v, unsigned char = 10) { s = std::to_string(v); }
  String(unsigned int v, unsigned char = 10) { s = std::to_string(v); }
  String(long v, unsigned char = 10) { s = std::to_string(v); }
  String(unsigned long v, unsigned char = 10) { s = std::to_string(v); }
  String(unsigned char v, unsigned char = 10) { s = std::to_string(v); }
  String(float v, unsigned char dp = 2) { char b[64]; snprintf(b, 64, "%.*f", dp, v); s = b; }
  String(double v, unsigned char dp = 2) { char b[64]; snprintf(b, 64, "%.*f", dp, v); s = b; }
  const char* c_str() const { return s.c_str(); }
  unsigned int length() const { return s.size(); }
  bool isEmpty() const { return s.empty(); }
  void reserve(unsigned int n) { s.reserve(n); }
  char charAt(unsigned int i) const { return s[i]; }
  char operator[](unsigned int i) const { return s[i]; }
  void trim() {
    size_t b = s.find_first_not_of(" \t\r\n");
    size_t e = s.find_last_not_of(" \t\r\n");
    s = (b == std::string::npos) ? "" : s.substr(b, e - b + 1);
  }
  void toLowerCase() { for (auto& c : s) c = tolower(c); }
  void toUpperCase() { for (auto& c : s) c = toupper(c); }
  void remove(unsigned int idx, unsigned int cnt = 0xFFFFFFFF) {
    if (idx < s.size()) s.erase(idx, cnt == 0xFFFFFFFF ? std::string::npos : cnt);
  }
  int indexOf(const String& n, unsigned int from = 0) const {
    size_t p = s.find(n.s, from); return p == std::string::npos ? -1 : (int)p;
  }
  int indexOf(char n, unsigned int from = 0) const {
    size_t p = s.find(n, from); return p == std::string::npos ? -1 : (int)p;
  }
  int lastIndexOf(const String& n) const {
    size_t p = s.rfind(n.s); return p == std::string::npos ? -1 : (int)p;
  }
  String substring(unsigned int from) const { return from >= s.size() ? String() : String(s.substr(from)); }
  String substring(unsigned int from, unsigned int to) const {
    if (from >= s.size() || to <= from) return String();
    return String(s.substr(from, to - from));
  }
  bool endsWith(const String& n) const {
    return s.size() >= n.s.size() && s.compare(s.size() - n.s.size(), n.s.size(), n.s) == 0;
  }
  bool startsWith(const String& n) const { return s.rfind(n.s, 0) == 0; }
  long toInt() const { return strtol(s.c_str(), nullptr, 10); }
  unsigned char concat(const String& o) { s += o.s; return 1; }
  unsigned char concat(const char* o) { s += (o ? o : ""); return 1; }
  unsigned char concat(const char* o, unsigned int n) { if (o) s.append(o, n); return 1; }
  unsigned char concat(char o) { s += o; return 1; }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(const char* o) { s += (o ? o : ""); return *this; }
  String& operator+=(char o) { s += o; return *this; }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator!=(const String& o) const { return s != o.s; }
};
inline String operator+(const String& a, const String& b) { String r(a); r += b; return r; }
inline String operator+(const String& a, const char* b) { String r(a); r += b; return r; }
inline String operator+(const char* a, const String& b) { String r(a); r += b; return r; }
inline String operator+(const String& a, char b) { String r(a); r += b; return r; }

// All output goes through the virtual write(), so the modem port can capture
// AT commands while the console port prints.
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) { putchar(c); return 1; }
  size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  void writeStr(const char* p) { while (*p) write((uint8_t)*p++); }
  void print(const String& v) { writeStr(v.c_str()); }
  void print(const char* v) { writeStr(v); }
  void print(char v) { write((uint8_t)v); }
  void print(int v) { writeStr(std::to_string(v).c_str()); }
  void print(unsigned int v) { writeStr(std::to_string(v).c_str()); }
  void print(long v) { writeStr(std::to_string(v).c_str()); }
  void print(unsigned long v) { writeStr(std::to_string(v).c_str()); }
  void print(float v, int dp = 2) { print(String(v, (unsigned char)dp)); }
  void print(double v, int dp = 2) { print(String(v, (unsigned char)dp)); }
  void println() { writeStr("\r\n"); }
  template <class T> void println(T v) { print(v); println(); }
  template <class T> void println(T v, int d) { print(v, d); println(); }
  __attribute__((format(printf, 2, 3)))
  int printf(const char* f, ...) {
    char buf[1024]; va_list a; va_start(a, f); int r = vsnprintf(buf, sizeof buf, f, a); va_end(a);
    writeStr(buf); return r;
  }
};
class Printable { public: virtual size_t printTo(Print&) const = 0; };

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
  size_t readBytes(uint8_t* b, size_t n) {
    size_t got = 0;
    while (got < n) { int c = read(); if (c < 0) break; b[got++] = (uint8_t)c; }
    return got;
  }
  size_t readBytes(char* b, size_t n) { return readBytes((uint8_t*)b, n); }
};

// Port 0 is the console. Any other port is a scripted modem: each line written
// to it goes to `onCommand`, which queues reply bytes with a release time.
class HardwareSerial : public Stream {
 public:
  int port;
  std::deque<std::pair<uint8_t, uint64_t>> rx;   // byte, release time (us)
  std::string line;
  std::function<void(HardwareSerial&, const std::string&)> onCommand;
  bool quiet = false;   // suppress console output
  using Print::write;

  unsigned long baud = 0;   // rate the port is open at, 0 when closed

  HardwareSerial(int p = 0) : port(p) {}
  void begin(unsigned long b, uint32_t = SERIAL_8N1, int8_t = -1, int8_t = -1) { baud = b; }
  void end() { baud = 0; rx.clear(); line.clear(); }
  void flush() {}
  void setRxBufferSize(size_t) {}
  int available() override {
    g_vt_us += 1;
    int n = 0;
    for (auto &e : rx) { if (e.second > g_vt_us) break; n++; }
    return n;
  }
  int read() override {
    if (rx.empty() || rx.front().second > g_vt_us) return -1;
    int c = rx.front().first; rx.pop_front(); return c;
  }
  int peek() override { return (rx.empty() || rx.front().second > g_vt_us) ? -1 : rx.front().first; }
  size_t write(uint8_t c) override {
    if (port == 0) { if (!quiet && c != '\r') putchar(c); return 1; }
    if (c == '\n') { if (onCommand) onCommand(*this, line); line.clear(); }
    else if (c != '\r') line += (char)c;
    return 1;
  }
  // Queues bytes that become readable `delayMs` from now, after anything
  // already queued.
  void queue(const uint8_t* p, size_t n, unsigned long delayMs = 0) {
    uint64_t t = g_vt_us + (uint64_t)delayMs * 1000;
    if (!rx.empty() && rx.back().second > t) t = rx.back().second;
    for (size_t i = 0; i < n; i++) rx.push_back({p[i], t});
  }
  void queue(const std::string& s, unsigned long delayMs = 0) {
    queue((const uint8_t*)s.data(), s.size(), delayMs);
  }
};
extern HardwareSerial Serial;

class EspClass {
 public:
  int restarts = 0;
  uint64_t getEfuseMac() { return 0x112233445566ULL; }
  uint32_t getFreeHeap() { return 200000; }
  uint32_t getMaxAllocHeap() { return 110000; }
  void restart() { restarts++; }
};
extern EspClass ESP;
