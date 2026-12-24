// The Arduino platform, for a host.
//
// Ours rather than MeshCore's test mock, because the mock brings its own
// minimal Stream and two definitions of Print cannot coexist. Owning both
// headers keeps the contract in one place.
//
// millis() is the simulator's clock, not the wall clock. Every timing decision
// the firmware makes — CSMA, retransmit delay, duty-cycle refill — reads from
// here, so a node that consulted real time would run at real speed and could
// not be stepped, replayed or made deterministic.
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "Stream.h"

using std::isnan;

// Set by the bridge on every tick.
extern uint32_t g_sim_millis;

inline uint32_t millis() { return g_sim_millis; }
inline uint32_t micros() { return g_sim_millis * 1000; }

// A firmware that busy-waits would hang the simulation: simulated time only
// advances when the bridge says so, so a delay that spun until millis() moved
// would spin forever. Nothing in the repeater's main path calls it.
inline void delay(uint32_t) {}
inline void delayMicroseconds(uint32_t) {}
inline void yield() {}
// The firmware masks interrupts around state its radio ISR also touches. Here
// the "ISR" is a callback the bridge makes between loop() calls, on the same
// thread, so nothing can interleave and there is nothing to mask.
inline void noInterrupts() {}
inline void interrupts() {}

inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return 0; }
inline int analogRead(int) { return 0; }

// Constants rather than macros, for the same reason min and max are templates
// in HostArduino.h: a macro takes the name everywhere, including inside other
// people's headers. Windows has a struct called INPUT, and `#define INPUT 0`
// turned its declaration into `} 0,*P0,*LP0;` - which the compiler reports as
// a missing semicolon in winuser.h, a file nobody here has read.
//
// MeshCore uses these as plain integers, so a constant serves it identically.
constexpr int HIGH = 1;
constexpr int LOW = 0;

// INPUT and OUTPUT are Arduino pin modes and also Windows type names -
// winuser.h declares `} INPUT,*PINPUT,*LPINPUT;` - so in a translation unit
// that includes windows.h these two cannot both exist, whether ours is a
// macro or a constant.
//
// Only the bridge includes windows.h, through winsock2.h, and the bridge
// drives no pins: it is a socket and a process. So it says so, and MeshCore's
// own code - which does use these - is unaffected on every platform.
#ifndef MESHCORE_HOST_BRIDGE
constexpr int INPUT = 0;
constexpr int OUTPUT = 1;
constexpr int INPUT_PULLUP = 2;
#endif

// SPI, which nothing here uses.
//
// MeshCore's std_init takes an SPIClass* so a board can hand it the bus its
// radio is wired to. There is no bus: RadioLib reaches the virtual chip through
// SimHal, and this exists only so the signature resolves. Passing one in would
// be harmless and pointless, which is why the variant passes nullptr.
class SPIClass {
 public:
  void begin() {}
  void begin(int, int, int) {}
  void end() {}
  void setPins(int, int, int) {}
};
extern SPIClass SPI;

// The nRF52's reset-reason bits (POWER->RESETREAS), as its MDK names them.
//
// The host build defines NRF52_PLATFORM, and MeshCore's repeater and room
// server read these masks under it to say why the board last restarted. On a
// real board they come in with the MDK through Arduino.h; here there is no MDK,
// so MeshCore releases that use them did not compile at all. The host board
// reports no reset reason (MainBoard::getResetReason answers 0), so every test
// against them is false, as it is on a board that was simply powered on.
#ifndef POWER_RESETREAS_RESETPIN_Msk
#define POWER_RESETREAS_RESETPIN_Msk (0x1UL)
#define POWER_RESETREAS_DOG_Msk (0x2UL)
#define POWER_RESETREAS_SREQ_Msk (0x4UL)
#define POWER_RESETREAS_LOCKUP_Msk (0x8UL)
#define POWER_RESETREAS_OFF_Msk (0x10000UL)
#define POWER_RESETREAS_LPCOMP_Msk (0x20000UL)
#define POWER_RESETREAS_DIF_Msk (0x40000UL)
#define POWER_RESETREAS_NFC_Msk (0x80000UL)
#define POWER_RESETREAS_VBUS_Msk (0x100000UL)
#endif

// FreeRTOS's tick, which MeshCore measures elapsed time in under
// NRF52_PLATFORM because an nRF52's millis() is worked out from it. Here the
// simulator's clock is the only one, so a tick is one of its milliseconds and
// the rate says so: what MeshCore computes from the pair is exact.
#ifndef configTICK_RATE_HZ
#define configTICK_RATE_HZ 1000
#endif
inline uint32_t xTaskGetTickCount() { return g_sim_millis; }
