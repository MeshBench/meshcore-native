// The bridge: main() for a MeshCore application built against the host variant.
//
// A board's runtime calls setup() once and loop() forever, driven by a crystal.
// This calls the same two functions, driven by a socket — the simulator owns the
// clock, the antenna and the console, and this is the only file that knows that.
//
// Nothing here is role-aware, and that is deliberate. A node is a node: a radio
// at a place running an application. Which application — repeater, companion,
// room server, sensor, or something MeshCore has not shipped yet — is settled by
// what gets linked alongside this file, not by anything this file or the
// simulator decides. When upstream adds a new example directory, it builds.
// Sockets, on the three families of desktop this ships for.
//
// Winsock is not a POSIX socket layer with different headers: it needs
// initialising, its handles are not file descriptors, and closesocket is not
// close. Confining that to five lines here is cheaper than the alternative,
// which is a Windows build that silently is not tested.
#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  using sock_t = SOCKET;
  #define BAD_SOCK INVALID_SOCKET
  #define CLOSE_SOCK closesocket
  static int sockRead(sock_t s, void* p, size_t n) { return recv(s, (char*)p, (int)n, 0); }
  static int sockWrite(sock_t s, const void* p, size_t n) { return send(s, (const char*)p, (int)n, 0); }
#else
  #include <arpa/inet.h>
  #include <netinet/in.h>
  #include <netinet/tcp.h>
  #include <sys/socket.h>
  #include <unistd.h>
  using sock_t = int;
  #define BAD_SOCK (-1)
  #define CLOSE_SOCK close
  static int sockRead(sock_t s, void* p, size_t n) { return (int)read(s, p, n); }
  static int sockWrite(sock_t s, const void* p, size_t n) { return (int)write(s, p, n); }
#endif

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <utility>
#include <string>
#include <vector>

#include "target.h"
#include "SimHal.h"

// The application's entry points, as on any Arduino target.
void setup();
void loop();

// Defined by the host variant.
extern uint32_t g_sim_millis;
int g_stuck_irq_ms = 0;
bool g_lenient_receive = false;
// How long the application is busy after it takes a packet from its radio: a
// real MCU spends that verifying, decrypting and deciding whether to forward,
// and a packet that lands meanwhile waits in the chip. Zero, the default, is an
// application that is never late, which no hardware is.
#ifndef SIM_RX_BUSY_MS
#define SIM_RX_BUSY_MS 0
#endif
int g_rx_busy_ms = SIM_RX_BUSY_MS;
// The receiver-noise stream the chip model draws from. Distinct per node so
// two nodes do not read the same "random" bytes at the same instants - which
// is what seeds each node's RNG, its CSMA backoff and its advert jitter. Left
// at 0 the whole mesh drew one stream and every node's timing was correlated.
// Defaults to the identity seed, which the simulator already makes distinct
// per node, so a node differs without the simulator having to send anything;
// XORed so it is not literally the number the keypair is also derived from.
uint64_t g_noise_seed = 0;
bool g_noise_seed_set = false;
extern int g_sf;
extern float g_bwKHz;
extern int g_cr;
extern uint64_t g_identity_seed;

namespace {

// The wire protocol, shared with the simulator's Go side.
constexpr uint8_t kFrame = 0x01;       // a packet, either direction
constexpr uint8_t kTick = 0x02;        // advance simulated time to N ms
constexpr uint8_t kAck = 0x03;         // this node has caught up to N ms
constexpr uint8_t kTxDone = 0x04;      // the waveform has left the antenna
constexpr uint8_t kOriginate = 0x05;   // send a message of the node's own
constexpr uint8_t kConsoleIn = 0x06;   // bytes typed at the node's UART
constexpr uint8_t kConsoleOut = 0x07;  // bytes the node printed
constexpr uint8_t kChannelBusy = 0x08; // is another station on the air here?
constexpr uint8_t kRadioStats = 0x09;  // node -> host: what the chip has seen
constexpr uint8_t kFrameFailed = 0x0A; // host -> node: a frame locked onto and lost
constexpr uint8_t kFrameStarted = 0x0B; // host -> node: a frame whose carrier has begun
constexpr uint8_t kCapFrameFailed = 0x01; // stats byte 47: this bridge takes kFrameFailed
constexpr uint8_t kCapNoLock = 0x02;      // and its chip reads failure 3 as never locked onto
constexpr uint8_t kCapRxFaults = 0x04;    // and failures 4-6: no CRC, the next header before/during the read
constexpr uint8_t kCapFrameStarted = 0x08; // and kFrameStarted
constexpr uint8_t kSignal = 0x0C;       // host -> node: what the next frame measured
constexpr uint8_t kCapSignal = 0x10;    // and kSignal
constexpr uint8_t kCapNetwork = 0x20;   // and the record ends with the sync word and flags
// From the lowest bit: inverted IQ, the rest are filled in, no header, no CRC,
// low data rate optimisation.
constexpr uint8_t kFramingReported = 0x02;

sock_t gFd = BAD_SOCK;
std::deque<uint8_t> gConsoleIn;
std::vector<char> gConsoleOut;

bool readAll(sock_t fd, uint8_t* p, size_t n) {
  while (n) {
    int r = sockRead(fd, p, n);
    if (r <= 0) return false;
    p += r;
    n -= (size_t)r;
  }
  return true;
}

bool writeMsg(sock_t fd, uint8_t kind, const uint8_t* p, size_t n) {
  uint8_t hdr[3] = {kind, (uint8_t)(n >> 8), (uint8_t)n};
  if (sockWrite(fd, hdr, 3) != 3) return false;
  while (n) {
    int w = sockWrite(fd, p, n);
    if (w <= 0) return false;
    p += w;
    n -= (size_t)w;
  }
  return true;
}

// The console seam. MeshCore's applications carry their own CLI on Serial, and
// carrying it over the bridge is what makes clicking a node in the simulator
// reach a real command interface rather than a mock of one.
void consoleWrite(const char* p, size_t n) { gConsoleOut.insert(gConsoleOut.end(), p, p + n); }

int consoleRead() {
  if (gConsoleIn.empty()) return -1;
  int c = gConsoleIn.front();
  gConsoleIn.pop_front();
  return c;
}

int consoleAvailable() { return (int)gConsoleIn.size(); }

int consolePeek() { return gConsoleIn.empty() ? -1 : gConsoleIn.front(); }

void flushConsole() {
  if (gConsoleOut.empty()) return;
  writeMsg(gFd, kConsoleOut, (const uint8_t*)gConsoleOut.data(), gConsoleOut.size());
  gConsoleOut.clear();
}

// Anything the application handed its radio goes out now.
//
// Transmission reaches the wire immediately and is *not* immediately complete:
// isSendComplete() stays false until the engine sends kTxDone. The node cannot
// time its own transmission, because how long the signal occupied the channel is
// a property of the samples the engine generated. Computing it here from the
// airtime estimate would replace the simulation with the formula.
void drainTx() {
  auto& chip = sim_hal.chip();
  if (!chip.hasPendingTx) return;
  chip.hasPendingTx = false;
  writeMsg(gFd, kFrame, chip.pendingTx.data(), chip.pendingTx.size());
}

uint32_t gBusyUntil = 0;

// Frames whose carrier starts at a millisecond this node has not reached yet:
// the engine says once per tick, and a tick can be ten of these.
std::deque<std::pair<uint32_t, std::vector<uint8_t>>> gStarts;

void startFrames() {
  while (!gStarts.empty() && gStarts.front().first <= g_sim_millis) {
    auto& f = gStarts.front().second;
    sim_hal.chip().frameStarted(f.data(), f.size());
    gStarts.pop_front();
  }
}

// One millisecond of the node. The radio's interrupt is serviced every time, as
// an ISR runs whatever the application is doing; the application runs only once
// it has finished with the last packet it took.
void stepNode() {
  sim_hal.beginTick(g_sim_millis);
  startFrames();
  sim_hal.servicePendingIrq();
  if (g_sim_millis < gBusyUntil) return;
  const uint32_t reads = sim_hal.bufferReads();
  loop();
  drainTx();
  if (g_rx_busy_ms > 0 && sim_hal.bufferReads() != reads) gBusyUntil = g_sim_millis + g_rx_busy_ms;
}

sock_t connectTo(const std::string& addr) {
#ifdef _WIN32
  WSADATA wsa;
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return BAD_SOCK;
#endif
  auto colon = addr.rfind(':');
  if (colon == std::string::npos) {
    fprintf(stderr, "bridge: --bridge wants host:port, got %s\n", addr.c_str());
    return BAD_SOCK;
  }
  std::string host = addr.substr(0, colon);
  int port = atoi(addr.c_str() + colon + 1);

  sock_t fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd == BAD_SOCK) return BAD_SOCK;
  sockaddr_in sa{};
  sa.sin_family = AF_INET;
  sa.sin_port = htons((uint16_t)port);
  if (inet_pton(AF_INET, host.c_str(), &sa.sin_addr) != 1) {
    CLOSE_SOCK(fd);
    fprintf(stderr, "bridge: cannot parse address %s\n", host.c_str());
    return BAD_SOCK;
  }
  if (connect(fd, (sockaddr*)&sa, sizeof sa) != 0) {
    CLOSE_SOCK(fd);
    return BAD_SOCK;
  }
  // Nagle would coalesce a frame with the tick that follows it, which is exactly
  // the latency the lockstep round trip exists to avoid paying.
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof one);
  return fd;
}

}  // namespace

int main(int argc, char** argv) {
  std::string bridge;
  int printAirtimeFor = -1;
  for (int i = 1; i < argc; i++) {
    auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
    if (!strcmp(argv[i], "--bridge")) bridge = next();
    // strtoull, and the whole of it. strtoul saturates at ULONG_MAX where a
    // long is 32 bits - every Windows target - so a seed above 2^32 came in
    // as 0xFFFFFFFF, and every node of a run but the first booted with one
    // identity. The simulator sends a value that fits in 32 bits either way,
    // so a seed it sends means the same thing on every platform.
    else if (!strcmp(argv[i], "--seed")) g_identity_seed = strtoull(next(), nullptr, 10);
    else if (!strcmp(argv[i], "--noise-seed")) { g_noise_seed = strtoull(next(), nullptr, 10); g_noise_seed_set = true; }
    else if (!strcmp(argv[i], "--sf")) g_sf = atoi(next());
    else if (!strcmp(argv[i], "--bw-khz")) g_bwKHz = (float)atof(next());
    else if (!strcmp(argv[i], "--cr")) g_cr = atoi(next());
    // Fault injection: how long a raised detection flag refuses to clear.
    // This is the misbehaviour MeshCore 1.17 was written to survive, and
    // without a way to reproduce it the difference between 1.16 and 1.17
    // cannot be observed at all.
    else if (!strcmp(argv[i], "--stuck-irq-ms")) g_stuck_irq_ms = atoi(next());
    // The chip's inbox grace, back on: for reproducing a run made before this
    // build received only what its receiver was listening for.
    else if (!strcmp(argv[i], "--lenient-receive")) g_lenient_receive = true;
    else if (!strcmp(argv[i], "--rx-busy-ms")) g_rx_busy_ms = atoi(next());
    else if (!strcmp(argv[i], "--print-airtime")) printAirtimeFor = atoi(next());
  }

  // A self-report, so the simulator can check that this transcription of the
  // airtime formula still agrees with its own. Two copies of a formula that
  // nothing compares are two formulas.
  if (printAirtimeFor >= 0) {
    printf("%u\n", sim_hal.chip().estAirtimeMs(printAirtimeFor));
    return 0;
  }
  if (bridge.empty()) {
    fprintf(stderr,
            "usage: %s --bridge host:port [--seed N] [--sf N] [--bw-khz F] [--cr N] [--rx-busy-ms N]\n"
            "A MeshCore node with its radio and console on a socket.\n",
            argv[0]);
    return 2;
  }

  gFd = connectTo(bridge);
  if (gFd == BAD_SOCK) {
    fprintf(stderr, "bridge: cannot reach the simulator at %s\n", bridge.c_str());
    return 1;
  }
  Serial.attach(consoleWrite, consoleRead, consoleAvailable, consolePeek);

  // Only if asked for on the command line. A build compiled as a faulty
  // variant already has its value, and overwriting it with the flag default
  // silently turned that whole variant back into a well-behaved one.
  // Per-node receiver noise, so the mesh does not run on one shared stream.
  sim_hal.chip().setNoiseSeed(g_noise_seed_set ? g_noise_seed
                                               : (g_identity_seed ^ 0x9E3779B97F4A7C15ULL));

  if (g_stuck_irq_ms > 0) sim_hal.chip().setStuckIrqMs((uint32_t)g_stuck_irq_ms);
  // This node's clock is the engine's, so the chip can judge when a frame began
  // and refuse one its receiver was not listening for, as silicon does.
  sim_hal.chip().setStrictReceive(!g_lenient_receive);
  setup();
  drainTx();
  flushConsole();

  uint8_t hdr[3];
  for (;;) {
    if (!readAll(gFd, hdr, 3)) break;
    uint16_t n = (uint16_t)((hdr[1] << 8) | hdr[2]);
    std::vector<uint8_t> payload(n);
    if (n && !readAll(gFd, payload.data(), n)) break;

    switch (hdr[0]) {
      case kFrame:
        // Queued, not delivered. The application collects it from recvRaw() on
        // its next loop, exactly as it would drain a real radio's FIFO.
        sim_hal.chip().inbox.push_back(std::move(payload));
        break;

      case kFrameFailed:
        // The first byte is where it failed, as vsx_deliver_frame_failed numbers
        // it: a header the receiver could not read is HeaderErr and nothing
        // more, a payload it could not is RxDone beside CrcErr with the corrupt
        // bytes in the buffer. Without this the firmware's error paths never run.
        if (n >= 1) sim_hal.chip().deliverFrameFailed(payload.data() + 1, n - 1, payload[0]);
        break;

      case kFrameStarted:
        // [start ms:4][frame], from an engine that read kCapFrameStarted. The
        // frame lands in the chip's buffer as it arrives from that millisecond,
        // so a late read can find the next one.
        if (n > 4) {
          uint32_t at = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16) |
                        ((uint32_t)payload[2] << 8) | payload[3];
          gStarts.emplace_back(at, std::vector<uint8_t>(payload.begin() + 4, payload.end()));
        }
        break;

      case kSignal:
        // [rssi:2][snr:2], int16 big-endian quarter-dBs: what the engine said
        // the next frame measured on arrival, for GetPacketStatus to read back.
        // Without it every frame reads the chip's defaults and every link the
        // firmware ranks by SNR looks the same.
        if (n >= 4) {
          int16_t rssi = (int16_t)(((uint16_t)payload[0] << 8) | payload[1]);
          int16_t snr = (int16_t)(((uint16_t)payload[2] << 8) | payload[3]);
          sim_hal.chip().setLastSignal(rssi / 4.0f, snr / 4.0f);
        }
        break;

      case kTxDone:
        sim_hal.chip().transmitFinished();
        break;

      case kChannelBusy:
        // What listen-before-talk asks the radio, answered by the only thing
        // that knows: the engine, which has every waveform in flight and how
        // strongly each arrives here. Sent immediately before the tick it
        // applies to, so the node reads the channel as it was at that instant
        // rather than as it was a tick ago.
        //
        // The power in the channel follows as int16 quarter-dBm, which is what
        // the firmware's noise floor and interference threshold read.
        if (n >= 3) {
          sim_hal.chip().setChannelLevel((int16_t)(((uint16_t)payload[1] << 8) | payload[2]) / 4.0f);
        }
        sim_hal.chip().setChannelBusy(!payload.empty() && payload[0] != 0);
        break;

      case kConsoleIn:
        gConsoleIn.insert(gConsoleIn.end(), payload.begin(), payload.end());
        break;

      case kOriginate:
        // The application owns the mesh instance, not this file, so there is no
        // generic way to make it author a packet — and fabricating one here is
        // exactly what does not work: MeshCore drops what is not a valid packet,
        // correctly, and nothing relays.
        //
        // Said out loud rather than ignored. A silently dropped request looks
        // identical to a message that was sent and reached nobody, which is the
        // single most misleading thing this bridge could do. Originate traffic
        // through the node's own CLI instead — that is what the console is for.
        fprintf(stderr,
                "bridge: this application cannot be asked to originate; "
                "send through its CLI on the console instead\n");
        break;

      case kTick: {
        // Reconcile the node's own clock to network time, then let RadioLib
        // service anything the chip raised. Servicing here rather than from
        // inside the chip means an ISR never runs in the middle of an SPI
        // transaction - which it cannot on hardware either.
        if (n != 4) break;
        uint32_t at = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16) |
                      ((uint32_t)payload[2] << 8) | payload[3];
        // One loop per millisecond of simulated time. Stepping rather than
        // jumping is what keeps timeouts, retries and duty-cycle refill behaving
        // as they do on hardware: a node that sees time move in 500 ms jumps
        // takes different branches.
        //
        // A tick that advances no time still gets one pass, which is the only
        // reason for the second branch. Running that pass unconditionally gave
        // the final millisecond of every advancing tick a second one at the
        // same clock value: beginTick, servicePendingIrq, loop and drainTx all
        // ran twice there. Every timer the firmware runs off this clock fired
        // an extra time at each tick boundary, and a pending interrupt was
        // serviced twice, on every tick, for every node.
        if (g_sim_millis < at) {
          while (g_sim_millis < at) {
            g_sim_millis++;
            // The RTC only has second resolution, so it moves once per 1000 of
            // these - but it has to actually move. Without this the comment
            // above was aspirational: rtc_clock stayed at its construction
            // value forever, so two adverts sent seconds apart carried the
            // same embedded timestamp and hashed identically, and the second
            // was silently deduplicated as a repeat of the first.
            if (g_sim_millis % 1000 == 0) {
              rtc_clock.advance(1);
            }
            stepNode();
          }
        } else {
          stepNode();
        }
        flushConsole();
        {
          // What the chip has seen, alongside the acknowledgement. Cheap, and
          // it turns "the mesh went quiet" into a question with an answer:
          // was the channel busy, or did our chip only say so?
          //
          // The same payload radioserver sends, in the same order. Two writers
          // of one wire format is the arrangement RadioServerSX1262 was written
          // to avoid, and it is only tolerable while they are kept identical:
          // an emulated node and a native one reporting different shapes would
          // make every comparison between them a comparison of our own code.
          auto& c = sim_hal.chip();
          uint32_t st[4] = {c.irqReads(), c.busyReads(), c.busyMs(), c.spuriousRaises()};
          uint8_t sb[51];
          for (int k = 0; k < 4; k++) {
            sb[k*4+0] = (uint8_t)(st[k] >> 24); sb[k*4+1] = (uint8_t)(st[k] >> 16);
            sb[k*4+2] = (uint8_t)(st[k] >> 8);  sb[k*4+3] = (uint8_t)st[k];
          }
          auto put32 = [&](int at, uint32_t v) {
            sb[at+0] = (uint8_t)(v >> 24); sb[at+1] = (uint8_t)(v >> 16);
            sb[at+2] = (uint8_t)(v >> 8);  sb[at+3] = (uint8_t)v;
          };
          auto put16 = [&](int at, uint16_t v) {
            sb[at+0] = (uint8_t)(v >> 8); sb[at+1] = (uint8_t)v;
          };
          sb[16] = c.rxGainReg();
          sb[17] = (uint8_t)c.txPowerDbm();
          sb[18] = c.femEnabled() ? 1 : 0;
          sb[19] = c.mode();
          sb[20] = (uint8_t)c.sf();
          sb[21] = (uint8_t)c.cr();
          put32(22, c.freqHz());
          put32(26, (uint32_t)(c.bwKHz() * 1000.0f + 0.5f));
          put16(30, (uint16_t)c.preambleSyms());
          put16(32, c.irqMask());
          put16(34, c.irqFlags());
          // Always "not answered" here, never "the module was out".
          //
          // A native node has no front-end module wired: SimHal owns an array
          // of pins and nothing drives an enable line into it. Reporting the
          // line as low would be true of the pin and false about the board, and
          // the engine would dock every native node on a board that has a
          // module for a fault it did not have.
          sb[36] = 0;
          // The emulator's tail, so the two writers stay one shape: the DIO1
          // mask, then the console's line rate, which is zero because a native
          // node's console is a socket rather than a UART.
          put16(37, c.dio1Mask());
          put32(39, 0);
          // Events the firmware's IrqMask kept out of the status register.
          // A masked event is silence, and silence reads exactly like a quiet
          // channel, so without this count a firmware that never enabled
          // PREAMBLE_DETECTED and one that never heard a preamble look alike.
          put32(43, c.irqSuppressed());
          // What this bridge takes that an older one would hang up on. The
          // engine sends kFrameFailed only to a node that says so here, because
          // a bridge without that case ends its connection on a kind it does
          // not know, and the engine cannot tell the two apart any other way.
          // A chip older than ABI 1.7 reads failure 3 as a CRC error, so the
          // engine sends it only where this bit says the chip knows better.
          // Failures 4 to 6 need ABI 1.8 and kFrameStarted 1.9, which the vendored chip is.
          // kSignal needs only setLastSignal, which every version has.
          sb[47] = kCapFrameFailed | kCapNoLock | kCapRxFaults | kCapFrameStarted | kCapSignal |
                   kCapNetwork;
          // The tail kCapNetwork promises: which network the radio is on.
          put16(48, c.syncWord());
          sb[50] = (c.invertIq() ? 0x01 : 0) | kFramingReported | (c.headerImplicit() ? 0x04 : 0) |
                   (c.crcOn() ? 0 : 0x08) | (c.lowDataRateOptimize() ? 0x10 : 0);
          writeMsg(gFd, kRadioStats, sb, sizeof(sb));
        }
        if (!writeMsg(gFd, kAck, payload.data(), 4)) goto done;
        break;
      }

      default:
        goto done;
    }
  }
done:
  fprintf(stderr, "bridge: closed after %u ms\n", g_sim_millis);
  CLOSE_SOCK(gFd);
  return 0;
}
