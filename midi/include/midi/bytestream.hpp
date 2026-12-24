#pragma once

/// @defgroup bytestream MIDI byte stream
/// MIDI 1.0 byte stream (DIN, UART at 31250 baud) to and from UMP.
///
/// @code
/// midi::parser p{};                              // group 0
/// for (auto b : bytes) p.push(b, [](midi::ump const &m) { ... });
/// midi::encoder e{true};                         // with running status
/// e.encode(m, [](std::uint8_t b) { uart_put(b); });
/// @endcode
#include <midi/ump.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::midi {
/// @addtogroup bytestream
/// @{

/// Data bytes after a status byte, or -1 for none defined (F4, F5, F9, FD,
/// and F0/F7, which are handled as SysEx).
constexpr auto data_length(std::uint8_t status) -> int {
  if (status < 0xF0) {
    auto const hi = status >> 4U;
    return hi == 0xC || hi == 0xD ? 1 : 2;
  }
  switch (status) {
  case 0xF1:
  case 0xF3:
    return 1;
  case 0xF2:
    return 2;
  case 0xF6:
  case 0xF8:
  case 0xFA:
  case 0xFB:
  case 0xFC:
  case 0xFE:
  case 0xFF:
    return 0;
  default:
    return -1;
  }
}

/// Bytes to UMP (MT 1, 2 and 3), one byte at a time: running status,
/// realtime bytes anywhere (inside SysEx too), SysEx cut into SysEx7
/// packets. A status byte other than realtime ends an open SysEx; data bytes
/// with no status to go with them are dropped.
struct parser {
  constexpr parser() = default;

  /// @param g the UMP group the messages get.
  constexpr explicit parser(std::uint8_t g) : group{g} {}

  std::uint8_t group = 0; ///< The UMP group the messages get.

  /// One byte; out(ump const &) gets each finished message (0 to 2 of them).
  constexpr void push(std::uint8_t b, auto &&out) {
    if (b >= 0xF8) { // realtime: leaves everything else as it was
      if (data_length(b) == 0) {
        out(midi1::message(group, b));
      }
      return;
    }
    if (b == 0xF0) {
      end_sysex(out);
      running  = 0;
      in_sysex = true;
      first    = true;
      n        = 0;
      return;
    }
    if (b >= 0x80) { // F7 too: ends the SysEx, or is stray
      end_sysex(out);
      running = 0;
      if (b == 0xF7) {
        return;
      }
      auto const len = data_length(b);
      if (len < 0) {
        return;
      }
      if (len == 0) { // F6
        out(midi1::message(group, b));
        return;
      }
      running = b;
      have    = 0;
      return;
    }
    if (in_sysex) {
      if (n == buf.size()) { // more follows, so these 6 are not the end
        out(sysex7::packet(group, first ? sysex::start : sysex::cont,
                           buf.data(), n));
        first = false;
        n     = 0;
      }
      buf[n++] = b;
      return;
    }
    if (running == 0) {
      return;
    }
    buf[have++] = b;
    if (have == data_length(running)) {
      out(midi1::message(group, running, buf[0], have > 1 ? buf[1] : 0));
      have = 0;
      if (running >= 0xF0) { // system common has no running status
        running = 0;
      }
    }
  }

private:
  constexpr void end_sysex(auto &&out) {
    if (in_sysex) {
      out(sysex7::packet(group, first ? sysex::complete : sysex::end,
                         buf.data(), n));
      in_sysex = false;
    }
  }

  std::array<std::uint8_t, 6> buf{};
  std::size_t                 n        = 0; // SysEx bytes in buf
  int                         have     = 0; // data bytes of the running message
  std::uint8_t                running  = 0;
  bool                        in_sysex = false;
  bool                        first    = false;
};

/// UMP (MT 1, 2 and 3) to bytes. Running status leaves out a channel voice
/// status that repeats; system common and SysEx cancel it, realtime does not.
struct encoder {
  constexpr encoder() = default;

  /// @param rs leave out repeated channel voice status bytes.
  constexpr explicit encoder(bool rs) : running_status{rs} {}

  bool running_status = false;

  /// out(std::uint8_t) gets the bytes. False for a message type with no
  /// MIDI 1.0 byte form (MT 0, 4 and up): nothing is sent.
  /// shortcut: MT 4 is not turned into MIDI 1.0 bytes (needs the M2-104
  /// translation); a MIDI 2.0 source must send MT 2 to a DIN port for now.
  constexpr auto encode(ump const &m, auto &&out) -> bool {
    switch (m.type()) {
    case mt::system: {
      auto const s   = m.status();
      auto const len = data_length(s);
      if (len < 0) {
        return false;
      }
      out(s);
      if (len > 0) {
        out(midi1::data1(m));
      }
      if (len > 1) {
        out(midi1::data2(m));
      }
      if (s < 0xF8) {
        last = 0;
      }
      return true;
    }
    case mt::midi1_voice: {
      auto const s = m.status();
      if (not running_status or s != last) {
        out(s);
      }
      last = s;
      out(midi1::data1(m));
      if (data_length(s) > 1) {
        out(midi1::data2(m));
      }
      return true;
    }
    case mt::data64: {
      auto const st = sysex7::status(m);
      last          = 0;
      if (st == sysex::complete or st == sysex::start) {
        out(std::uint8_t{0xF0});
      }
      for (std::size_t i = 0; i < sysex7::count(m); ++i) {
        out(sysex7::byte(m, i));
      }
      if (st == sysex::complete or st == sysex::end) {
        out(std::uint8_t{0xF7});
      }
      return true;
    }
    default:
      return false;
    }
  }

private:
  std::uint8_t last = 0;
};

/// @}
} // namespace erworks::midi
