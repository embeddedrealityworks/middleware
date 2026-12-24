#pragma once

/// @defgroup usb_packet USB-MIDI packets
/// USB-MIDI 1.0 event packets (USB Device Class Definition for MIDI Devices
/// 1.0, section 4) to and from UMP. A packet is 4 bytes: cable number and
/// Code Index Number (CIN), then up to 3 MIDI bytes. The cable number is the
/// UMP group.
///
/// @code
/// midi::usb_reader r{};
/// r.push(pkt, [](midi::ump const &m) { ... });     // from the OUT endpoint
/// midi::usb_writer w{};
/// w.push(m, [](midi::usb_packet const &p) { ... }); // to the IN endpoint
/// @endcode
///
/// shortcut: USB-MIDI 2.0 (alternate setting 1, which carries UMP words as
/// they are) is not here; it needs no conversion, only the descriptors.
#include <midi/bytestream.hpp>
#include <midi/ump.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::midi {
/// @addtogroup usb_packet
/// @{

using usb_packet = std::array<std::uint8_t, 4>;

/// MIDI bytes a packet of code index number cin carries (0 for the reserved
/// 0 and 1).
constexpr auto cin_length(std::uint8_t cin) -> std::size_t {
  constexpr std::array<std::uint8_t, 16> n{0, 0, 2, 3, 3, 1, 2, 3,
                                           3, 3, 3, 3, 2, 2, 3, 1};
  return n[cin & 0xFU];
}

/// USB packets to UMP: each cable's bytes go through its own parser, which
/// joins the 3-byte SysEx pieces into 6-byte SysEx7 packets.
struct usb_reader {
  constexpr void push(usb_packet const &p, auto &&out) {
    auto const cable = static_cast<std::uint8_t>(p[0] >> 4U);
    auto      &ps    = parsers[cable];
    ps.group         = cable;
    for (std::size_t i = 0; i < cin_length(p[0]); ++i) {
      ps.push(p[1 + i], out);
    }
  }

private:
  std::array<parser, 16> parsers{};
};

/// UMP (MT 1, 2 and 3) to USB packets, cable = group. SysEx goes out 3 bytes
/// at a time (CIN 4), the last piece with CIN 5, 6 or 7.
/// shortcut: one SysEx at a time across all groups; interleaving SysEx on
/// two groups needs a pending buffer per group.
struct usb_writer {
  /// out(usb_packet const &) gets the packets. False when the message has
  /// no MIDI 1.0 form (see encoder::encode).
  constexpr auto push(ump const &m, auto &&out) -> bool {
    auto const cable = static_cast<std::uint8_t>(m.group() << 4U);
    if (m.type() == mt::data64) {
      return enc.encode(m, [&](std::uint8_t b) {
        sysex_byte(cable, b, out);
      });
    }
    usb_packet  p{};
    std::size_t k = 1;
    if (not enc.encode(m, [&](std::uint8_t b) {
          p[k++] = b;
        })) {
      return false;
    }
    auto const   s   = p[1];
    std::uint8_t cin = 0;
    if (s < 0xF0) {
      cin = s >> 4U;
    } else if (s >= 0xF8) {
      cin = 0xF;
    } else {
      cin = std::array<std::uint8_t, 4>{0, 5, 2, 3}[k - 1]; // by length
    }
    p[0] = cable | cin;
    out(p);
    return true;
  }

private:
  constexpr void sysex_byte(std::uint8_t cable, std::uint8_t b, auto &&out) {
    if (n == 3) {
      out(usb_packet{static_cast<std::uint8_t>(cable | 0x4U), pend[0], pend[1],
                     pend[2]});
      n = 0;
    }
    pend[n++] = b;
    if (b == 0xF7) {
      usb_packet p{static_cast<std::uint8_t>(cable | (0x4U + n)), 0, 0, 0};
      for (std::size_t i = 0; i < n; ++i) {
        p[1 + i] = pend[i];
      }
      out(p);
      n = 0;
    }
  }

  encoder                     enc{}; // no running status: USB never uses it
  std::array<std::uint8_t, 3> pend{};
  std::size_t                 n = 0;
};

/// @}
} // namespace erworks::midi
