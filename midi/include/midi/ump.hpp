#pragma once

/// @defgroup ump Universal MIDI Packet
/// The Universal MIDI Packet (UMP, M2-104-UM): the one message type every
/// transport here converts to and from. MIDI 1.0 messages are MT 1 (system),
/// 2 (channel voice) and 3 (SysEx7); MIDI 2.0 channel voice is MT 4, so MIDI
/// 2.0 adds message types, not new parsers.
///
/// @code
/// auto const m = midi::midi1::note_on(0, 3, 60, 100); // group 0, channel 3
/// m.type();                                           // midi::mt::midi1_voice
/// auto const n = midi::midi2::note_on(0, 3, 60, 0xFFFF);
/// midi::midi2::velocity(n);                           // 0xFFFF
/// @endcode
///
/// shortcut: no MIDI 1.0 <-> 2.0 voice translation (M2-104 value scaling),
/// Flex Data (MT D) or UMP stream (MT F) builders; add them with the first
/// MIDI 2.0 endpoint.
#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::midi {
/// @addtogroup ump
/// @{

/// Message type: the top nibble of word 0.
enum class mt : std::uint8_t {
  utility     = 0x0, ///< NOOP, jitter reduction.
  system      = 0x1, ///< System common and realtime (MIDI 1.0 F1..FF).
  midi1_voice = 0x2, ///< MIDI 1.0 channel voice.
  data64      = 0x3, ///< SysEx7, 6 bytes per packet.
  midi2_voice = 0x4, ///< MIDI 2.0 channel voice.
  data128     = 0x5, ///< SysEx8 and mixed data sets.
  flex        = 0xD, ///< Flex data.
  stream      = 0xF, ///< UMP stream (endpoint discovery).
};

/// SysEx7 packet status (MT 3, word 0 bits 23..20).
enum class sysex : std::uint8_t {
  complete = 0x0, ///< The whole message in this packet.
  start    = 0x1,
  cont     = 0x2,
  end      = 0x3,
};

/// Words in a UMP of message type t (UMP spec table: 32, 64, 96 or 128 bits).
constexpr auto words(std::uint8_t t) -> std::size_t {
  constexpr std::array<std::uint8_t, 16> n{1, 1, 1, 2, 2, 4, 1, 1,
                                           2, 2, 2, 3, 3, 4, 4, 4};
  return n[t & 0xFU];
}

/// One UMP, up to four 32-bit words; the unused ones are 0.
struct ump {
  std::array<std::uint32_t, 4> w{};

  constexpr auto type() const -> mt {
    return static_cast<mt>(w[0] >> 28U);
  }

  constexpr auto group() const -> std::uint8_t {
    return (w[0] >> 24U) & 0xFU;
  }

  /// Bits 23..16 of word 0: the status byte of MT 1 and 2, opcode and
  /// channel of MT 4.
  constexpr auto status() const -> std::uint8_t {
    return (w[0] >> 16U) & 0xFFU;
  }

  constexpr auto size() const -> std::size_t {
    return words(static_cast<std::uint8_t>(w[0] >> 28U));
  }

  friend constexpr auto operator==(ump const &, ump const &) -> bool = default;
};

namespace detail {
  constexpr auto head(mt           t,
                      std::uint8_t group,
                      std::uint8_t b2,
                      std::uint8_t b1,
                      std::uint8_t b0) -> std::uint32_t {
    return std::uint32_t{static_cast<std::uint8_t>(t)} << 28U |
           std::uint32_t{group & 0xFU} << 24U | std::uint32_t{b2} << 16U |
           std::uint32_t{b1} << 8U | b0;
  }
} // namespace detail

/// MT 0: NOOP.
constexpr auto noop(std::uint8_t group = 0) -> ump {
  return {{detail::head(mt::utility, group, 0, 0, 0)}};
}

/// MT 1 (system) and MT 2 (MIDI 1.0 channel voice): a MIDI 1.0 message as
/// its status and up to two data bytes.
namespace midi1 {
  /// @addtogroup ump
  /// @{

  /// Any MIDI 1.0 message but SysEx; the type follows from the status.
  constexpr auto message(std::uint8_t group,
                         std::uint8_t status,
                         std::uint8_t d1 = 0,
                         std::uint8_t d2 = 0) -> ump {
    return {{detail::head(status >= 0xF0 ? mt::system : mt::midi1_voice, group,
                          status, d1 & 0x7FU, d2 & 0x7FU)}};
  }

  constexpr auto note_off(std::uint8_t group,
                          std::uint8_t ch,
                          std::uint8_t note,
                          std::uint8_t vel) -> ump {
    return message(group, 0x80U | (ch & 0xFU), note, vel);
  }

  constexpr auto note_on(std::uint8_t group,
                         std::uint8_t ch,
                         std::uint8_t note,
                         std::uint8_t vel) -> ump {
    return message(group, 0x90U | (ch & 0xFU), note, vel);
  }

  constexpr auto cc(std::uint8_t group,
                    std::uint8_t ch,
                    std::uint8_t index,
                    std::uint8_t value) -> ump {
    return message(group, 0xB0U | (ch & 0xFU), index, value);
  }

  constexpr auto program(std::uint8_t group, std::uint8_t ch, std::uint8_t p)
    -> ump {
    return message(group, 0xC0U | (ch & 0xFU), p);
  }

  /// value 0..16383, centre 8192.
  constexpr auto pitch_bend(std::uint8_t  group,
                            std::uint8_t  ch,
                            std::uint16_t value) -> ump {
    return message(group, 0xE0U | (ch & 0xFU), value & 0x7FU,
                   (value >> 7U) & 0x7FU);
  }

  constexpr auto data1(ump const &m) -> std::uint8_t {
    return (m.w[0] >> 8U) & 0x7FU;
  }

  constexpr auto data2(ump const &m) -> std::uint8_t {
    return m.w[0] & 0x7FU;
  }

  /// @}
} // namespace midi1

/// MT 3: SysEx7, up to 6 data bytes per packet.
namespace sysex7 {
  /// @addtogroup ump
  /// @{

  /// A packet of status s with bytes (at most 6, each 7-bit).
  constexpr auto packet(std::uint8_t        group,
                        sysex               s,
                        std::uint8_t const *bytes,
                        std::size_t         n) -> ump {
    n = n > 6 ? 6 : n;
    std::array<std::uint8_t, 6> b{};
    for (std::size_t i = 0; i < n; ++i) {
      b[i] = bytes[i] & 0x7FU;
    }
    return {
      {detail::head(
         mt::data64, group,
       static_cast<std::uint8_t>(static_cast<std::uint8_t>(s) << 4U | n),
       b[0], b[1]),
       std::uint32_t{b[2]} << 24U | std::uint32_t{b[3]} << 16U |
         std::uint32_t{b[4]} << 8U | b[5]}
    };
  }

  constexpr auto status(ump const &m) -> sysex {
    return static_cast<sysex>((m.w[0] >> 20U) & 0xFU);
  }

  constexpr auto count(ump const &m) -> std::size_t {
    auto const n = (m.w[0] >> 16U) & 0xFU;
    return n > 6 ? 6 : n;
  }

  /// Data byte i (0..5).
  constexpr auto byte(ump const &m, std::size_t i) -> std::uint8_t {
    return i < 2 ? (m.w[0] >> (8U * (1 - i))) & 0xFFU
                 : (m.w[1] >> (8U * (5 - i))) & 0xFFU;
  }

  /// @}
} // namespace sysex7

/// MT 4: MIDI 2.0 channel voice. Word 0: opcode, channel, then a 16-bit
/// index (note and attribute type, or a controller); word 1: 32-bit data.
namespace midi2 {
  /// @addtogroup ump
  /// @{

  /// Opcodes (word 0 bits 23..20).
  enum class op : std::uint8_t {
    reg_per_note_ctl    = 0x0,
    asn_per_note_ctl    = 0x1,
    rpn                 = 0x2,
    nrpn                = 0x3,
    rel_rpn             = 0x4,
    rel_nrpn            = 0x5,
    per_note_pitch_bend = 0x6,
    note_off            = 0x8,
    note_on             = 0x9,
    poly_pressure       = 0xA,
    cc                  = 0xB,
    program             = 0xC,
    channel_pressure    = 0xD,
    pitch_bend          = 0xE,
    per_note_management = 0xF,
  };

  constexpr auto message(std::uint8_t  group,
                         op            o,
                         std::uint8_t  ch,
                         std::uint8_t  idx_hi,
                         std::uint8_t  idx_lo,
                         std::uint32_t data) -> ump {
    return {
      {detail::head(mt::midi2_voice, group,
       static_cast<std::uint8_t>(
                      static_cast<std::uint8_t>(o) << 4U | (ch & 0xFU)),
       idx_hi, idx_lo),
       data}
    };
  }

  /// Attribute type 0 (none); velocity is 16-bit.
  constexpr auto note_on(std::uint8_t  group,
                         std::uint8_t  ch,
                         std::uint8_t  note,
                         std::uint16_t vel,
                         std::uint8_t  attr_type = 0,
                         std::uint16_t attr      = 0) -> ump {
    return message(group, op::note_on, ch, note & 0x7FU, attr_type,
                   std::uint32_t{vel} << 16U | attr);
  }

  constexpr auto note_off(std::uint8_t  group,
                          std::uint8_t  ch,
                          std::uint8_t  note,
                          std::uint16_t vel,
                          std::uint8_t  attr_type = 0,
                          std::uint16_t attr      = 0) -> ump {
    return message(group, op::note_off, ch, note & 0x7FU, attr_type,
                   std::uint32_t{vel} << 16U | attr);
  }

  constexpr auto poly_pressure(std::uint8_t  group,
                               std::uint8_t  ch,
                               std::uint8_t  note,
                               std::uint32_t v) -> ump {
    return message(group, op::poly_pressure, ch, note & 0x7FU, 0, v);
  }

  constexpr auto
    cc(std::uint8_t group, std::uint8_t ch, std::uint8_t index, std::uint32_t v)
      -> ump {
    return message(group, op::cc, ch, index & 0x7FU, 0, v);
  }

  /// Bank select goes with the program when bank_valid.
  constexpr auto program(std::uint8_t group,
                         std::uint8_t ch,
                         std::uint8_t p,
                         bool         bank_valid = false,
                         std::uint8_t msb        = 0,
                         std::uint8_t lsb        = 0) -> ump {
    return message(group, op::program, ch, 0, bank_valid ? 1 : 0,
                   std::uint32_t{p & 0x7FU} << 24U |
                     std::uint32_t{msb & 0x7FU} << 8U | (lsb & 0x7FU));
  }

  constexpr auto channel_pressure(std::uint8_t  group,
                                  std::uint8_t  ch,
                                  std::uint32_t v) -> ump {
    return message(group, op::channel_pressure, ch, 0, 0, v);
  }

  /// Centre 0x8000'0000.
  constexpr auto
    pitch_bend(std::uint8_t group, std::uint8_t ch, std::uint32_t v) -> ump {
    return message(group, op::pitch_bend, ch, 0, 0, v);
  }

  constexpr auto per_note_pitch_bend(std::uint8_t  group,
                                     std::uint8_t  ch,
                                     std::uint8_t  note,
                                     std::uint32_t v) -> ump {
    return message(group, op::per_note_pitch_bend, ch, note & 0x7FU, 0, v);
  }

  constexpr auto opcode(ump const &m) -> op {
    return static_cast<op>(m.status() >> 4U);
  }

  constexpr auto channel(ump const &m) -> std::uint8_t {
    return m.status() & 0xFU;
  }

  /// Note number or controller index.
  constexpr auto index(ump const &m) -> std::uint8_t {
    return (m.w[0] >> 8U) & 0x7FU;
  }

  constexpr auto attribute_type(ump const &m) -> std::uint8_t {
    return m.w[0] & 0xFFU;
  }

  constexpr auto velocity(ump const &m) -> std::uint16_t {
    return m.w[1] >> 16U;
  }

  constexpr auto attribute(ump const &m) -> std::uint16_t {
    return m.w[1] & 0xFFFFU;
  }

  constexpr auto data(ump const &m) -> std::uint32_t {
    return m.w[1];
  }

  /// @}
} // namespace midi2

/// @}
} // namespace erworks::midi
