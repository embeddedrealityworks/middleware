// Host tests of midi/: UMP layouts against the UMP spec's examples, the byte
// stream parser and encoder, USB-MIDI 1.0 packets.
#include <midi/bytestream.hpp>
#include <midi/ump.hpp>
#include <midi/usb_packet.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace midi = erworks::midi;

namespace {
auto parse(std::vector<std::uint8_t> const &bytes, std::uint8_t group = 0)
  -> std::vector<midi::ump> {
  midi::parser           p{group};
  std::vector<midi::ump> out;
  for (auto b : bytes) {
    p.push(b, [&](midi::ump const &m) {
      out.push_back(m);
    });
  }
  return out;
}

auto encode(std::vector<midi::ump> const &ms, bool running = false)
  -> std::vector<std::uint8_t> {
  midi::encoder             e{running};
  std::vector<std::uint8_t> out;
  for (auto const &m : ms) {
    e.encode(m, [&](std::uint8_t b) {
      out.push_back(b);
    });
  }
  return out;
}

auto to_usb(std::vector<midi::ump> const &ms) -> std::vector<midi::usb_packet> {
  midi::usb_writer              w{};
  std::vector<midi::usb_packet> out;
  for (auto const &m : ms) {
    w.push(m, [&](midi::usb_packet const &p) {
      out.push_back(p);
    });
  }
  return out;
}

auto from_usb(std::vector<midi::usb_packet> const &ps)
  -> std::vector<midi::ump> {
  midi::usb_reader       r{};
  std::vector<midi::ump> out;
  for (auto const &p : ps) {
    r.push(p, [&](midi::ump const &m) {
      out.push_back(m);
    });
  }
  return out;
}

constexpr auto w0(midi::ump const &m) -> std::uint32_t {
  return m.w[0];
}

// UMP layouts, checked at compile time.
static_assert(w0(midi::midi1::note_on(0, 0, 0x3C, 0x64)) == 0x2090'3C64);
static_assert(w0(midi::midi1::note_on(5, 2, 0x3C, 0x64)) == 0x2592'3C64);
static_assert(w0(midi::midi1::message(0, 0xF8)) == 0x10F8'0000);
static_assert(w0(midi::midi1::pitch_bend(0, 0, 8192)) == 0x20E0'0040);
static_assert(midi::midi2::note_on(0, 0, 0x3C, 0xFFFF).w ==
              std::array<std::uint32_t, 4>{0x4090'3C00, 0xFFFF'0000, 0, 0});
static_assert(midi::midi2::program(1, 3, 5, true, 1, 2).w ==
              std::array<std::uint32_t, 4>{0x41C3'0001, 0x0500'0102, 0, 0});
static_assert(midi::midi2::pitch_bend(0, 15, 0x8000'0000).w[0] == 0x40EF'0000);
static_assert(midi::midi2::velocity(
                midi::midi2::note_off(0, 0, 1, 0x1234, 3, 0x5678)) == 0x1234);
static_assert(midi::midi2::attribute(
                midi::midi2::note_off(0, 0, 1, 0x1234, 3, 0x5678)) == 0x5678);
static_assert(midi::midi2::opcode(midi::midi2::cc(0, 4, 7, 1)) ==
              midi::midi2::op::cc);
static_assert(midi::midi2::channel(midi::midi2::cc(0, 4, 7, 1)) == 4);
static_assert(midi::midi2::index(midi::midi2::cc(0, 4, 7, 1)) == 7);
static_assert(midi::words(0x0) == 1 && midi::words(0x3) == 2 &&
              midi::words(0x4) == 2 && midi::words(0x5) == 4 &&
              midi::words(0xB) == 3 && midi::words(0xF) == 4);
static_assert(midi::midi2::note_on(0, 0, 1, 1).size() == 2);
} // namespace

auto main() -> int {
  using boost::ut::expect;
  using boost::ut::operator""_test;
  using bytes = std::vector<std::uint8_t>;
  using umps  = std::vector<midi::ump>;

  "running status"_test = [] {
    auto const u = parse({0x90, 0x3C, 0x64, 0x3E, 0x00, 0x80, 0x3C, 0x40});
    expect(u == umps{midi::midi1::note_on(0, 0, 0x3C, 0x64),
                     midi::midi1::note_on(0, 0, 0x3E,
                                          0), // velocity 0 stays a note on
                     midi::midi1::note_off(0, 0, 0x3C, 0x40)});
    expect(encode(u, true) ==
           bytes{0x90, 0x3C, 0x64, 0x3E, 0x00, 0x80, 0x3C, 0x40});
    expect(encode(u, false) ==
           bytes{0x90, 0x3C, 0x64, 0x90, 0x3E, 0x00, 0x80, 0x3C, 0x40});
  };

  "one data byte messages and the group"_test = [] {
    auto const u = parse({0xC2, 0x05, 0x06, 0xD1, 0x7F}, 3);
    expect(u == umps{midi::midi1::program(3, 2, 5),
                     midi::midi1::program(3, 2, 6),
                     midi::midi1::message(3, 0xD1, 0x7F)});
  };

  "realtime anywhere, running status kept"_test = [] {
    auto const u = parse({0x90, 0xF8, 0x3C, 0xFE, 0x64, 0x3E, 0xF9, 0x01});
    expect(u == umps{midi::midi1::message(0, 0xF8),
                     midi::midi1::message(0, 0xFE),
                     midi::midi1::note_on(0, 0, 0x3C, 0x64),
                     midi::midi1::note_on(0, 0, 0x3E, 0x01)});
  };

  "system common cancels running status"_test = [] {
    auto const u =
      parse({0x90, 0x3C, 0x64, 0xF3, 0x02, 0x3E, 0x01, 0xF6, 0xF2, 0x01, 0x02});
    expect(u == umps{midi::midi1::note_on(0, 0, 0x3C, 0x64),
                     midi::midi1::message(0, 0xF3, 2),
                     midi::midi1::message(0, 0xF6),
                     midi::midi1::message(0, 0xF2, 1, 2)});
  };

  "stray data and undefined status dropped"_test = [] {
    expect(parse({0x01, 0x02, 0xF4, 0x03, 0xF7}).empty());
  };

  "short sysex in one packet"_test = [] {
    auto const u = parse({0xF0, 0x7E, 0x7F, 0x06, 0x01, 0xF7});
    expect(u.size() == 1U);
    expect(u[0].w[0] == 0x3004'7E7FU and u[0].w[1] == 0x0601'0000U);
    expect(encode(u) == bytes{0xF0, 0x7E, 0x7F, 0x06, 0x01, 0xF7});
  };

  "empty sysex"_test = [] {
    auto const u = parse({0xF0, 0xF7});
    expect(u.size() == 1U and u[0].w[0] == 0x3000'0000U);
  };

  "long sysex split, realtime inside"_test = [] {
    bytes in{0xF0};
    for (std::uint8_t i = 0; i < 13; ++i) {
      in.push_back(i);
      if (i == 7) {
        in.push_back(0xF8);
      }
    }
    in.push_back(0xF7);
    auto const u = parse(in);
    // 6 + 6 + 1 bytes: start, continue, end; the clock comes out as it arrives.
    expect(u.size() == 4U);
    expect(midi::sysex7::status(u[0]) == midi::sysex::start and
           midi::sysex7::count(u[0]) == 6);
    expect(u[1] == midi::midi1::message(0, 0xF8));
    expect(midi::sysex7::status(u[2]) == midi::sysex::cont and
           midi::sysex7::count(u[2]) == 6);
    expect(midi::sysex7::status(u[3]) == midi::sysex::end and
           midi::sysex7::count(u[3]) == 1);
    expect(midi::sysex7::byte(u[2], 5) == 11 and
           midi::sysex7::byte(u[3], 0) == 12);
    bytes back = encode(u);
    bytes want = in;
    std::erase(want, std::uint8_t{0xF8});
    want.insert(want.begin() + 7,
                0xF8); // after the first packet's 6 bytes + F0
    expect(back == want);
  };

  "exactly six sysex bytes"_test = [] {
    auto const u = parse({0xF0, 1, 2, 3, 4, 5, 6, 0xF7});
    expect(u.size() == 1U and
           midi::sysex7::status(u[0]) == midi::sysex::complete and
           midi::sysex7::count(u[0]) == 6);
  };

  "a status byte ends an open sysex"_test = [] {
    auto const u = parse({0xF0, 1, 2, 0x90, 0x3C, 0x64});
    expect(u.size() == 2U and
           midi::sysex7::status(u[0]) == midi::sysex::complete and
           u[1] == midi::midi1::note_on(0, 0, 0x3C, 0x64));
  };

  "MT 4 has no byte form"_test = [] {
    midi::encoder e{};
    expect(not e.encode(midi::midi2::note_on(0, 0, 1, 1), [](std::uint8_t) {}));
  };

  "USB packets: every CIN"_test = [] {
    umps const u{
      midi::midi1::note_off(0, 1, 2, 3),     midi::midi1::note_on(1, 1, 2, 3),
      midi::midi1::message(2, 0xA0, 1, 2),   midi::midi1::cc(3, 0, 7, 100),
      midi::midi1::program(4, 0, 5),         midi::midi1::message(5, 0xD0, 9),
      midi::midi1::pitch_bend(6, 0, 0x2000), midi::midi1::message(7, 0xF1, 3),
      midi::midi1::message(8, 0xF2, 1, 2),   midi::midi1::message(9, 0xF3, 4),
      midi::midi1::message(10, 0xF6),        midi::midi1::message(15, 0xFA)};
    auto const                          p = to_usb(u);
    std::vector<midi::usb_packet> const want{
      {0x08, 0x81, 2,    3},
      {0x19, 0x91, 2,    3},
      {0x2A, 0xA0, 1,    2},
      {0x3B, 0xB0, 7,  100},
      {0x4C, 0xC0, 5,    0},
      {0x5D, 0xD0, 9,    0},
      {0x6E, 0xE0, 0, 0x40},
      {0x72, 0xF1, 3,    0},
      {0x83, 0xF2, 1,    2},
      {0x92, 0xF3, 4,    0},
      {0xA5, 0xF6, 0,    0},
      {0xFF, 0xFA, 0,    0}
    };
    expect(p == want);
    expect(from_usb(p) == u);
  };

  "USB sysex: the spec's example and every ending"_test = [] {
    // USB-MIDI 1.0 section 4, F0 00 01 F7: CIN 4 then CIN 5.
    expect(to_usb(parse({
             0xF0, 0x00, 0x01, 0xF7
    })) ==
           std::vector<midi::usb_packet>{{0x04, 0xF0, 0x00, 0x01},
                                         {0x05, 0xF7, 0, 0}});
    expect(to_usb(parse({
             0xF0, 0xF7
    })) ==
           std::vector<midi::usb_packet>{{0x06, 0xF0, 0xF7, 0}});
    expect(to_usb(parse({
             0xF0, 1, 0xF7
    })) ==
           std::vector<midi::usb_packet>{{0x07, 0xF0, 1, 0xF7}});
    for (std::uint8_t len = 0; len < 20; ++len) {
      bytes in{0xF0};
      for (std::uint8_t i = 0; i < len; ++i) {
        in.push_back(i);
      }
      in.push_back(0xF7);
      auto const u = parse(in, 2);
      auto const p = to_usb(u);
      expect(p.size() == (in.size() + 2) / 3) << "length" << len;
      expect(from_usb(p) == u) << "length" << len;
      expect(encode(u) == in) << "length" << len;
    }
  };

  return 0;
}
