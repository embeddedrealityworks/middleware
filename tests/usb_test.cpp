// Host tests of usb/: the USB-MIDI descriptors against the spec's Appendix
// B, enumeration on a fake controller playing the host, MIDI both ways; CDC
// ACM class requests (with an OUT data stage), DTR and bytes both ways.
#include <usb/cdc.hpp>
#include <usb/device.hpp>
#include <usb/midi.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace hal  = erworks::hal;
namespace midi = erworks::midi;
namespace usb  = erworks::usb;
using bytes    = std::vector<std::uint8_t>;

namespace {
// The controller, with the host's side: events and OUT data queued by the
// test, IN data and stalls recorded.
struct fake {
  std::deque<hal::usb_event>                 events;
  std::map<std::uint8_t, std::deque<bytes>>  out; // per endpoint, to read()
  std::map<std::uint8_t, std::vector<bytes>> in;  // per endpoint, write()s
  std::map<std::uint8_t, std::uint16_t>      opened;
  std::uint8_t                               address = 0xFF;
  bool                                       stalled = false;

  void init() {}

  void connect(bool) {}

  void set_address(std::uint8_t a) {
    address = a;
  }

  void open(std::uint8_t ep, hal::usb_ep_type, std::uint16_t n) {
    opened[ep] = n;
  }

  void stall(std::uint8_t, bool on) {
    stalled = on;
  }

  auto write(std::uint8_t ep, std::span<std::uint8_t const> tx) -> bool {
    in[ep].emplace_back(tx.begin(), tx.end());
    return true;
  }

  auto read(std::uint8_t ep, std::span<std::uint8_t> rx) -> std::size_t {
    auto &q = out[ep];
    if (q.empty()) {
      return 0;
    }
    auto p = q.front();
    q.pop_front();
    std::ranges::copy(p, rx.begin());
    return p.size();
  }

  auto poll() -> hal::usb_event {
    if (events.empty()) {
      return {};
    }
    auto e = events.front();
    events.pop_front();
    return e;
  }
};

using midi_device = usb::device<fake, usb::midi<>>;

auto setup(std::uint8_t  type,
           std::uint8_t  req,
           std::uint16_t value,
           std::uint16_t index,
           std::uint16_t length) -> bytes {
  return {type,
          req,
          static_cast<std::uint8_t>(value),
          static_cast<std::uint8_t>(value >> 8U),
          static_cast<std::uint8_t>(index),
          static_cast<std::uint8_t>(index >> 8U),
          static_cast<std::uint8_t>(length),
          static_cast<std::uint8_t>(length >> 8U)};
}

// A control read as the host does it: SETUP, IN packets until a short one or
// wLength, then the status OUT. Empty and stalled = true on a stall.
auto control_in(auto &d, bytes const &s) -> bytes {
  auto &c   = d.controller();
  c.stalled = false;
  c.in[0x80].clear();
  c.out[0].push_back(s);
  c.events.push_back({hal::usb_event::setup, 0});
  d.task();
  std::uint16_t const want = s[6] | (s[7] << 8U);
  bytes               got;
  for (std::size_t k = 0; k < c.in[0x80].size(); ++k) {
    auto const &p = c.in[0x80][k];
    got.insert(got.end(), p.begin(), p.end());
    if (p.size() < usb::ep0_size or got.size() >= want) {
      break;
    }
    c.events.push_back({hal::usb_event::in, 0x80});
    d.task();
  }
  c.out[0].push_back({});
  c.events.push_back({hal::usb_event::out, 0});
  d.task();
  return got;
}

// A no-data control write: SETUP, then the device's zero-length IN goes out.
// True when the device acked it.
auto control_out(auto &d, bytes const &s) -> bool {
  auto &c   = d.controller();
  c.stalled = false;
  c.in[0x80].clear();
  c.out[0].push_back(s);
  c.events.push_back({hal::usb_event::setup, 0});
  d.task();
  if (c.stalled or c.in[0x80].size() != 1 or not c.in[0x80][0].empty()) {
    return false;
  }
  c.events.push_back({hal::usb_event::in, 0x80});
  d.task();
  return true;
}

auto enumerate(auto &d) {
  d.controller().events.push_back({hal::usb_event::reset, 0});
  d.task();
  control_out(d, setup(0x00, 5, 7, 0, 0));
  control_out(d, setup(0x00, 9, 1, 0, 0));
}

// USB-MIDI 1.0 Appendix B.2-B.6, the "simple MIDI adapter" configuration.
bytes const appendix_b{
  0x09, 0x02, 0x65, 0x00, 0x02, 0x01, 0x00, 0x80, 0x32, // configuration
  0x09, 0x04, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, // AC interface
  0x09, 0x24, 0x01, 0x00, 0x01, 0x09, 0x00, 0x01, 0x01, // AC header
  0x09, 0x04, 0x01, 0x00, 0x02, 0x01, 0x03, 0x00, 0x00, // MS interface
  0x07, 0x24, 0x01, 0x00, 0x01, 0x41, 0x00,             // MS header
  0x06, 0x24, 0x02, 0x01, 0x01, 0x00,                   // IN jack, embedded
  0x06, 0x24, 0x02, 0x02, 0x02, 0x00,                   // IN jack, external
  0x09, 0x24, 0x03, 0x01, 0x03, 0x01, 0x02, 0x01, 0x00, // OUT jack, embedded
  0x09, 0x24, 0x03, 0x02, 0x04, 0x01, 0x01, 0x01, 0x00, // OUT jack, external
  0x09, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, // bulk OUT
  0x05, 0x25, 0x01, 0x01, 0x01,                         // CS bulk OUT
  0x09, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, // bulk IN
  0x05, 0x25, 0x01, 0x01, 0x03,                         // CS bulk IN
};
using cdc_device = usb::device<fake, usb::cdc>;

// A control write with a data stage: SETUP, the data OUT, then the device's
// zero-length IN. True when the device acked it.
auto control_out_data(cdc_device &d, bytes const &s, bytes const &data)
  -> bool {
  auto &c   = d.controller();
  c.stalled = false;
  c.in[0x80].clear();
  c.out[0].push_back(s);
  c.events.push_back({hal::usb_event::setup, 0});
  d.task();
  c.out[0].push_back(data);
  c.events.push_back({hal::usb_event::out, 0});
  d.task();
  return not c.stalled and c.in[0x80].size() == 1 and c.in[0x80][0].empty();
}

// The same controller at 480 Mbit/s, or on a full-speed port.
struct fast : fake {
  hal::usb_speed bus = hal::usb_speed::high;

  [[nodiscard]] auto speed() const -> hal::usb_speed {
    return bus;
  }
};

static_assert(hal::usb_high_speed<fast> and not hal::usb_high_speed<fake>);
static_assert(usb::bulk_size<fast> == 512 and usb::bulk_size<fake> == 64);
using fast_midi = usb::device<fast, usb::midi<1, usb::bulk_size<fast>>>;
using fast_cdc  = usb::device<fast, usb::basic_cdc<512>>;

struct no_clock : hal::clock_base {
  [[nodiscard]] auto now() const -> hal::milliseconds {
    static std::uint32_t t = 0;
    return t++ * mp_units::si::milli<mp_units::si::second>;
  }
};

static_assert(hal::usb_serial<usb::cdc_serial<fake, no_clock>>);
static_assert(hal::usb_serial<usb::cdc_serial<fast, no_clock>>);
} // namespace

int main() {
  using namespace boost::ut;

  "descriptors"_test = [] {
    auto const &one = usb::midi<1>::config_descriptor;
    expect(bytes(one.begin(), one.end()) == appendix_b);
    // 4 cables: lengths add up, jack ids run on.
    auto const &four = usb::midi<4>::config_descriptor;
    expect(four.size() == 101U + 3 * 32) << four.size();
    expect(four[2] == (four.size() & 0xFF) and four[3] == (four.size() >> 8U));
    std::size_t walked = 0, ms_len = four[36 + 5] | (four[36 + 6] << 8U);
    for (std::size_t i = 0; i < four.size(); i += four[i]) {
      expect(fatal(four[i] != 0));
      ++walked;
    }
    expect(walked == 5U + 4 * 4 + 4) << walked;
    expect(ms_len == four.size() - 36) << ms_len;
    expect(four[four.size() - 4] == 3_u and
           four[four.size() - 1] == 15_u); // IN jacks 3..15
  };

  "enumeration"_test = [] {
    midi_device d{
      {.vid          = 0x1209,
       .pid          = 0x0001,
       .manufacturer = "erworks",
       .product      = "synth"}
    };
    d.init();
    auto &c = d.controller();
    c.events.push_back({hal::usb_event::reset, 0});
    d.task();
    expect(c.address == 0_u and c.opened.at(0) == 64_u);

    // Linux asks for 64 bytes of the device descriptor first.
    auto dd = control_in(d, setup(0x80, 6, 0x0100, 0, 64));
    expect(dd.size() == 18_u and dd[0] == 18_u and dd[1] == 1_u and
           dd[7] == 64_u);
    expect(dd[8] == std::uint8_t{0x09} and dd[9] == std::uint8_t{0x12} and
           dd[10] == std::uint8_t{0x01} and dd[11] == 0_u);

    // SET_ADDRESS: applied only after the status stage.
    c.out[0].push_back(setup(0x00, 5, 9, 0, 0));
    c.events.push_back({hal::usb_event::setup, 0});
    d.task();
    expect(c.address == 0_u and c.in[0x80].back().empty());
    c.events.push_back({hal::usb_event::in, 0x80});
    d.task();
    expect(c.address == 9_u);

    // Config: 9 bytes, then all 101 in two packets (64 + 37).
    expect(control_in(d, setup(0x80, 6, 0x0200, 0, 9)).size() == 9_u);
    auto cfg = control_in(d, setup(0x80, 6, 0x0200, 0, 255));
    expect(cfg == appendix_b);
    expect(c.in[0x80].size() == 2_u and c.in[0x80][0].size() == 64_u);

    // Strings.
    expect(control_in(d, setup(0x80, 6, 0x0300, 0, 255)) ==
           bytes{4, 3, 0x09, 0x04});
    auto p = control_in(d, setup(0x80, 6, 0x0302, 0x0409, 255));
    expect(p == bytes{12, 3, 's', 0, 'y', 0, 'n', 0, 't', 0, 'h', 0});
    // Short wLength cuts the reply.
    expect(control_in(d, setup(0x80, 6, 0x0302, 0x0409, 2)) == bytes{12, 3});
    // No device qualifier (full speed), no string 3, no class requests.
    expect(control_in(d, setup(0x80, 6, 0x0600, 0, 10)).empty() and c.stalled);
    expect(control_in(d, setup(0x80, 6, 0x0303, 0x0409, 255)).empty() and
           c.stalled);
    expect(not control_out(d, setup(0x21, 0x0A, 0, 0, 0)));

    expect(not d.configured());
    expect(control_in(d, setup(0x80, 8, 0, 0, 1)) == bytes{0});
    expect(control_out(d, setup(0x00, 9, 1, 0, 0)));
    expect(d.configured() and c.opened.at(0x01) == 64_u and
           c.opened.at(0x81) == 64_u);
    expect(control_in(d, setup(0x80, 8, 0, 0, 1)) == bytes{1});
    expect(control_in(d, setup(0x80, 0, 0, 0, 2)) == bytes{0, 0});
    expect(control_out(d, setup(0x01, 11, 0, 1, 0)));     // SET_INTERFACE alt 0
    expect(not control_out(d, setup(0x01, 11, 1, 1, 0))); // no alt 1
    expect(not control_out(d, setup(0x00, 9, 2, 0, 0)));  // no config 2

    c.events.push_back({hal::usb_event::reset, 0});
    d.task();
    expect(not d.configured() and c.address == 0_u);
  };

  "zero-length packet ends a reply that's a multiple of 64"_test = [] {
    // A 31-character product: 64-byte string descriptor, host asks 255.
    midi_device d{{.product = "0123456789012345678901234567890"}};
    d.controller().events.push_back({hal::usb_event::reset, 0});
    d.task();
    auto        s = control_in(d, setup(0x80, 6, 0x0302, 0x0409, 255));
    auto const &w = d.controller().in[0x80];
    expect(s.size() == 64_u and w.size() == 2_u and w[1].empty());
    // Asked for exactly 64: no ZLP.
    control_in(d, setup(0x80, 6, 0x0302, 0x0409, 64));
    expect(d.controller().in[0x80].size() == 1_u);
  };

  "midi both ways"_test = [] {
    midi_device d{};
    auto       &c = d.controller();
    auto       &m = d.function();
    expect(not m.send(midi::midi1::note_on(0, 0, 60, 100))); // not configured
    enumerate(d);

    // Host to device: note on, then a SysEx across 3 packets.
    c.out[0x01].push_back(bytes{0x09, 0x90, 0x3C, 0x7F, 0x04, 0xF0, 0x7E, 0x7F,
                                0x04, 0x06, 0x01, 0x02, 0x06, 0x03, 0xF7,
                                0x00});
    c.events.push_back({hal::usb_event::out, 0x01});
    d.task();
    midi::ump u{};
    expect(m.receive(u) and u == midi::midi1::note_on(0, 0, 0x3C, 0x7F));
    bytes sysex;
    while (m.receive(u)) {
      expect(u.type() == midi::mt::data64);
      for (std::size_t i = 0; i < midi::sysex7::count(u); ++i) {
        sysex.push_back(midi::sysex7::byte(u, i));
      }
    }
    expect(sysex == bytes{0x7E, 0x7F, 0x06, 0x01, 0x02, 0x03});

    // Device to host: one IN transfer per task while the host keeps up.
    expect(m.send(midi::midi1::note_on(0, 1, 64, 1)));
    expect(m.send(midi::midi1::note_off(0, 1, 64, 0)));
    d.task();
    expect(c.in[0x81].size() == 1_u);
    expect(c.in[0x81][0] == bytes{0x09, 0x91, 64, 1, 0x08, 0x81, 64, 0});
    // Busy until the host takes it.
    expect(m.send(midi::midi1::note_on(0, 2, 1, 1)));
    d.task();
    expect(c.in[0x81].size() == 1_u);
    c.events.push_back({hal::usb_event::in, 0x81});
    d.task();
    expect(c.in[0x81].size() == 2_u and
           c.in[0x81][1] == bytes{0x09, 0x92, 1, 1});
  };

  "OUT waits while receive() is behind"_test = [] {
    midi_device d{};
    auto       &c = d.controller();
    enumerate(d);
    bytes notes;
    for (std::uint8_t i = 0; i < 16; ++i) {
      notes.insert(notes.end(), {0x09, 0x90, i, 1});
    }
    for (int k = 0; k < 3; ++k) {
      c.out[0x01].push_back(notes);
      c.events.push_back({hal::usb_event::out, 0x01});
      d.task();
    }
    // 32 fit; the third packet stays in the controller (NAK) till there's room.
    expect(c.out[0x01].size() == 1_u);
    midi::ump u{};
    int       n = 0;
    while (d.function().receive(u)) {
      ++n;
    }
    expect(n == 32_i);
    d.task();
    expect(c.out[0x01].empty());
    while (d.function().receive(u)) {
      ++n;
    }
    expect(n == 48_i);
  };

  "cables past the configured count are dropped"_test = [] {
    usb::device<fake, usb::midi<2>> d{};
    auto                           &c = d.controller();
    c.events.push_back({hal::usb_event::reset, 0});
    d.task();
    c.out[0].push_back(setup(0x00, 9, 1, 0, 0));
    c.events.push_back({hal::usb_event::setup, 0});
    d.task();
    c.out[0x01].push_back(bytes{0x19, 0x90, 1, 1, 0x29, 0x90, 2, 2});
    c.events.push_back({hal::usb_event::out, 0x01});
    d.task();
    midi::ump u{};
    expect(d.function().receive(u) and u.group() == 1_u);
    expect(not d.function().receive(u));
  };
  "cdc: descriptor length, class requests, DTR"_test = [] {
    static_assert(usb::cdc::config_descriptor[2] ==
                  usb::cdc::config_descriptor.size());
    cdc_device d;
    enumerate(d);
    expect(d.configured());
    expect(d.controller().opened.at(0x82) == 8_u and
           d.controller().opened.at(0x81) == 64_u);
    bytes const coding{0x00, 0x96, 0x00, 0x00, 0, 0, 8}; // 38400 8N1
    expect(control_out_data(d, setup(0x21, 0x20, 0, 0, 7), coding));
    expect(control_in(d, setup(0xA1, 0x21, 0, 0, 7)) == coding);
    expect(not d.function().connected());
    expect(control_out(d, setup(0x21, 0x22, 3, 0, 0))); // DTR and RTS
    expect(d.function().connected());
    expect(control_out(d, setup(0x21, 0x22, 0, 0, 0)));
    expect(not d.function().connected());
    expect(not control_out(d, setup(0x21, 0x7F, 0, 0, 0))); // unknown: stalled
    expect(
      not control_out_data(d, setup(0x21, 0x20, 0, 0, 7), {1, 2, 3})); // short
  };

  "cdc: bytes both ways, IN packets always short"_test = [] {
    cdc_device d;
    enumerate(d);
    auto &c = d.controller();
    c.out[0x01].push_back({'h', 'i'});
    c.events.push_back({hal::usb_event::out, 0x01});
    d.task();
    std::array<std::uint8_t, 8> got{};
    expect(d.function().receive(got) == 2_u and got[0] == 'h');
    bytes big(100, 0x55);
    expect(d.function().send(big) == 100_u);
    d.task();
    c.events.push_back({hal::usb_event::in, 0x81});
    d.task();
    expect(c.in[0x81].size() == 2_u);
    expect(c.in[0x81][0].size() == 63_u and c.in[0x81][1].size() == 37_u);
    c.events.push_back({hal::usb_event::in, 0x81});
    d.task();
    expect(d.function().flushed());
  };

  "midi still stalls class requests"_test = [] {
    midi_device d;
    enumerate(d);
    expect(not control_out(d, setup(0x21, 0x22, 1, 0, 0)));
  };

  "high speed: descriptors for this speed and the other"_test = [] {
    auto with = [](std::uint8_t type, bool high) { // appendix B, as sent
      auto d = appendix_b;
      d[1]   = type;
      for (std::size_t const size : {77U, 91U}) { // wMaxPacketSize
        d[size]     = high ? 0x00 : 0x40;
        d[size + 1] = high ? 0x02 : 0x00;
      }
      return d;
    };
    fast_midi d{};
    enumerate(d);
    expect(control_in(d, setup(0x80, 6, 0x0600, 0, 10)) ==
           bytes{10, 6, 0x00, 0x02, 0, 0, 0, 64, 1, 0});
    expect(control_in(d, setup(0x80, 6, 0x0200, 0, 255)) == with(2, true));
    expect(control_in(d, setup(0x80, 6, 0x0700, 0, 255)) == with(7, false));
    expect(d.controller().opened.at(0x01) == 512_u and
           d.controller().opened.at(0x81) == 512_u);

    d.controller().bus = hal::usb_speed::full;
    enumerate(d);
    expect(control_in(d, setup(0x80, 6, 0x0200, 0, 255)) == with(2, false));
    expect(control_in(d, setup(0x80, 6, 0x0700, 0, 255)) == with(7, true));
    expect(d.controller().opened.at(0x01) == 64_u and
           d.controller().opened.at(0x81) == 64_u);
  };

  "high speed: cdc's notification every 16 ms, packets of 511 bytes"_test = [] {
    fast_cdc d;
    enumerate(d);
    auto &c = d.controller();
    expect(control_in(d, setup(0x80, 6, 0x0200, 0, 255))[43] == 8_u);
    bytes const big(600, 0x55);
    expect(d.function().send(big) == 600_u);
    d.task();
    c.events.push_back({hal::usb_event::in, 0x81});
    d.task();
    expect(c.in[0x81].size() == 2_u);
    expect(c.in[0x81][0].size() == 511_u and c.in[0x81][1].size() == 89_u);

    // A whole packet in; the fifth waits for room.
    for (int i = 0; i < 5; ++i) {
      c.out[0x01].push_back(bytes(512, 0xAA));
      c.events.push_back({hal::usb_event::out, 0x01});
      d.task();
    }
    expect(c.out[0x01].size() == 1_u);
    bytes got(2048);
    expect(d.function().receive(got) == 2048_u and got.back() == 0xAA);

    // The same device on a full-speed port.
    c.bus = hal::usb_speed::full;
    c.in[0x81].clear();
    enumerate(d);
    expect(d.function().send(big) == 600_u);
    d.task();
    expect(c.in[0x81].at(0).size() == 63_u);
  };
}
