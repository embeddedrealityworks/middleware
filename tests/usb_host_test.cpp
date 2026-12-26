// Host tests of the USB host stack: a controller with a simulated keyboard or
// stick on it. The devices check the order of what they are asked, answer
// wrongly on request, and the stick carries a FAT file system.
#include <fatfs/fatfs.hpp>
#include <usb/host.hpp>
#include <usb/keyboard.hpp>
#include <usb/storage.hpp>

#include "clock.hpp"

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace hal   = erworks::hal;
namespace usb   = erworks::usb;
namespace fatfs = erworks::fatfs;
using bytes     = std::vector<std::uint8_t>;
using boost::ut::expect;
using boost::ut::operator""_test;
using namespace hal::units;

namespace {
// A millisecond goes by at every look.
struct ticking {
  static inline std::uint32_t t = 0;

  [[nodiscard]] static auto now() -> hal::milliseconds {
    return ++t * ms;
  }
};

constexpr std::uint8_t halt = 1; // CLEAR_FEATURE

// What every device does on EP0.
struct device {
  bytes descriptor{18,   1,  0,    2,    0, 0, 0, 64, // EP0: 64 bytes
                   0x34, 18, 0x78, 0x56, 0, 1, 0, 0,  0, 1};
  bytes config;

  std::uint8_t                 address = 0, configured = 0;
  std::map<std::uint8_t, bool> halted;         // by endpoint
  bool                         mute   = false; // no answer to anything
  int                          resets = 0;
  std::vector<bytes>           class_requests;

  virtual ~device() = default;

  virtual void reset() {
    address = configured = 0;
    halted.clear();
    ++resets;
  }

  auto control(bytes const &s, std::span<std::uint8_t> data)
    -> hal::result<std::size_t> {
    auto const give = [&](bytes const &b) -> std::size_t {
      auto const n = std::min(b.size(), data.size());
      std::copy_n(b.begin(), n, data.begin());
      return n;
    };
    if (s[0] == 0x80 and s[1] == 6) {
      return s[3] == 1 ? give(descriptor) : give(config);
    }
    if (s[0] == 0 and s[1] == 5) {
      address = s[2];
      return 0U;
    }
    if (s[0] == 0 and s[1] == 9) {
      configured = s[2];
      return 0U;
    }
    if (s[0] == 2 and s[1] == halt) {
      halted[s[4]] = false;
      return 0U;
    }
    if ((s[0] & 0x60U) == 0x20U) {
      class_requests.push_back(s);
      return class_request(s);
    }
    return std::unexpected(hal::Error::denied);
  }

  virtual auto class_request(bytes const &) -> hal::result<std::size_t> {
    return 0U;
  }

  virtual auto in(std::size_t room) -> hal::result<bytes> = 0;
  virtual auto out(bytes const &) -> hal::result<>        = 0;
};

device *plugged = nullptr;

struct fake {
  static inline std::map<std::uint8_t, std::uint16_t> opened;
  static inline bool stale = false; // a halt cleared, not yet opened again

  void init() {}

  static auto connected() -> bool {
    return plugged != nullptr;
  }

  static auto reset_port(hal::milliseconds) -> hal::result<hal::usb_speed> {
    opened = {
      {0, 8}
    };
    stale = false;
    plugged->reset();
    return hal::usb_speed::full;
  }

  static void open(std::uint8_t ep, std::uint16_t n) {
    opened[ep] = n;
    stale      = false;
  }

  static auto control(std::uint8_t                     a,
                      std::span<std::uint8_t const, 8> s,
                      std::span<std::uint8_t>          data,
                      hal::milliseconds) -> hal::result<std::size_t> {
    std::size_t const length = s[6] | s[7] << 8U;
    expect(length == data.size());
    if (plugged == nullptr or plugged->mute or a != plugged->address) {
      return std::unexpected(hal::Error::timeout);
    }
    // Longer packets than the controller was told.
    if (std::min(length, plugged->descriptor.size()) > opened[0] and
        opened[0] < plugged->descriptor[7]) {
      return std::unexpected(hal::Error::overrun);
    }
    if (s[0] == 2 and s[1] == halt) {
      stale = true;
    }
    return plugged->control({s.begin(), s.end()}, data);
  }

  static auto transfer(std::uint8_t a,
                       std::uint8_t ep,
                       hal::usb_ep_type,
                       std::span<std::uint8_t> data,
                       hal::milliseconds) -> hal::result<std::size_t> {
    if (plugged == nullptr or plugged->mute or a != plugged->address) {
      return std::unexpected(hal::Error::timeout);
    }
    expect(plugged->configured == 1 and opened.contains(ep) and not stale);
    if (plugged->halted[ep]) {
      return std::unexpected(hal::Error::denied);
    }
    if ((ep & 0x80U) == 0) {
      auto const r = plugged->out({data.begin(), data.end()});
      return r ? hal::result<std::size_t>{data.size()}
               : std::unexpected(r.error());
    }
    auto const r = plugged->in(data.size());
    if (not r) {
      return std::unexpected(r.error());
    }
    if (r->size() > data.size()) {
      return std::unexpected(hal::Error::overrun);
    }
    std::ranges::copy(*r, data.begin());
    return r->size();
  }
};

static_assert(hal::usb_host_controller<fake>);

using host_t = usb::host<fake, ticking, usb::keyboard, usb::storage>;

struct keys : device {
  std::deque<bytes> reports;
  bool              boot_only = false;

  keys() {
    // Two interfaces: the media keys', then the keyboard with its HID
    // descriptor between interface and endpoint.
    config = {9, 2,  59,   0, 2, 1, 0,  0xA0, 50, //
              9, 4,  0,    0, 1, 3, 0,  0,    0,  //
              9, 33, 17,   1, 0, 1, 34, 30,   0,  //
              7, 5,  0x82, 3, 4, 0, 10,           //
              9, 4,  1,    0, 1, 3, 1,  1,    0,  //
              9, 33, 17,   1, 0, 1, 34, 63,   0,  //
              7, 5,  0x81, 3, 8, 0, 10};
  }

  auto class_request(bytes const &s) -> hal::result<std::size_t> override {
    if (boot_only or s[1] == 0x0A) {
      return std::unexpected(hal::Error::denied); // neither is needed
    }
    return 0U;
  }

  auto in(std::size_t room) -> hal::result<bytes> override {
    expect(room == 8U);
    if (reports.empty()) {
      return std::unexpected(hal::Error::nack);
    }
    auto r = reports.front();
    reports.pop_front();
    return r;
  }

  auto out(bytes const &) -> hal::result<> override {
    return std::unexpected(hal::Error::denied);
  }
};

struct stick : device {
  std::vector<bytes> disk = std::vector<bytes>(32768, bytes(512, 0)); // 16 MB
  std::uint32_t      told_blocks = 32768, told_size = 512;
  std::uint8_t       kind     = 0; // INQUIRY's
  int                starting = 0; // TEST UNIT READYs until it is
  std::uint8_t       key = 0, code = 0;
  std::vector<int>   commands;
  std::size_t        largest = 0; // blocks in a command

  // Misbehaviour, once each.
  bool fail_next = false, stall_data = false, stall_status = false,
       bad_tag = false, short_data = false, residue = false, hang = false;

  enum { command, data_in, data_out, status } phase = command;

  bytes         wrapper, data;
  std::uint32_t lba  = 0;
  std::uint8_t  good = 0;

  stick() {
    config = {9, 2, 32,   0, 1,  1, 0, 0x80, 100, //
              9, 4, 0,    0, 2,  8, 6, 0x50, 0,   //
              7, 5, 0x81, 2, 64, 0, 0,            //
              7, 5, 0x02, 2, 64, 0, 0};
  }

  void reset() override {
    device::reset();
    phase = command;
  }

  auto class_request(bytes const &s) -> hal::result<std::size_t> override {
    expect(s == bytes{0x21, 0xFF, 0, 0, 0, 0, 0, 0});
    phase = command;
    hang  = false;
    return 0U;
  }

  void sense(std::uint8_t k, std::uint8_t c) {
    key  = k;
    code = c;
    good = 1;
  }

  auto out(bytes const &b) -> hal::result<> override {
    if (phase == data_out) {
      expect(b.size() % 512 == 0U);
      for (std::size_t i = 0; good == 0 and i < b.size() / 512; ++i) {
        disk[lba + i].assign(b.begin() + 512 * i, b.begin() + 512 * (i + 1));
      }
      phase = status;
      return {};
    }
    expect(phase == command and b.size() == 31U and b[0] == 'U' and
           b[3] == 'C');
    wrapper = b;
    bytes const c{b.begin() + 15, b.end()};
    commands.push_back(c[0]);
    good = 0;
    data = {};
    std::size_t const want =
      b[8] | b[9] << 8U | b[10] << 16U | std::size_t{b[11]} << 24U;
    auto const n = static_cast<std::size_t>(c[7] << 8U | c[8]);
    lba =
      static_cast<std::uint32_t>(c[2] << 24U | c[3] << 16U | c[4] << 8U | c[5]);
    switch (c[0]) {
    case 0x00:
      if (starting > 0) {
        --starting;
        sense(starting % 2 == 0 ? 6 : 2, starting % 2 == 0 ? 0x28 : 4);
      } else if (code == 0x3A) {
        good = 1;
      }
      break;
    case 0x03:
      expect(want == 18U);
      data     = bytes(18, 0);
      data[2]  = key;
      data[12] = code;
      if (code != 0x3A) {
        key = code = 0;
      }
      break;
    case 0x12:
      data    = bytes(36, 0);
      data[0] = kind;
      break;
    case 0x25: {
      auto const last = told_blocks - 1;
      for (auto const v : {last, told_size}) {
        for (int s = 24; s >= 0; s -= 8) {
          data.push_back(static_cast<std::uint8_t>(v >> s));
        }
      }
      break;
    }
    case 0x28:
    case 0x2A:
      expect(want == n * 512 and lba + n <= disk.size());
      largest = std::max(largest, n);
      if (std::exchange(fail_next, false)) {
        good = 1;
      } else if (c[0] == 0x28) {
        for (std::size_t i = 0; i < n; ++i) {
          data.insert(data.end(), disk[lba + i].begin(), disk[lba + i].end());
        }
      }
      break;
    default:
      expect(false);
    }
    phase = want == 0 ? status : (b[12] & 0x80U) != 0 ? data_in : data_out;
    return {};
  }

  auto in(std::size_t room) -> hal::result<bytes> override {
    if (hang) {
      return std::unexpected(hal::Error::nack);
    }
    if (phase == data_in) {
      phase = status;
      if (good != 0 or std::exchange(stall_data, false)) {
        halted[0x81] = true;
        return std::unexpected(hal::Error::denied);
      }
      if (std::exchange(short_data, false)) {
        data.resize(data.size() - 100);
      }
      return data;
    }
    expect(phase == status and room == 64U);
    if (std::exchange(stall_status, false)) {
      halted[0x81] = true;
      return std::unexpected(hal::Error::denied);
    }
    phase = command;
    bytes s{'U', 'S', 'B', 'S'};
    s.insert(s.end(), wrapper.begin() + 4, wrapper.begin() + 8);
    s.insert(s.end(), {0, 0, 0, 0, good});
    if (std::exchange(bad_tag, false)) {
      ++s[4];
    }
    if (std::exchange(residue, false)) {
      s[8] = 1;
    }
    return s;
  }
};

void run(host_t &h, int n = 400) {
  for (int i = 0; i < n; ++i) {
    h.task();
  }
}

auto ok(auto sender) -> hal::result<> {
  return hal::wait(std::move(sender), 1 * ms);
}

auto text(usb::keyboard<host_t::port_type> &k) -> std::string {
  std::string s;
  while (auto const e = k.next()) {
    s += e->pressed ? '+' : '-';
    if (auto const c = e->character(); c != 0) {
      s += c;
    } else {
      s += '<' + std::to_string(e->code) + '>';
    }
  }
  return s;
}
} // namespace

auto main() -> int {
  "enumeration: found, addressed, configured, gone"_test = [] {
    host_t h;
    keys   k;
    h.init();
    run(h);
    expect(not h.device() and h.status().has_value());
    plugged = &k;
    run(h, 20);
    expect(k.resets == 0); // it settles first
    run(h);
    auto const d = h.device();
    expect(d and d->vid == 0x1234 and d->pid == 0x5678 and d->class_id == 0 and
           d->speed == hal::usb_speed::full);
    expect(k.address == 1 and k.configured == 1 and k.resets == 1);
    expect(fake::opened[0] == 64U);
    // The boot keyboard, not the other HID interface.
    expect(h.get<usb::keyboard>().present());
    expect(not h.get<usb::storage>().present());
    expect(k.class_requests.front() == bytes{0x21, 0x0B, 0, 0, 1, 0, 0, 0});
    plugged = nullptr;
    h.task();
    expect(not h.device() and not h.get<usb::keyboard>().present());
  };

  "a device that is swapped between two looks is found again"_test = [] {
    host_t h;
    keys   first;
    stick  second;
    plugged = &first;
    run(h);
    plugged = &second; // address 0: nobody answers at 1
    run(h, 2000);
    expect(h.device() and h.get<usb::storage>().present() and
           not h.get<usb::keyboard>().present());
    plugged = nullptr;
  };

  "bad devices: three tries, and no reading past what they sent"_test = [] {
    auto const outcome = [](auto change) {
      host_t h;
      keys   k;
      change(k);
      plugged = &k;
      run(h, 3000);
      auto const r = std::tuple{h.status(), k.resets, h.device().has_value(),
                                h.get<usb::keyboard>().present()};
      plugged      = nullptr;
      h.task();
      expect(h.status().has_value()); // a new plug, a new start
      return r;
    };
    hal::result<> const bus    = std::unexpected(hal::Error::bus);
    hal::result<> const silent = std::unexpected(hal::Error::timeout);
    expect(outcome([](keys &k) {
             k.mute = true;
           }) == std::tuple{silent, 3, false, false});
    expect(outcome([](keys &k) {
             k.descriptor[7] = 0; // EP0 of no size
           }) == std::tuple{bus, 3, false, false});
    expect(outcome([](keys &k) {
             k.descriptor[1] = 7;
           }) == std::tuple{bus, 3, false, false});
    expect(outcome([](keys &k) {
             k.config[2] = 8;
           }) == std::tuple{bus, 3, false, false});
    expect(outcome([](keys &k) {
             k.config[2] = 200; // more than it has
           }) == std::tuple{bus, 3, false, false});
    // Configured, but nothing for the classes.
    hal::result<> const fine{};
    expect(outcome([](keys &k) {
             k.config[34] = 0; // a descriptor of length 0
           }) == std::tuple{fine, 1, true, false});
    expect(outcome([](keys &k) {
             k.config[52] = 200; // one past the end
           }) == std::tuple{fine, 1, true, false});
    expect(outcome([](keys &k) {
             k.config[56] = 0; // packets of no size
           }) == std::tuple{fine, 1, true, false});
    expect(outcome([](keys &k) {
             k.config[56] = 65; // and larger than the buffer
           }) == std::tuple{fine, 1, true, false});
    expect(outcome([](keys &k) {
             k.config[56] = 7; // or smaller than a report
           }) == std::tuple{fine, 1, true, false});
    // A long configuration: the first 256 bytes do.
    expect(outcome([](keys &k) {
             k.config.resize(300, 0);
             k.config[2] = 300 & 0xFF;
             k.config[3] = 1;
           }) == std::tuple{fine, 1, true, true});
    expect(outcome([](keys &k) {
             k.boot_only = true; // refuses SET_PROTOCOL
           }) == std::tuple{fine, 1, true, true});
  };

  "keyboard: down, up, modifiers, too many keys"_test = [] {
    host_t h;
    keys   k;
    plugged = &k;
    run(h);
    auto &kb  = h.get<usb::keyboard>();
    k.reports = {
      {0, 0, 4, 0, 0, 0, 0, 0}, // a
      {2, 0, 4, 5, 0, 0, 0, 0}, // shift, b
    };
    run(h);
    expect(k.reports.size() == 1U); // the first has not been read yet
    expect(text(kb) == "+a");
    run(h);
    expect(text(kb) == "+<225>+B");
    k.reports = {
      {2, 0, 1, 1, 1, 1, 1, 1}
    };
    run(h);
    expect(text(kb).empty()); // rolled over: nothing changed
    k.reports = {
      {2, 0, 5, 4, 0, 0, 0, 0}
    };
    run(h);
    expect(text(kb).empty()); // another order is no change
    k.reports = {
      {2, 0, 5, 5, 4, 4, 0, 0}
    };
    run(h);
    expect(text(kb).empty()); // nor is a key told twice
    k.reports = {
      {0, 0, 5, 6, 7, 8, 9, 10}
    };
    run(h);
    expect(text(kb) == "-<225>-a+c+d+e+f+g");
    k.reports = {
      {0, 0, 11, 12, 13, 14, 15, 16}
    }; // all six at once
    run(h);
    expect(text(kb) == "-c-b-d-e-f-g+h+i+j+k+l+m");
    // A halt is cleared and the next report comes.
    k.halted[0x81] = true;
    k.reports      = {
      {0, 0, 11, 0, 0, 0, 0, 0}
    };
    run(h);
    static_cast<void>(text(kb));
    expect(not k.halted[0x81] and k.reports.empty());
    plugged = nullptr;
    h.task();
    expect(text(kb) == "-h"); // pulled out while held
  };

  "keyboard: characters"_test = [] {
    auto const c = [](std::uint8_t code, std::uint8_t modifiers = 0) {
      return usb::key_event{code, true, modifiers}.character();
    };
    expect(c(4) == 'a' and c(29, 0x20) == 'Z' and c(30) == '1');
    expect(c(39) == '0' and c(39, 2) == ')' and c(40) == '\n');
    expect(c(44) == ' ' and c(45, 2) == '_' and c(56) == '/');
    expect(c(56, 2) == '?' and c(0x58) == '\n' and c(0x63) == '.');
    expect(c(4, 1) == 0 and c(4, 0x40) == 0 and c(0x39) == 0 and c(3) == 0 and
           c(0x64) == 0 and c(0xE1) == 0);
  };

  "stick: starts slowly, then its size"_test = [] {
    host_t h;
    stick  s;
    auto   d = h.get<usb::storage>().drive();
    static_assert(hal::block_device<decltype(d)>);
    expect(ok(d.init()).error() == hal::Error::absent);
    s.starting = 4;
    plugged    = &s;
    run(h);
    expect(h.get<usb::storage>().present() and d.block_count() == 0U);
    expect(ok(d.init()).has_value());
    expect(d.block_count() == 32768U);
    expect(std::ranges::count(s.commands, 0) == 5);
    // What cannot be used.
    auto const refused = [&] {
      auto const r = ok(d.init());
      expect(d.block_count() == 0U);
      return r ? std::optional<hal::Error>{} : r.error();
    };
    s.kind = 5; // a CD drive
    expect(refused() == hal::Error::denied);
    s.kind      = 0;
    s.told_size = 4096;
    expect(refused() == hal::Error::denied);
    s.told_size   = 512;
    s.told_blocks = 0; // READ CAPACITY(16) wanted
    expect(refused() == hal::Error::denied);
    s.told_blocks = 32768;
    s.key         = 2;
    s.code        = 0x3A; // an empty card reader
    expect(refused() == hal::Error::absent);
    s.key = s.code = 0;
    s.starting     = 100'000;
    expect(refused() == hal::Error::timeout);
    plugged = nullptr;
  };

  "stick: a file system on it"_test = [] {
    host_t h;
    stick  s;
    plugged = &s;
    run(h);
    auto d = h.get<usb::storage>().drive();
    expect(ok(d.init()).has_value() and fatfs::format(d).has_value());
    std::array<std::byte, 3000> data{};
    std::ranges::fill(data, std::byte{0x5A});
    {
      fatfs::volume v{d};
      expect(v.mount().has_value());
      auto f = v.open("/A.TXT", fatfs::mode::write);
      expect(f and f->write(data) and f->close());
    }
    plugged = nullptr;
    h.task();
    expect(ok(d.init()).error() == hal::Error::absent and
           d.block_count() == 0U);
    plugged = &s;
    run(h);
    expect(ok(d.init()).has_value()); // the same drive object
    fatfs::volume v{d};
    expect(v.mount().has_value());
    auto                        f = v.open("/A.TXT", fatfs::mode::read);
    std::array<std::byte, 3000> back{};
    expect(f and f->read(back) == 3000U and back == data);
    plugged = nullptr;
  };

  "stick: 8-byte packets"_test = [] {
    host_t h;
    stick  s;
    s.config[22] = s.config[29] = 8;
    plugged                     = &s;
    run(h);
    expect(ok(h.get<usb::storage>().drive().init()).has_value());
    plugged = nullptr;
  };

  "stick: an endpoint without a packet size is none"_test = [] {
    host_t h;
    stick  s;
    s.config[22] = 0;
    plugged      = &s;
    run(h);
    expect(h.device() and not h.get<usb::storage>().present());
    plugged = nullptr;
  };

  "stick: long transfers in pieces, bounds"_test = [] {
    host_t h;
    stick  s;
    plugged = &s;
    run(h);
    auto d = h.get<usb::storage>().drive();
    expect(ok(d.init()).has_value());
    std::vector<std::byte> data(300 * 512);
    for (std::size_t i = 0; i < data.size(); ++i) {
      data[i] = static_cast<std::byte>(i / 512 + i % 7);
    }
    expect(ok(d.write(32768 - 300, data)).has_value());
    std::vector<std::byte> back(data.size());
    expect(ok(d.read(32768 - 300, back)).has_value() and back == data);
    expect(s.largest == 128U);
    auto const n = s.commands.size();
    expect(ok(d.read(32768 - 299, back)).error() == hal::Error::denied);
    expect(ok(d.read(0xFFFF'FFFF, back)).error() == hal::Error::denied);
    expect(ok(d.write(0, std::span{data}.first(100))).error() ==
           hal::Error::denied);
    expect(s.commands.size() == n);
    plugged = nullptr;
  };

  "stick: what goes wrong is reported, and the next command works"_test = [] {
    host_t h;
    stick  s;
    plugged = &s;
    run(h);
    auto d = h.get<usb::storage>().drive();
    expect(ok(d.init()).has_value());
    std::array<std::byte, 1024> b{};

    auto const read = [&] {
      auto const r = ok(d.read(7, b));
      return r ? std::optional<hal::Error>{} : r.error();
    };
    auto const write = [&] {
      auto const r = ok(d.write(7, b));
      return r ? std::optional<hal::Error>{} : r.error();
    };
    auto const works = [&] {
      expect(not read() and not write());
    };
    works();
    s.fail_next = true;
    s.key       = 3;
    expect(read() == hal::Error::crc);
    works();
    s.fail_next = true;
    s.key       = 7;
    expect(write() == hal::Error::denied);
    works();
    s.stall_data = true;
    expect(read() == hal::Error::bus);
    works();
    s.stall_status = true; // allowed: asked again
    expect(not read());
    works();
    s.bad_tag = true;
    expect(read() == hal::Error::bus);
    works();
    s.short_data = true;
    expect(read() == hal::Error::bus);
    works();
    s.residue = true;
    expect(write() == hal::Error::bus);
    works();
    s.hang = true;
    expect(read() == hal::Error::timeout);
    works();
    // Another medium: nothing goes to it until init().
    s.fail_next = true;
    s.key       = 6;
    s.code      = 0x28;
    expect(write() == hal::Error::absent and d.block_count() == 0U);
    auto const n = s.commands.size();
    expect(write() == hal::Error::absent and s.commands.size() == n);
    expect(ok(d.init()).has_value());
    works();
    plugged = nullptr;
    expect(read() == hal::Error::timeout);
  };
}
