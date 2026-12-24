// Host tests of fwupdate/: the STM32 CRC, the header, staging over a fake
// link and from a file, install with power lost after every flash call, and
// the CAN link's frame reassembly.
#include <fwupdate/fwupdate.hpp>
#include <fwupdate/link.hpp>

#include "clock.hpp"

#include <hal/sender.hpp>

#include <async/just.hpp>
#include <async/just_result_of.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace fw  = erworks::fwupdate;
namespace hal = erworks::hal;
using bytes   = std::vector<std::byte>;

namespace {
using namespace hal::units;
constexpr hal::milliseconds to = 10 * ms;

// RAM flash, erased to 0xFF, F4-like blocks: 4 x 1 K then 4 K blocks.
// Programming may only clear bits. After `budget` erase/program calls it
// "loses power": every later call fails.
struct mem {
  bytes data   = bytes(32 * 1024, std::byte{0xFF});
  int   budget = -1;
  int   calls  = 0;
};

struct ram_flash {
  static constexpr std::uint32_t size         = 32 * 1024;
  static constexpr std::uint32_t program_size = 4;
  std::shared_ptr<mem>           m            = std::make_shared<mem>();

  [[nodiscard]] auto block_at(std::uint32_t a) const -> hal::flash_block {
    return a < 4096 ? hal::flash_block{a / 1024 * 1024, 1024}
                    : hal::flash_block{a / 4096 * 4096, 4096};
  }

  [[nodiscard]] auto power() const -> bool {
    ++m->calls;
    return m->budget < 0 or m->calls <= m->budget;
  }

  [[nodiscard]] auto erase(std::uint32_t a) const -> async::sender auto {
    return hal::result_of([*this, a]() -> hal::result<> {
      if (not power()) {
        return std::unexpected(hal::Error::timeout);
      }
      auto const b = block_at(a);
      std::fill_n(m->data.begin() + b.start, b.size, std::byte{0xFF});
      return {};
    });
  }

  [[nodiscard]] auto program(std::uint32_t              a,
                             std::span<std::byte const> in) const
    -> async::sender auto {
    return hal::result_of([*this, a, in]() -> hal::result<> {
      if (a % program_size or in.size() % program_size) {
        return std::unexpected(hal::Error::denied);
      }
      if (not power()) {
        return std::unexpected(hal::Error::timeout);
      }
      for (std::size_t i = 0; i < in.size(); ++i) {
        m->data[a + i] &= in[i];
      }
      return {};
    });
  }

  [[nodiscard]] auto read(std::uint32_t a, std::span<std::byte> out) const
    -> async::sender auto {
    return hal::result_of([m = m, a, out]() -> hal::result<> {
      std::copy_n(m->data.begin() + a, out.size(), out.begin());
      return {};
    });
  }
};

static_assert(hal::flash_memory<ram_flash>);

// The host: what it sends is queued up front, what the device answers is kept.
struct fake_link {
  std::deque<std::byte> in;
  bytes                 out;

  auto send(std::span<std::byte const> b, hal::milliseconds) -> hal::result<> {
    out.insert(out.end(), b.begin(), b.end());
    return {};
  }

  auto read(std::span<std::byte> b, hal::milliseconds) -> hal::result<> {
    if (in.size() < b.size()) {
      return std::unexpected(hal::Error::timeout);
    }
    for (auto &x : b) {
      x = in.front();
      in.pop_front();
    }
    return {};
  }
};

static_assert(fw::byte_link<fake_link>);

auto payload(std::size_t n) -> bytes {
  bytes p(n);
  for (std::size_t i = 0; i < n; ++i) {
    p[i] = static_cast<std::byte>(i * 7 + 3);
  }
  return p;
}

auto crc(std::span<std::byte const> b) -> std::uint32_t {
  fw::soft_crc c;
  return c.feed(b);
}

auto header_for(bytes const &p, std::uint32_t version = 7) -> fw::image_header {
  return {.version = version,
          .size    = static_cast<std::uint32_t>(p.size()),
          .crc     = crc(p)};
}

void push(fake_link &l, std::span<std::byte const> b) {
  l.in.insert(l.in.end(), b.begin(), b.end());
}

void push_chunk(fake_link                 &l,
                std::span<std::byte const> c,
                bool                       corrupt = false) {
  bytes b(c.begin(), c.end());
  auto  k = crc(c);
  if (corrupt) {
    k ^= 1;
  }
  for (int i = 0; i < 4; ++i) {
    b.push_back(static_cast<std::byte>(k >> (8 * i)));
  }
  push(l, b);
}

// The whole protocol for p, every chunk sent once and clean.
void push_image(fake_link &l, bytes const &p) {
  push(l, fw::encode(header_for(p)));
  for (std::size_t i = 0; i < p.size(); i += fw::chunk_size) {
    push_chunk(l,
               std::span{p}.subspan(i, std::min(fw::chunk_size, p.size() - i)));
  }
}

struct fake_file {
  bytes       data;
  std::size_t pos = 0;

  auto read(std::span<std::byte> b) -> std::expected<std::size_t, int> {
    auto const n = std::min(b.size(), data.size() - pos);
    std::copy_n(data.begin() + static_cast<std::ptrdiff_t>(pos), n, b.begin());
    pos += n;
    return n;
  }
};

struct fake_can {
  std::shared_ptr<std::deque<hal::can_frame>> rx =
    std::make_shared<std::deque<hal::can_frame>>();
  std::shared_ptr<std::vector<hal::can_frame>> tx =
    std::make_shared<std::vector<hal::can_frame>>();

  [[nodiscard]] auto init() const -> async::sender auto {
    return async::just();
  }

  [[nodiscard]] auto send(hal::can_frame const &f) const -> async::sender auto {
    return async::just_result_of([tx = tx, f] {
      tx->push_back(f);
    });
  }

  [[nodiscard]] auto receive() const -> async::sender auto {
    return hal::result_of([rx = rx]() -> hal::result<hal::can_frame> {
      if (rx->empty()) {
        return std::unexpected(hal::Error::timeout);
      }
      auto f = rx->front();
      rx->pop_front();
      return f;
    });
  }
};
} // namespace

int main() {
  using namespace boost::ut;

  "crc matches the STM32 unit"_test = [] {
    // ST's reference: the word 0x12345678 from reset gives 0xDF8A8A2B.
    bytes const w{std::byte{0x78}, std::byte{0x56}, std::byte{0x34},
                  std::byte{0x12}};
    expect(crc(w) == 0xDF8A'8A2BU);
    // A short tail is padded with 0xFF.
    bytes const tail{std::byte{0x78}, std::byte{0x56}};
    bytes const padded{std::byte{0x78}, std::byte{0x56}, std::byte{0xFF},
                       std::byte{0xFF}};
    expect(crc(tail) == crc(padded));
  };

  "header round trip and checks"_test = [] {
    fw::image_header const h{
      .flags = 0, .version = 0x0102'0304, .size = 1024, .crc = 0xCAFE'F00D};
    auto b = fw::encode(h);
    expect(fw::decode(std::span<std::byte const, 32>{b}).value() == h);
    b[9] ^= std::byte{1};
    expect(fw::decode(std::span<std::byte const, 32>{b}).error() ==
           hal::Error::crc);
    std::array<std::byte, 32> erased{};
    erased.fill(std::byte{0xFF});
    expect(fw::decode(std::span<std::byte const, 32>{erased}).error() ==
           hal::Error::absent);
    auto odd = fw::encode({.size = 6});
    expect(fw::decode(std::span<std::byte const, 32>{odd}).error() ==
           hal::Error::denied);
  };

  "header bytes match the host tool"_test = [] {
    // fwupdate.py pack of the word 0x12345678, version 7
    // (tools/fwupdate_tool_test.py).
    std::string_view const hex =
      "455246570100000007000000040000002b8a8adf00000000000000008752396a";
    auto const b = fw::encode({.version = 7, .size = 4, .crc = 0xDF8A'8A2BU});
    for (std::size_t i = 0; i < b.size(); ++i) {
      expect(std::to_integer<int>(b[i]) ==
             std::stoi(std::string{hex.substr(2 * i, 2)}, nullptr, 16))
        << i;
    }
  };

  "receive: clean image across mixed blocks"_test = [] {
    ram_flash      f;
    fw::slot const stage{f, 0, 16 * 1024};
    auto const p = payload(5000); // spans 1 K and 4 K blocks, last chunk short
    fake_link  l;
    push_image(l, p);
    auto const h = fw::receive(l, stage, to);
    expect(h.has_value());
    expect(h->size == 5000_u);
    expect(std::ranges::all_of(l.out, [](auto b) {
      return b == fw::ack;
    }));
    expect(l.out.size() == 22_u); // header, 20 chunks, final
    expect(std::equal(p.begin(), p.end(), f.m->data.begin() + 32));
    expect(fw::verify(stage).has_value());
  };

  "receive: a bad chunk is NAKed, then resent"_test = [] {
    ram_flash      f;
    fw::slot const stage{f, 0, 16 * 1024};
    auto const     p = payload(512);
    fake_link      l;
    push(l, fw::encode(header_for(p)));
    push_chunk(l, std::span{p}.first(256), true);
    push_chunk(l, std::span{p}.first(256));
    push_chunk(l, std::span{p}.subspan(256));
    expect(fw::receive(l, stage, to).has_value());
    expect(l.out == bytes{fw::ack, fw::nak, fw::ack, fw::ack, fw::ack});
  };

  "receive: three bad copies give up"_test = [] {
    ram_flash      f;
    fw::slot const stage{f, 0, 16 * 1024};
    auto const     p = payload(256);
    fake_link      l;
    push(l, fw::encode(header_for(p)));
    for (int i = 0; i < 3; ++i) {
      push_chunk(l, p, true);
    }
    expect(fw::receive(l, stage, to).error() == hal::Error::crc);
    expect(l.out == bytes{fw::ack, fw::nak, fw::nak, fw::nak});
    expect(fw::verify(stage).error() ==
           hal::Error::absent); // header never written
  };

  "receive: bad or oversize header is NAKed"_test = [] {
    ram_flash      f;
    fw::slot const stage{f, 0, 4096};
    fake_link      l;
    push(l, fw::encode({.size = 8192}));
    expect(fw::receive(l, stage, to).error() == hal::Error::denied);
    expect(l.out == bytes{fw::nak});
    fake_link l2;
    auto      b  = fw::encode({.size = 4});
    b[28]       ^= std::byte{1};
    push(l2, b);
    expect(fw::receive(l2, stage, to).error() == hal::Error::crc);
    expect(l2.out == bytes{fw::nak});
  };

  "receive: a payload that lies about its CRC fails at the end"_test = [] {
    ram_flash      f;
    fw::slot const stage{f, 0, 16 * 1024};
    auto const     p  = payload(256);
    auto           h  = header_for(p);
    h.crc            ^= 1;
    fake_link l;
    push(l, fw::encode(h));
    push_chunk(l, p);
    expect(fw::receive(l, stage, to).error() == hal::Error::crc);
    expect(l.out == bytes{fw::ack, fw::ack, fw::nak});
  };

  "load from a file"_test = [] {
    ram_flash      f;
    fw::slot const stage{f, 0, 16 * 1024};
    auto const     p  = payload(3000);
    auto const     hb = fw::encode(header_for(p));
    fake_file      file{bytes(hb.begin(), hb.end())};
    file.data.insert(file.data.end(), p.begin(), p.end());
    expect(fw::load(file, stage).value().size == 3000_u);
    fake_file short_file{bytes(hb.begin(), hb.end())};
    short_file.data.insert(short_file.data.end(), p.begin(), p.begin() + 100);
    ram_flash f2;
    expect(fw::load(short_file, fw::slot{f2, 0, 16 * 1024}).error() ==
           hal::Error::bus);
  };

  "install survives power loss at every flash call"_test = [] {
    auto const p      = payload(6000);
    // Count the calls of one clean install first.
    auto       staged = [&] {
      ram_flash f;
      fake_link l;
      push_image(l, p);
      (void) fw::receive(l, fw::slot{f, 16 * 1024, 16 * 1024}, to);
      f.m->calls = 0;
      return f;
    };
    int total = 0;
    {
      auto f = staged();
      expect(fw::install(fw::slot{f, 16 * 1024, 16 * 1024},
                         fw::slot{f, 0, 16 * 1024})
               .has_value());
      total = f.m->calls;
    }
    expect(total > 5);
    for (int cut = 0; cut < total; ++cut) {
      auto           f = staged();
      fw::slot const stage{f, 16 * 1024, 16 * 1024};
      fw::slot const app{f, 0, 16 * 1024};
      f.m->budget = cut;
      expect(not fw::install(stage, app).has_value());
      f.m->budget = -1; // next boot
      expect(fw::verify(stage).has_value()) << "stage lost at cut" << cut;
      expect(fw::install(stage, app).has_value());
      expect(std::equal(p.begin(), p.end(), f.m->data.begin())) << "cut" << cut;
      expect(fw::verify(stage).error() ==
             hal::Error::absent); // done, not again
    }
  };

  "can link: bytes over frames, other ids dropped"_test = [] {
    fw::can_link<fake_can> l{.rx_id = 0x7F0, .tx_id = 0x7F1};
    auto f = [](std::uint32_t id, std::initializer_list<std::uint8_t> d) {
      hal::can_frame fr{.id = id, .dlc = static_cast<std::uint8_t>(d.size())};
      std::ranges::copy(d, fr.data.begin());
      return fr;
    };
    l.bus.rx->push_back(f(0x7F0, {1, 2, 3}));
    l.bus.rx->push_back(f(0x123, {9, 9}));
    l.bus.rx->push_back(f(0x7F0, {4, 5, 6, 7, 8, 9, 10, 11}));
    std::array<std::byte, 5> a{};
    expect(l.read(a, to).has_value());
    expect(a[0] == std::byte{1} and a[4] == std::byte{5});
    std::array<std::byte, 6> b{};
    expect(l.read(b, to).has_value());
    expect(b[0] == std::byte{6} and b[5] == std::byte{11});
    expect(l.read(b, to).error() == hal::Error::timeout);
    auto const tx = payload(10);
    expect(l.send(tx, to).has_value());
    expect(l.bus.tx->size() == 2_u);
    expect(l.bus.tx->at(0).id == 0x7F1U and l.bus.tx->at(0).dlc == 8 and
           l.bus.tx->at(1).dlc == 2);
  };
}
