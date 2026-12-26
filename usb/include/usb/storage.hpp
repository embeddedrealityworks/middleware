#pragma once

/// @defgroup storage USB storage
/// A USB stick or hard disk on a usb::host (mass storage class, bulk-only
/// transport, SCSI commands), as a hal::block_device that a file system goes
/// on:
///
/// @code
/// auto stick = host.get<usb::storage>().drive();
/// if (hal::wait(stick.init(), 10 * s)) {
///   fatfs::volume files{stick, fatfs::no_clock{}, 10 * s};
///   files.mount();
/// }
/// @endcode
///
/// The operations wait when they are started, for as long as 5 s when the
/// device is busy: think of the watchdog. A shorter timeout around them does
/// not end them, but reports a finished one as late. Close the files before the
/// stick is pulled out.
///
/// shortcut: the first unit only (of a card reader), 512-byte blocks and 2 TB
/// at most, and no command to empty the device's write cache: hard disks have
/// one, sticks do not.
#include <usb/host.hpp>

#include <hal/block.hpp>
#include <hal/sender.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::usb {
/// @addtogroup storage
/// @{

/// The class, for usb::host.
/// @tparam Port the host's port.
template <typename Port>
class storage {
public:
  /// The hal::block_device; copies are the same drive. Its operations fail with
  /// Error::absent when it is gone or its medium was changed: init() again.
  class drive_type {
  public:
    /// Waits until the drive is ready and asks for its size.
    [[nodiscard]] auto init() const -> async::sender auto {
      return hal::result_of([s = owner] {
        return s->identify();
      });
    }

    /// 0 before init().
    [[nodiscard]] auto block_count() const -> std::uint32_t {
      return owner->blocks;
    }

    /// Reads whole blocks from lba on.
    [[nodiscard]] auto read(std::uint32_t lba, std::span<std::byte> to) const
      -> async::sender auto {
      return hal::result_of([s = owner, lba, to] {
        return s->move(true, lba, to);
      });
    }

    /// Writes whole blocks from lba on.
    [[nodiscard]] auto write(std::uint32_t              lba,
                             std::span<std::byte const> from) const
      -> async::sender auto {
      return hal::result_of([s = owner, lba, from] {
        // The controller has one span type for both ways; it only reads this.
        return s->move(false, lba,
                       {const_cast<std::byte *>(from.data()), from.size()});
      });
    }

  private:
    friend storage;

    explicit drive_type(storage *s) : owner{s} {}

    storage *owner;
  };

  /// Whether there is one; it may still be starting.
  [[nodiscard]] auto present() const -> bool {
    return port != nullptr;
  }

  /// The drive, there or not. Valid as long as the host.
  auto drive() -> drive_type {
    return drive_type{this};
  }

  /// @cond INTERNAL
  auto start(Port &p, host_interface const &i) -> bool {
    // Mass storage, transparent SCSI, bulk-only
    if (present() or i.class_id != 8 or i.subclass != 6 or i.protocol != 0x50) {
      return false;
    }
    auto const from = i.find(hal::usb_ep_type::bulk, true);
    auto const to   = i.find(hal::usb_ep_type::bulk, false);
    if (not from or not to or from->size > 64 or to->size > 64) {
      return false;
    }
    in     = *from;
    out    = *to;
    number = i.number;
    p.open(in);
    p.open(out);
    port = &p;
    return true;
  }

  void stop() {
    port   = nullptr;
    blocks = 0;
  }

  void service() {}

  /// @endcond

private:
  using clock                 = typename Port::clock;
  using bytes                 = std::span<std::uint8_t>;
  static constexpr auto ms    = mp_units::si::milli<mp_units::si::second>;
  static constexpr auto phase = 5000 * ms; ///< One of a command's three.

  /// What a command did: the device's own "failed" is not a transport error.
  enum class outcome : std::uint8_t { good, failed };

  /// INQUIRY, TEST UNIT READY until it is, READ CAPACITY.
  auto identify() -> hal::result<> {
    blocks = 0;
    std::array<std::uint8_t, 36> about{};
    if (auto const r = ask({0x12, 0, 0, 0, about.size()}, 6, about); not r) {
      return r;
    }
    if ((about[0] & 0x1FU) != 0) { // not a disk: a CD drive...
      return std::unexpected(hal::Error::denied);
    }
    auto const begun = clock{}.now();
    while (true) {
      auto const r = command({0x00}, 6, true, {});
      if (not r) {
        return std::unexpected(r.error());
      }
      if (*r == outcome::good) {
        break;
      }
      auto const e = sense();
      // Starting, or a new medium to tell about; not an empty card reader.
      if ((e.key != 2 and e.key != 6) or e.code == 0x3A) {
        return std::unexpected(e.error());
      }
      if (clock{}.now() - begun >= phase) {
        return std::unexpected(hal::Error::timeout);
      }
      pause(50 * ms);
    }
    std::array<std::uint8_t, 8> size{};
    if (auto const r = ask({0x25}, 10, size); not r) {
      return r;
    }
    auto const last = big(size, 0);
    if (big(size, 4) != hal::block_size or last == 0xFFFF'FFFFU) {
      return std::unexpected(hal::Error::denied);
    }
    blocks = last + 1;
    return {};
  }

  /// READ(10) or WRITE(10), at most 64 KB each.
  auto move(bool reading, std::uint32_t lba, std::span<std::byte> data)
    -> hal::result<> {
    if (blocks == 0) {
      return std::unexpected(hal::Error::absent);
    }
    std::size_t left = data.size() / hal::block_size;
    if (data.size() % hal::block_size != 0 or lba > blocks or
        left > blocks - lba) {
      return std::unexpected(hal::Error::denied);
    }
    auto *at = reinterpret_cast<std::uint8_t *>(data.data());
    while (left != 0) {
      auto const n    = std::min<std::size_t>(left, 128);
      auto const byte = [](std::size_t v, unsigned shift) {
        return static_cast<std::uint8_t>(v >> shift);
      };
      bytes const part{at, n * hal::block_size};
      auto const  r = command({static_cast<std::uint8_t>(reading ? 0x28 : 0x2A),
                               0, byte(lba, 24), byte(lba, 16), byte(lba, 8),
                               byte(lba, 0), 0, byte(n, 8), byte(n, 0)},
                              10, reading, part);
      if (not r) {
        return std::unexpected(r.error());
      }
      if (*r == outcome::failed) {
        auto const e = sense();
        if (e.error() == hal::Error::absent) {
          blocks = 0; // perhaps another medium: nothing until init()
        }
        return std::unexpected(e.error());
      }
      at   += part.size();
      lba  += static_cast<std::uint32_t>(n);
      left -= n;
    }
    return {};
  }

  struct trouble {
    std::uint8_t key  = 0; ///< Sense key.
    std::uint8_t code = 0; ///< Additional sense code.

    [[nodiscard]] auto error() const -> hal::Error {
      switch (key) {
      case 2: // not ready
      case 6: // unit attention: reset, or another medium
        return hal::Error::absent;
      case 3: // medium error
        return hal::Error::crc;
      case 5: // illegal request
      case 7: // write-protected
        return hal::Error::denied;
      default:
        return hal::Error::bus;
      }
    }
  };

  /// REQUEST SENSE: why the last command failed.
  auto sense() -> trouble {
    std::array<std::uint8_t, 18> s{};
    if (not ask({0x03, 0, 0, 0, s.size()}, 6, s)) {
      return {};
    }
    return {static_cast<std::uint8_t>(s[2] & 0xFU), s[12]};
  }

  /// A command that reads parameters: fewer bytes than asked for are fine.
  auto ask(std::array<std::uint8_t, 16> const &block,
           std::uint8_t                        length,
           bytes                               to) -> hal::result<> {
    auto const r = command(block, length, true, to, true);
    if (not r) {
      return std::unexpected(r.error());
    }
    return *r == outcome::good
             ? hal::result<>{}
             : hal::result<>{std::unexpected(hal::Error::bus)};
  }

  /// Bulk-only transport: the command, its data, the status.
  auto command(std::array<std::uint8_t, 16> const &block,
               std::uint8_t                        length,
               bool                                reading,
               bytes                               data,
               bool may_be_short = false) -> hal::result<outcome> {
    if (not present()) {
      return std::unexpected(hal::Error::absent);
    }
    std::array<std::uint8_t, 31> wrapper{'U', 'S', 'B', 'C'};
    ++tag;
    little(wrapper, 4, tag);
    little(wrapper, 8, static_cast<std::uint32_t>(data.size()));
    wrapper[12] = reading ? 0x80 : 0;
    wrapper[14] = length;
    std::ranges::copy(block, wrapper.begin() + 15);
    if (auto const r = port->transfer(out, wrapper, phase); not r) {
      return recover(r.error());
    } else if (*r != wrapper.size()) {
      return recover(hal::Error::timeout);
    }

    std::size_t moved = 0;
    if (not data.empty()) {
      auto const &e = reading ? in : out;
      if (auto const r = port->transfer(e, data, phase)) {
        moved = *r;
      } else if (r.error() != hal::Error::denied or not port->clear_halt(e)) {
        return recover(r.error()); // a stall only ends the data
      }
    }

    // Room for more than the 13 bytes: they end with a short packet, whatever
    // the packet size.
    std::array<std::uint8_t, 64> packet{};
    auto                         status = port->transfer(in, packet, phase);
    if (not status and status.error() == hal::Error::denied and
        port->clear_halt(in)) {
      status = port->transfer(in, packet, phase);
    }
    if (not status) {
      return recover(status.error());
    }
    constexpr std::array<std::uint8_t, 4> mark{'U', 'S', 'B', 'S'};
    if (*status != 13 or
        not std::ranges::equal(std::span{packet}.first(4), mark) or
        little(packet, 4) != tag or packet[12] > 1) {
      return recover(hal::Error::bus);
    }
    if (packet[12] == 1) {
      return outcome::failed;
    }
    // Residue: what the device did not take. Not trusted when reading, as
    // some count wrong there and moved tells.
    if (not may_be_short and
        (moved != data.size() or (not reading and little(packet, 8) != 0))) {
      return std::unexpected(hal::Error::bus);
    }
    return outcome::good;
  }

  /// Reset recovery, so that the next command starts from the beginning.
  /// @return the error, as a caller of the drive knows it.
  auto recover(hal::Error e) -> hal::result<outcome> {
    if (not port->lost()) {
      static_cast<void>(port->control({0x21, 0xFF, 0, number, 0}));
      static_cast<void>(port->clear_halt(in));
      static_cast<void>(port->clear_halt(out));
    }
    return std::unexpected(e == hal::Error::nack     ? hal::Error::timeout
                           : e == hal::Error::denied ? hal::Error::bus
                                                     : e);
  }

  static void pause(hal::milliseconds t) {
    auto const start = clock{}.now();
    while (clock{}.now() - start < t) {}
  }

  static void little(auto &b, std::size_t i, std::uint32_t v) {
    for (unsigned k = 0; k < 4; ++k) {
      b[i + k] = static_cast<std::uint8_t>(v >> (8 * k));
    }
  }

  static auto little(auto const &b, std::size_t i) -> std::uint32_t {
    return b[i] | b[i + 1] << 8U | b[i + 2] << 16U |
           static_cast<std::uint32_t>(b[i + 3]) << 24U;
  }

  static auto big(auto const &b, std::size_t i) -> std::uint32_t {
    return static_cast<std::uint32_t>(b[i]) << 24U | b[i + 1] << 16U |
           b[i + 2] << 8U | b[i + 3];
  }

  Port         *port = nullptr;
  host_endpoint in{}, out{};
  std::uint8_t  number = 0;
  std::uint32_t tag    = 0;
  std::uint32_t blocks = 0;
};

/// @}
} // namespace erworks::usb
