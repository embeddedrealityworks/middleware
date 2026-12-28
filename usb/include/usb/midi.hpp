#pragma once

/// @defgroup midi USB MIDI class
/// USB-MIDI 1.0 device class (USB Device Class Definition for MIDI Devices
/// 1.0): an Audio Control interface and a MIDI Streaming interface with
/// Cables ports each way, on bulk endpoints 0x01 (OUT) and 0x81 (IN). Class
/// compliant: no driver on Linux, macOS or Windows. Messages in and out are
/// UMP (group = cable), through midi::usb_reader and midi::usb_writer.
///
/// shortcut: MIDI 1.0 only; USB-MIDI 2.0 is an alternate setting 1 of the
/// MIDI Streaming interface carrying UMP as is, add it with group terminal
/// blocks when a host to test with is at hand.
#include <midi/ump.hpp>
#include <midi/usb_packet.hpp>

#include <hal/usb.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::usb {
/// @addtogroup midi
/// @{

namespace detail {
  /// Single-producer single-consumer ring, single-threaded (polled stack).
  template <typename T, std::size_t N>
  struct ring {
    static_assert((N & (N - 1)) == 0, "ring size: a power of two");

    constexpr auto push(T const &v) -> bool {
      if (size() == N) {
        return false;
      }
      buf[head++ % N] = v;
      return true;
    }

    constexpr auto pop(T &v) -> bool {
      if (size() == 0) {
        return false;
      }
      v = buf[tail++ % N];
      return true;
    }

    [[nodiscard]] constexpr auto size() const -> std::size_t {
      return head - tail;
    }

    [[nodiscard]] constexpr auto room() const -> std::size_t {
      return N - size();
    }

    constexpr void clear() {
      head = tail = 0;
    }

    std::array<T, N> buf{};
    std::size_t      head = 0, tail = 0;
  };

  /// The configuration descriptor, laid out as the spec's Appendix B: per
  /// cable c, jack ids 4c+1 embedded IN, 4c+2 external IN, 4c+3 embedded
  /// OUT, 4c+4 external OUT.
  template <std::size_t Cables>
  consteval auto midi_config() {
    constexpr std::size_t ms_len = 7 + 30 * Cables + 2 * (9 + 4 + Cables);
    constexpr std::size_t len    = 9 + 9 + 9 + 9 + ms_len;
    std::array<std::uint8_t, len> d{};
    std::size_t                   i = 0;
    auto put = [&](std::initializer_list<std::size_t> bytes) {
      for (auto b : bytes) {
        d[i++] = static_cast<std::uint8_t>(b);
      }
    };
    put(
      {9, 2, len & 0xFF, len >> 8, 2, 1, 0, 0x80, 50}); // 2 interfaces, 100 mA
    put({9, 4, 0, 0, 0, 1, 1, 0, 0});                   // Audio Control
    put({9, 0x24, 1, 0x00, 0x01, 9, 0, 1, 1}); // AC header: MS is interface 1
    put({9, 4, 1, 0, 2, 1, 3, 0, 0});          // MIDI Streaming, 2 endpoints
    put({7, 0x24, 1, 0x00, 0x01, ms_len & 0xFF, ms_len >> 8});
    for (std::size_t c = 0; c < Cables; ++c) {
      auto const id = 4 * c;
      put({6, 0x24, 2, 1, id + 1, 0}); // IN jack, embedded
      put({6, 0x24, 2, 2, id + 2, 0}); // IN jack, external
      put({9, 0x24, 3, 1, id + 3, 1, id + 2, 1,
           0}); // OUT jack, embedded <- ext IN
      put({9, 0x24, 3, 2, id + 4, 1, id + 1, 1,
           0}); // OUT jack, external <- emb IN
    }
    put({9, 5, 0x01, 2, 64, 0, 0, 0, 0}); // bulk OUT
    put({4 + Cables, 0x25, 1, Cables});
    for (std::size_t c = 0; c < Cables; ++c) {
      put({4 * c + 1}); // host to embedded IN jacks
    }
    put({9, 5, 0x81, 2, 64, 0, 0, 0, 0}); // bulk IN
    put({4 + Cables, 0x25, 1, Cables});
    for (std::size_t c = 0; c < Cables; ++c) {
      put({4 * c + 3}); // embedded OUT jacks to host
    }
    return d;
  }
} // namespace detail

/// The class, for usb::device.
/// @tparam Cables ports each way, 1 to 16 (UMP groups 0 to Cables-1).
/// @tparam Max its largest bulk packet: bulk_size<Ctrl>.
template <std::size_t Cables = 1, std::uint16_t Max = 64>
class midi {
  static_assert(Cables >= 1 and Cables <= 16);

public:
  static constexpr std::uint8_t  ep_out   = 0x01; ///< Bulk OUT, host to device.
  static constexpr std::uint8_t  ep_in    = 0x81; ///< Bulk IN, device to host.
  static constexpr std::uint16_t ep_size  = Max;  ///< Largest packet of both.
  static constexpr auto config_descriptor = detail::midi_config<Cables>();

  /// Queues m for the host; false when not configured, full, or m has no
  /// MIDI 1.0 form (MT 4: translate it first).
  auto send(erworks::midi::ump const &m) -> bool {
    if (not on or tx.room() < 3) { // a SysEx7 packet with 2 pending bytes: 3
      return false;
    }
    return writer.push(m, [&](erworks::midi::usb_packet const &p) {
      tx.push(p);
    });
  }

  /// The next message from the host, if any.
  auto receive(erworks::midi::ump &m) -> bool {
    return rx.pop(m);
  }

  /// @name for usb::device
  /// @{
  void reset() {
    on = busy = pending_out = false;
    rx.clear();
    tx.clear();
    reader = {};
    writer = {};
  }

  void configure(hal::usb_controller auto &ctrl) {
    size = bulk_size_now(ctrl);
    ctrl.open(ep_out, hal::usb_ep_type::bulk, size);
    ctrl.open(ep_in, hal::usb_ep_type::bulk, size);
    on = true;
  }

  void on_out(hal::usb_controller auto &ctrl, std::uint8_t) {
    pending_out = true;
    take(ctrl);
  }

  void on_in(hal::usb_controller auto &ctrl, std::uint8_t) {
    busy = false;
    flush(ctrl);
  }

  void service(hal::usb_controller auto &ctrl) {
    take(ctrl);
    flush(ctrl);
  }

  /// @}

private:
  /// Reads the OUT packet once rx has room for all it can hold; till then
  /// the endpoint NAKs.
  void take(hal::usb_controller auto &ctrl) {
    if (not pending_out or rx.room() < ep_size / 4) {
      return;
    }
    pending_out = false;
    std::array<std::uint8_t, ep_size> b{};
    auto const                        n = ctrl.read(ep_out, b);
    for (std::size_t i = 0; i + 4 <= n; i += 4) {
      if ((b[i] >> 4U) < Cables) {
        reader.push({b[i], b[i + 1], b[i + 2], b[i + 3]},
                    [&](erworks::midi::ump const &m) {
                      rx.push(m);
                    });
      }
    }
  }

  /// Sends what's queued, up to one USB packet, when the IN endpoint is free.
  void flush(hal::usb_controller auto &ctrl) {
    if (busy or tx.size() == 0) {
      return;
    }
    std::array<std::uint8_t, ep_size> b{};
    std::size_t                       n = 0;
    for (erworks::midi::usb_packet p{}; n < size and tx.pop(p); n += 4) {
      std::ranges::copy(p, b.begin() + static_cast<std::ptrdiff_t>(n));
    }
    busy = ctrl.write(ep_in, std::span{b}.first(n));
    // shortcut: write() only fails when busy, which we track; if it ever
    // does, those packets are dropped.
  }

  erworks::midi::usb_reader                    reader{};
  erworks::midi::usb_writer                    writer{};
  detail::ring<erworks::midi::ump, Max / 2>    rx{};
  detail::ring<erworks::midi::usb_packet, Max> tx{};
  std::uint16_t                                size = 64; ///< Packets now.
  bool on = false, busy = false, pending_out = false;
};

/// @}
} // namespace erworks::usb
