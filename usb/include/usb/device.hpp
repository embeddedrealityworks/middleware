#pragma once

/// @defgroup device USB device core
/// USB device core (USB 2.0 chapter 9) on a hal::usb_controller: enumeration
/// on EP0, then the class (e.g. usb::midi) gets its endpoints' events.
///
/// @code
/// usb::device<hal::usb<mcu::usb_fs>, usb::midi<>> dev{{.product = "synth"}};
/// dev.init();
/// for (;;) {
///   dev.task();                                  // events, then class work
///   if (midi::ump m; dev.function().receive(m)) { dev.function().send(m); }
/// }
/// @endcode
///
/// A class has: `static constexpr std::array<uint8_t, N> config_descriptor`
/// (the whole configuration, interfaces and endpoints), `configure(ctrl)` to
/// open its endpoints, `reset()`, `on_out(ctrl, ep)`, `on_in(ctrl, ep)` and
/// `service(ctrl)` (called on every task()).
///
/// A class that takes class requests (CDC) also has
/// `class_request(setup, data) -> bool`: false stalls. data is the data
/// stage: for a host-to-device request what came (one EP0 packet at most),
/// for device-to-host the class points it at its reply.
///
/// On a hal::usb_high_speed controller the class's bulk endpoints get 512 bytes
/// at high speed: the core rewrites config_descriptor for the speed, and
/// answers for the other one. The class needs buffers for that, an `ep_size` of
/// 512:
///
/// @code
/// using ctrl = hal::usb<mcu::otg_hs_global>;
/// usb::device<ctrl, usb::midi<1, usb::bulk_size<ctrl>>> dev{};
/// @endcode
///
/// shortcut: no high-speed test modes (USB certification needs them), no
/// SET_FEATURE(remote wakeup), and halt is acked but not
/// tracked (GET_STATUS says 0); class OUT data stages up to one packet.
#include <hal/usb.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

namespace erworks::usb {
/// @addtogroup device
/// @{

/// The 8-byte SETUP packet.
struct setup_packet {
  std::uint8_t  type;    ///< bmRequestType.
  std::uint8_t  request; ///< bRequest.
  std::uint16_t value;   ///< wValue.
  std::uint16_t index;   ///< wIndex.
  std::uint16_t length;  ///< wLength.

  /// From the packet's bytes (little-endian fields).
  static constexpr auto from(std::span<std::uint8_t const, 8> b)
    -> setup_packet {
    auto w = [&](std::size_t i) {
      return static_cast<std::uint16_t>(b[i] | (b[i + 1] << 8U));
    };
    return {b[0], b[1], w(2), w(4), w(6)};
  }

  /// The packet's bytes, for the bus.
  [[nodiscard]] constexpr auto bytes() const -> std::array<std::uint8_t, 8> {
    auto lo = [](std::uint16_t w) {
      return static_cast<std::uint8_t>(w);
    };
    auto hi = [](std::uint16_t w) {
      return static_cast<std::uint8_t>(w >> 8U);
    };
    return {type,      request,   lo(value),  hi(value),
            lo(index), hi(index), lo(length), hi(length)};
  }
};

/// Standard requests (USB 2.0 table 9-4).
namespace request {
  /// @addtogroup device
  /// @{
  inline constexpr std::uint8_t get_status        = 0;
  inline constexpr std::uint8_t clear_feature     = 1;
  inline constexpr std::uint8_t set_feature       = 3;
  inline constexpr std::uint8_t set_address       = 5;
  inline constexpr std::uint8_t get_descriptor    = 6;
  inline constexpr std::uint8_t get_configuration = 8;
  inline constexpr std::uint8_t set_configuration = 9;
  inline constexpr std::uint8_t get_interface     = 10;
  inline constexpr std::uint8_t set_interface     = 11;
  /// @}
} // namespace request

inline constexpr std::uint16_t ep0_size = 64; ///< EP0 max packet.

/// The largest bulk packet on this controller, for a class's buffers.
/// @tparam Ctrl the controller.
template <typename Ctrl>
inline constexpr std::uint16_t bulk_size = hal::usb_high_speed<Ctrl> ? 512 : 64;

/// The bulk packet size at the speed the bus runs at.
template <hal::usb_controller Ctrl>
auto bulk_size_now(Ctrl const &c) -> std::uint16_t {
  if constexpr (hal::usb_high_speed<Ctrl>) {
    return c.speed() == hal::usb_speed::high ? 512 : 64;
  } else {
    return 64;
  }
}

namespace detail {
  /// A full-speed configuration descriptor for the high speed: bulk endpoints
  /// of 512 bytes, interrupt intervals in 2^(n-1) 125 us instead of ms.
  template <std::size_t N>
  constexpr auto for_high_speed(std::array<std::uint8_t, N> d) {
    for (std::size_t i = 0; i < N; i += d[i]) {
      if (d[i + 1] != 5) {
        continue;
      }
      if ((d[i + 3] & 3U) == 2) {
        d[i + 4] = 0;
        d[i + 5] = 2;
      } else if ((d[i + 3] & 3U) == 3) {
        d[i + 6] = static_cast<std::uint8_t>(std::bit_width(d[i + 6]) + 3);
      }
    }
    return d;
  }

  /// The same as an OTHER_SPEED_CONFIGURATION descriptor.
  template <std::size_t N>
  constexpr auto as_other_speed(std::array<std::uint8_t, N> d) {
    d[1] = 7;
    return d;
  }
} // namespace detail

/// A device: one configuration, run by the class Fn.
/// @tparam Ctrl the controller.
/// @tparam Fn the class.
template <hal::usb_controller Ctrl, typename Fn>
class device {
  static constexpr bool high_speed = hal::usb_high_speed<Ctrl>;
  static_assert(
    [] {
      if constexpr (high_speed) {
        return Fn::ep_size >= bulk_size<Ctrl>;
      } else {
        return true;
      }
    }(),
    "usb: a high-speed controller needs the class with bulk_size<Ctrl> "
    "buffers");

public:
  /// @param cfg vid, pid and strings.
  /// @param c the controller.
  constexpr explicit device(hal::usb_config cfg = {}, Ctrl c = Ctrl{}) :
    cfg{cfg}, ctrl{c} {}

  /// Controller up and connected; enumeration happens in task().
  void init() {
    ctrl.init();
    ctrl.connect(true);
  }

  /// Handles every pending event, then lets the class work.
  void task() {
    for (auto e = ctrl.poll(); e.kind != hal::usb_event::none;
         e      = ctrl.poll()) {
      handle(e);
    }
    if (config != 0) {
      fn.service(ctrl);
    }
  }

  /// The class, to send and receive.
  auto function() -> Fn & {
    return fn;
  }

  /// The controller.
  auto controller() -> Ctrl & {
    return ctrl;
  }

  /// SET_CONFIGURATION(1) seen and not reset since.
  [[nodiscard]] auto configured() const -> bool {
    return config != 0;
  }

private:
  void handle(hal::usb_event e) {
    switch (e.kind) {
    case hal::usb_event::reset:
      ctrl.set_address(0);
      ctrl.open(0, hal::usb_ep_type::control, ep0_size);
      config  = 0;
      address = 0;
      tx      = {};
      out_setup.reset();
      fn.reset();
      break;
    case hal::usb_event::setup:
      on_setup();
      break;
    case hal::usb_event::in:
      if (e.ep == 0x80) {
        on_ep0_in();
      } else {
        fn.on_in(ctrl, e.ep);
      }
      break;
    case hal::usb_event::out:
      if (e.ep == 0) {
        std::array<std::uint8_t, ep0_size> b{};
        auto const                         n =
          ctrl.read(0, b); // else the status stage of an IN transfer
        if (auto const s = std::exchange(out_setup, std::nullopt)) {
          on_class_out(*s, std::span{b}.first(n));
        }
      } else {
        fn.on_out(ctrl, e.ep);
      }
      break;
    default:
      break;
    }
  }

  void on_setup() {
    std::array<std::uint8_t, 8> b{};
    if (ctrl.read(0, b) != 8) {
      ctrl.stall(0, true);
      return;
    }
    auto const s = setup_packet::from(b);
    tx           = {};
    if ((s.type & 0x60U) != 0) { // class or vendor
      on_class_setup(s);
      return;
    }
    switch (s.request) {
    case request::get_descriptor:
      if (s.type == 0x80 and descriptor(s.value)) {
        return reply(s.length);
      }
      break;
    case request::set_address:
      if (s.type == 0x00 and s.value < 128) {
        address = static_cast<std::uint8_t>(s.value);
        return status();
      }
      break;
    case request::set_configuration:
      if (s.type == 0x00 and s.value <= 1) {
        config = static_cast<std::uint8_t>(s.value);
        fn.reset();
        if (config != 0) {
          fn.configure(ctrl);
        }
        return status();
      }
      break;
    case request::get_configuration:
      if (s.type == 0x80) {
        scratch[0] = config;
        tx         = std::span{scratch}.first(1);
        return reply(s.length);
      }
      break;
    case request::get_status:
      if ((s.type & 0x80U) != 0) {
        scratch[0] = scratch[1] = 0; // bus powered, no wakeup, no halt
        tx                      = std::span{scratch}.first(2);
        return reply(s.length);
      }
      break;
    case request::get_interface:
      if (s.type == 0x81 and config != 0) {
        scratch[0] = 0;
        tx         = std::span{scratch}.first(1);
        return reply(s.length);
      }
      break;
    case request::set_interface:
      if (s.type == 0x01 and config != 0 and s.value == 0) {
        return status();
      }
      break;
    case request::clear_feature:
      if (s.type == 0x02 and s.value == 0) { // ENDPOINT_HALT
        return status();
      }
      break;
    default:
      break;
    }
    ctrl.stall(0, true);
  }

  static constexpr bool has_class_requests =
    requires(Fn &f, setup_packet const &p, std::span<std::uint8_t const> &d) {
      { f.class_request(p, d) } -> std::same_as<bool>;
    };

  /// A class request: no data or IN now; an OUT data stage waits for EP0 OUT.
  void on_class_setup(setup_packet const &s) {
    if constexpr (has_class_requests) {
      if ((s.type & 0x60U) == 0x20U) {
        if ((s.type & 0x80U) == 0 and s.length > 0) {
          if (s.length <= ep0_size) {
            out_setup = s;
            return;
          }
        } else if (std::span<std::uint8_t const> d{}; fn.class_request(s, d)) {
          if ((s.type & 0x80U) != 0) {
            tx = d;
            return reply(s.length);
          }
          return status();
        }
      }
    }
    ctrl.stall(0, true);
  }

  void on_class_out(setup_packet const &s, std::span<std::uint8_t const> d) {
    if constexpr (has_class_requests) {
      if (d.size() == s.length and fn.class_request(s, d)) {
        return status();
      }
    }
    ctrl.stall(0, true);
  }

  /// Points tx at the descriptor wValue names; false if there's none.
  auto descriptor(std::uint16_t value) -> bool {
    auto const type  = static_cast<std::uint8_t>(value >> 8U);
    auto const index = static_cast<std::uint8_t>(value);
    if (type == 1 and index == 0) {
      scratch = {};
      std::array<std::uint8_t, 18> d{18,
                                     1,
                                     0x00,
                                     0x02, // USB 2.0
                                     0,
                                     0,
                                     0, // class per interface
                                     ep0_size,
                                     static_cast<std::uint8_t>(cfg.vid),
                                     static_cast<std::uint8_t>(cfg.vid >> 8U),
                                     static_cast<std::uint8_t>(cfg.pid),
                                     static_cast<std::uint8_t>(cfg.pid >> 8U),
                                     0x00,
                                     0x01, // device 1.00
                                     1,
                                     2,
                                     0, // manufacturer, product, no serial
                                     1};
      std::ranges::copy(d, scratch.begin());
      tx = std::span{scratch}.first(d.size());
      return true;
    }
    if (type == 2 and index == 0) {
      tx = Fn::config_descriptor;
      if constexpr (high_speed) {
        if (ctrl.speed() == hal::usb_speed::high) {
          tx = high_config;
        }
      }
      return true;
    }
    if constexpr (high_speed) {
      if (type == 6) { // device qualifier: the device at the other speed
        scratch = {10, 6, 0x00, 0x02, 0, 0, 0, ep0_size, 1, 0};
        tx      = std::span{scratch}.first(10);
        return true;
      }
      if (type == 7 and index == 0) {
        tx = ctrl.speed() == hal::usb_speed::high
               ? std::span<std::uint8_t const>{other_full}
               : std::span<std::uint8_t const>{other_high};
        return true;
      }
    }
    if (type == 3 and index <= 2) {
      if (index == 0) {
        scratch = {4, 3, 0x09, 0x04}; // US English
        tx      = std::span{scratch}.first(4);
        return true;
      }
      auto const str = index == 1 ? cfg.manufacturer : cfg.product;
      // shortcut: ASCII only, cut at 126 characters (the descriptor's limit).
      auto const n =
        std::min<std::size_t>(str.size(), (scratch.size() - 2) / 2);
      scratch[0] = static_cast<std::uint8_t>(2 + 2 * n);
      scratch[1] = 3;
      for (std::size_t i = 0; i < n; ++i) {
        scratch[2 + 2 * i] = static_cast<std::uint8_t>(str[i]);
        scratch[3 + 2 * i] = 0;
      }
      tx = std::span{scratch}.first(2 + 2 * n);
      return true;
    }
    return false; // full speed only: also the device qualifier
  }

  /// Data stage of tx, at most the host's wLength.
  void reply(std::uint16_t length) {
    tx  = tx.first(std::min<std::size_t>(tx.size(), length));
    zlp = tx.size() < length and tx.size() % ep0_size == 0;
    send_chunk();
  }

  void send_chunk() {
    auto const n = std::min<std::size_t>(tx.size(), ep0_size);
    ctrl.write(0x80, tx.first(n));
    tx = tx.subspan(n);
  }

  /// Zero-length IN: the status stage of a no-data request.
  void status() {
    in_status = true;
    ctrl.write(0x80, {});
  }

  void on_ep0_in() {
    if (in_status) {
      in_status = false;
      if (address != 0) {
        ctrl.set_address(
          address); // only now: the status went out from address 0
        address = 0;
      }
      return;
    }
    if (not tx.empty()) {
      send_chunk();
    } else if (zlp) {
      zlp = false;
      ctrl.write(0x80, {});
    }
  }

  // Used, and so in the image, at high speed only.
  static constexpr auto high_config =
    detail::for_high_speed(Fn::config_descriptor);
  static constexpr auto other_high = detail::as_other_speed(high_config);
  static constexpr auto other_full =
    detail::as_other_speed(Fn::config_descriptor);

  hal::usb_config                       cfg;
  [[no_unique_address]] Ctrl            ctrl;
  Fn                                    fn{};
  std::span<std::uint8_t const>         tx{};
  std::array<std::uint8_t, 2 + 2 * 126> scratch{};
  std::uint8_t                          config  = 0;
  std::uint8_t                          address = 0;
  std::optional<setup_packet>
       out_setup{}; ///< A class OUT request awaiting its data.
  bool zlp       = false;
  bool in_status = false;
};

/// @}
} // namespace erworks::usb
