#pragma once

/// @defgroup cdc USB CDC serial
/// USB CDC ACM (a virtual COM port): a Communication interface with its
/// notification endpoint 0x82, and a Data interface with bulk endpoints 0x01
/// (OUT) and 0x81 (IN). /dev/ttyACMx on Linux, /dev/cu.usbmodem on macOS.
///
/// `usb::cdc` is the class for usb::device (at high speed
/// `usb::basic_cdc<usb::bulk_size<Ctrl>>`); `usb::cdc_serial` wraps a whole
/// device as a blocking hal::usb_serial (polling the stack while it waits),
/// so fwupdate::cdc_link runs on it:
///
/// @code
/// usb::cdc_serial<hal::usb<mcu::usb>, hal::clock> port;
/// port.init({.product = "synth"});
/// std::array<std::uint8_t, 64> b{};
/// if (auto n = port.read(b, 100 * ms)) {
///   port.write(std::span{b}.first(*n), 100 * ms);
/// }
/// @endcode
///
/// Line coding (baud, format) is stored and reported back but means nothing
/// here. connected() follows DTR: a terminal has the port open.
///
/// shortcut: the device descriptor says "class per interface" with no IAD;
/// Linux and macOS bind cdc_acm to that, Windows may want an IAD (device
/// class 0xEF) before usbser loads; add it when a Windows host is at hand.
#include <usb/device.hpp>
#include <usb/midi.hpp> // detail::ring

#include <hal/time.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::usb {
/// @addtogroup cdc
/// @{

/// The class, for usb::device.
/// @tparam Max its largest bulk packet: bulk_size<Ctrl>.
template <std::uint16_t Max>
class basic_cdc {
public:
  static constexpr std::uint8_t ep_out = 0x01; ///< Bulk OUT, host to device.
  static constexpr std::uint8_t ep_in  = 0x81; ///< Bulk IN, device to host.
  static constexpr std::uint8_t ep_notify =
    0x82; ///< Interrupt IN, serial state (unused).
  static constexpr std::uint16_t ep_size = Max; ///< Largest bulk packet.

  // CDC 1.2 and PSTN 1.2.
  static constexpr std::array<std::uint8_t, 67> config_descriptor{
    9,
    2,
    67,
    0,
    2,
    1,
    0,
    0x80,
    50, // configuration: 2 interfaces, 100 mA
    9,
    4,
    0,
    0,
    1,
    0x02,
    0x02,
    0x01,
    0, // Communication, ACM, AT commands (V.250)
    5,
    0x24,
    0x00,
    0x20,
    0x01, // header, CDC 1.20
    5,
    0x24,
    0x01,
    0x00,
    1, // call management: none, data on interface 1
    4,
    0x24,
    0x02,
    0x02, // ACM: line coding and control line state
    5,
    0x24,
    0x06,
    0,
    1, // union: interface 0 controls 1
    7,
    5,
    ep_notify,
    3,
    8,
    0,
    16, // interrupt IN, 8 bytes, 16
        // ms
    9,
    4,
    1,
    0,
    2,
    0x0A,
    0,
    0,
    0, // Data
    7,
    5,
    ep_out,
    2,
    64,
    0,
    0, // bulk OUT
    7,
    5,
    ep_in,
    2,
    64,
    0,
    0, // bulk IN
  };

  /// Queues what fits of b for the host.
  /// @return the bytes taken.
  auto send(std::span<std::uint8_t const> b) -> std::size_t {
    std::size_t n = 0;
    while (n < b.size() and tx.push(b[n])) {
      ++n;
    }
    return n;
  }

  /// Takes up to b.size() received bytes.
  /// @return how many.
  auto receive(std::span<std::uint8_t> b) -> std::size_t {
    std::size_t n = 0;
    while (n < b.size() and rx.pop(b[n])) {
      ++n;
    }
    return n;
  }

  /// Configured and DTR set: a terminal has the port open.
  [[nodiscard]] auto connected() const -> bool {
    return on and dtr;
  }

  /// Nothing waiting to go out, and the last packet sent.
  [[nodiscard]] auto flushed() const -> bool {
    return tx.size() == 0 and not busy;
  }

  /// SET_LINE_CODING's 7 bytes: baud (LE u32), stop bits, parity, data bits.
  [[nodiscard]] auto line_coding() const
    -> std::array<std::uint8_t, 7> const & {
    return coding;
  }

  /// @name for usb::device
  /// @{
  void reset() {
    on = busy = pending_out = dtr = false;
    rx.clear();
    tx.clear();
  }

  void configure(hal::usb_controller auto &ctrl) {
    ctrl.open(ep_notify, hal::usb_ep_type::interrupt, 8);
    size = bulk_size_now(ctrl);
    ctrl.open(ep_out, hal::usb_ep_type::bulk, size);
    ctrl.open(ep_in, hal::usb_ep_type::bulk, size);
    on = true;
  }

  auto class_request(setup_packet const &s, std::span<std::uint8_t const> &d)
    -> bool {
    switch (s.request) {
    case 0x20: // SET_LINE_CODING
      if (s.type == 0x21 and d.size() == coding.size()) {
        std::ranges::copy(d, coding.begin());
        return true;
      }
      return false;
    case 0x21: // GET_LINE_CODING
      d = coding;
      return s.type == 0xA1;
    case 0x22: // SET_CONTROL_LINE_STATE
      dtr = (s.value & 1U) != 0;
      return s.type == 0x21;
    case 0x23: // SEND_BREAK
      return s.type == 0x21;
    default:
      return false;
    }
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
  /// Reads the OUT packet once rx has room for a whole one; till then the
  /// endpoint NAKs, which is the flow control.
  void take(hal::usb_controller auto &ctrl) {
    if (not pending_out or rx.room() < ep_size) {
      return;
    }
    pending_out = false;
    std::array<std::uint8_t, ep_size> b{};
    auto const                        n = ctrl.read(ep_out, b);
    for (std::size_t i = 0; i < n; ++i) {
      rx.push(b[i]);
    }
  }

  /// Sends what's queued when the IN endpoint is free. At most a byte less than
  /// a whole packet: always short, so the host's read ends without a
  /// zero-length packet.
  void flush(hal::usb_controller auto &ctrl) {
    if (busy or tx.size() == 0) {
      return;
    }
    std::array<std::uint8_t, ep_size - 1> b{};
    std::size_t                           n = 0;
    while (n < size - 1U and tx.pop(b[n])) {
      ++n;
    }
    busy = ctrl.write(ep_in, std::span{b}.first(n));
    // shortcut: write() only fails when busy, which we track; if it ever
    // does, those bytes are dropped.
  }

  detail::ring<std::uint8_t, 4UZ * Max> rx{};
  detail::ring<std::uint8_t, 4UZ * Max> tx{};
  std::uint16_t                         size = 64; ///< Bulk packets now.
  std::array<std::uint8_t, 7>           coding{0x00, 0xC2, 0x01, 0x00,
                                               0,    0,    8}; // 115200 8N1
  bool on = false, busy = false, pending_out = false, dtr = false;
};

/// On a full-speed controller.
using cdc = basic_cdc<64>;

/// A whole CDC device as a blocking hal::usb_serial: read() and write() run
/// the stack (device::task()) until done or the timeout. Call task() from the
/// main loop otherwise, so enumeration and DTR keep up.
/// @tparam Ctrl the controller.
/// @tparam Clock the clock the timeouts run on.
template <hal::usb_controller Ctrl, hal::monotonic_clock Clock>
class cdc_serial {
  using fn = basic_cdc<bulk_size<Ctrl>>;

public:
  /// Controller up with these descriptors; enumeration happens in task().
  void init(hal::usb_config const &cfg) {
    dev = device<Ctrl, fn>{cfg};
    dev.init();
  }

  /// Runs the stack once.
  void task() {
    dev.task();
  }

  /// Configured, and a terminal has the port open (DTR).
  auto connected() -> bool {
    dev.task();
    return dev.function().connected();
  }

  /// Sends all of tx, then waits for the last packet to go.
  /// @return nothing, or Error::timeout.
  auto write(std::span<std::uint8_t const> tx, hal::milliseconds t)
    -> hal::result<> {
    auto const expired = Clock{}.deadline(t);
    while (true) {
      tx = tx.subspan(dev.function().send(tx));
      dev.task();
      if (tx.empty() and dev.function().flushed()) {
        return {};
      }
      if (expired()) {
        return std::unexpected(hal::Error::timeout);
      }
    }
  }

  /// What has arrived, up to rx.size(), once anything has.
  /// @return the byte count; Error::timeout for none in time.
  auto read(std::span<std::uint8_t> rx, hal::milliseconds t)
    -> hal::result<std::size_t> {
    auto const expired = Clock{}.deadline(t);
    while (true) {
      dev.task();
      if (auto const n = dev.function().receive(rx); n > 0) {
        return n;
      }
      if (expired()) {
        return std::unexpected(hal::Error::timeout);
      }
    }
  }

  /// The device, for tests and the controller's IRQ.
  auto device_ref() -> device<Ctrl, fn> & {
    return dev;
  }

private:
  device<Ctrl, fn> dev{};
};

/// @}
} // namespace erworks::usb
