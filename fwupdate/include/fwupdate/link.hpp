#pragma once

/// @defgroup link Firmware update links
/// fwupdate::byte_link over byte transports: a blocking UART, a USB
/// CDC port (usb_serial) and a CAN controller (can_bus).
///
/// @code
/// fwupdate::serial_link link{vcp};
/// fwupdate::can_link<mcu_can> link{{}, 0x7F0, 0x7F1}; // host sends on 0x7F0
/// @endcode
#include <fwupdate/fwupdate.hpp>

#include <hal/can.hpp>
#include <hal/usb.hpp>
#include <hal/wait.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::fwupdate {
/// @addtogroup link
/// @{

namespace detail {
  inline auto as_u8(std::span<std::byte> b) -> std::span<std::uint8_t> {
    return {reinterpret_cast<std::uint8_t *>(b.data()), b.size()};
  }

  inline auto as_u8(std::span<std::byte const> b)
    -> std::span<std::uint8_t const> {
    return {reinterpret_cast<std::uint8_t const *>(b.data()), b.size()};
  }
} // namespace detail

/// A UART: any port with blocking write(bytes, timeout) and read(bytes,
/// timeout). A hal::serial port has neither: it needs an adapter.
/// @tparam Port the port type.
template <typename Port>
struct serial_link {
  Port port{}; ///< The UART.

  /// Sends bytes; done when the last stop bit has left.
  auto send(std::span<std::byte const> b, hal::milliseconds t) -> result<> {
    return port.write(detail::as_u8(b), t);
  }

  /// Fills b; t for the whole read.
  auto read(std::span<std::byte> b, hal::milliseconds t) -> result<> {
    return port.read(detail::as_u8(b), t);
  }
};

/// A USB CDC port.
/// @tparam Cdc the port type.
template <hal::usb_serial Cdc>
struct cdc_link {
  Cdc cdc{}; ///< The port.

  /// Sends bytes.
  auto send(std::span<std::byte const> b, hal::milliseconds t) -> result<> {
    return cdc.write(detail::as_u8(b), t);
  }

  /// Fills b; t for each USB packet.
  auto read(std::span<std::byte> b, hal::milliseconds t) -> result<> {
    while (not b.empty()) {
      auto const n = cdc.read(detail::as_u8(b), t);
      if (not n) {
        return std::unexpected(n.error());
      }
      b = b.subspan(*n);
    }
    return {};
  }
};

/// A byte stream in CAN frames: the host sends on rx_id, the device answers
/// on tx_id, up to 8 bytes a frame, standard or extended as `extended`.
/// Other frames are dropped.
/// @tparam Bus the controller type.
template <hal::can_bus Bus>
struct can_link {
  Bus            bus{};            ///< The controller.
  std::uint32_t  rx_id    = 0;     ///< Host to device.
  std::uint32_t  tx_id    = 0;     ///< Device to host.
  bool           extended = false; ///< 29-bit ids.
  hal::can_frame held{};           ///< The frame being read.
  std::uint8_t   used = 0;         ///< Bytes of held already read.

  /// Sends bytes, 8 a frame.
  auto send(std::span<std::byte const> b, hal::milliseconds t) -> result<> {
    while (not b.empty()) {
      hal::can_frame f{
        .id       = tx_id,
        .extended = extended,
        .dlc = static_cast<std::uint8_t>(std::min<std::size_t>(8, b.size()))};
      std::ranges::copy(detail::as_u8(b.first(f.dlc)), f.data.begin());
      if (auto r = hal::wait(bus.send(f), t); not r) {
        return r;
      }
      b = b.subspan(f.dlc);
    }
    return {};
  }

  /// Fills b; t for each frame.
  auto read(std::span<std::byte> b, hal::milliseconds t) -> result<> {
    while (not b.empty()) {
      if (used == held.dlc) {
        auto const f = hal::wait(bus.receive(), t);
        if (not f) {
          return std::unexpected(f.error());
        }
        if (f->id != rx_id or f->extended != extended or f->remote) {
          continue;
        }
        held = *f;
        used = 0;
      }
      auto const n = std::min<std::size_t>(held.dlc - used, b.size());
      std::ranges::copy_n(held.data.begin() + used,
                          static_cast<std::ptrdiff_t>(n),
                          detail::as_u8(b).begin());
      used = static_cast<std::uint8_t>(used + n);
      b    = b.subspan(n);
    }
    return {};
  }
};

/// @}
} // namespace erworks::fwupdate
