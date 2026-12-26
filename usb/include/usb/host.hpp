#pragma once

/// @defgroup host USB host core
/// The other end of the cable: finds the device on a hal::usb_host_controller,
/// gives it an address and a configuration, and offers its interfaces to the
/// classes, usb::keyboard and usb::storage.
///
/// @code
/// usb::host<hal::usb_host<mcu::usb>, hal::clock, usb::keyboard, usb::storage>
///   host;
/// host.init();
/// for (;;) {
///   host.task(); // plugged in or out, then the classes' work
///   if (auto const k = host.get<usb::keyboard>().next()) { ... }
/// }
/// @endcode
///
/// Its calls wait, as the controller's do: all of them from the main loop. A
/// new device holds task() for about 100 ms, a silent one for longer.
///
/// A class is a template on the port (a host_port) and has:
/// - `start(port, interface) -> bool`: the device is configured; true takes
///   the interface. The port stays valid until stop().
/// - `stop()`: the device is gone.
/// - `service()`: called on every task() while there is a device.
///
/// shortcut: one device and no hub, as the controller; its first
/// configuration, up to 256 bytes of it, alternate setting 0.
#include <usb/device.hpp> // setup_packet, request

#include <hal/time.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <tuple>

namespace erworks::usb {
/// @addtogroup host
/// @{

/// An endpoint, from its descriptor.
struct host_endpoint {
  std::uint8_t     address  = 0;  ///< 0x80 set for IN.
  hal::usb_ep_type type     = {}; ///< Transfer type.
  std::uint16_t    size     = 0;  ///< wMaxPacketSize.
  std::uint8_t     interval = 0;  ///< bInterval: ms between interrupt polls.
};

/// An interface of the device, from its descriptors.
struct host_interface {
  std::uint8_t                 number    = 0;  ///< bInterfaceNumber.
  std::uint8_t                 class_id  = 0;  ///< bInterfaceClass.
  std::uint8_t                 subclass  = 0;  ///< bInterfaceSubClass.
  std::uint8_t                 protocol  = 0;  ///< bInterfaceProtocol.
  std::uint8_t                 count     = 0;  ///< Endpoints in use.
  std::array<host_endpoint, 4> endpoints = {}; ///< Its endpoints.

  /// The first endpoint of this type and direction.
  [[nodiscard]] auto find(hal::usb_ep_type type, bool in) const
    -> std::optional<host_endpoint> {
    for (auto const &e : std::span{endpoints}.first(count)) {
      if (e.type == type and ((e.address & 0x80U) != 0) == in) {
        return e;
      }
    }
    return std::nullopt;
  }
};

/// What is plugged in.
struct host_device {
  std::uint16_t  vid;      ///< Vendor id.
  std::uint16_t  pid;      ///< Product id.
  std::uint8_t   class_id; ///< bDeviceClass; 0: see the interfaces, 9: a hub.
  hal::usb_speed speed;    ///< Its speed.
};

template <hal::usb_host_controller Ctrl,
          hal::monotonic_clock     Clock,
          template <typename> typename... Classes>
class host;

/// The device as its classes reach it.
/// @tparam Ctrl the controller.
/// @tparam Clock the clock the waits run on.
template <hal::usb_host_controller Ctrl, hal::monotonic_clock Clock>
class host_port {
public:
  /// The clock, for the classes' waits.
  using clock = Clock;

  /// How long a control transfer may take.
  static constexpr hal::milliseconds control_time =
    500 * mp_units::si::milli<mp_units::si::second>;

  /// A control transfer.
  /// @param s the request; its length is data's.
  /// @param data the data stage, if any.
  /// @return the bytes moved, or an Error (denied: the device stalled it).
  auto control(setup_packet const &s, std::span<std::uint8_t> data = {})
    -> hal::result<std::size_t> {
    return note(ctrl.control(address, s.bytes(), data, control_time));
  }

  /// Opens an endpoint.
  void open(host_endpoint const &e) {
    ctrl.open(e.address, e.size);
  }

  /// Moves data to or from an open endpoint.
  /// @param t how long to wait.
  /// @return the bytes moved, or an Error (nack: nothing yet, denied: halted).
  auto transfer(host_endpoint const    &e,
                std::span<std::uint8_t> data,
                hal::milliseconds       t) -> hal::result<std::size_t> {
    return note(ctrl.transfer(address, e.address, e.type, data, t));
  }

  /// Ends an endpoint's halt; both sides start from DATA0 again.
  auto clear_halt(host_endpoint const &e) -> hal::result<> {
    auto const r = control({0x02, request::clear_feature, 0, e.address, 0});
    if (not r) {
      return std::unexpected(r.error());
    }
    open(e);
    return {};
  }

  /// The device has stopped answering: pulled out, or swapped so fast that
  /// nobody saw it.
  [[nodiscard]] auto lost() const -> bool {
    return silent >= 3;
  }

private:
  template <hal::usb_host_controller C,
            hal::monotonic_clock     T,
            template <typename> typename... Classes>
  friend class host;

  auto note(hal::result<std::size_t> r) -> hal::result<std::size_t> {
    if (r or r.error() != hal::Error::timeout) {
      silent = 0;
    } else if (not lost()) {
      ++silent;
    }
    return r;
  }

  [[no_unique_address]] Ctrl ctrl{};
  std::uint8_t               address = 0;
  std::uint8_t               silent  = 0; ///< Timeouts in a row.
};

/// A host for one device.
/// @tparam Ctrl the controller.
/// @tparam Clock the clock the waits run on.
/// @tparam Classes usb::keyboard, usb::storage...
template <hal::usb_host_controller Ctrl,
          hal::monotonic_clock     Clock,
          template <typename> typename... Classes>
class host {
public:
  /// What the classes get.
  using port_type = host_port<Ctrl, Clock>;

  host()                       = default;
  host(host const &)           = delete; // the classes point into it
  auto operator=(host const &) = delete;
  ~host()                      = default;

  /// Controller up; the device is found in task().
  void init() {
    port.ctrl.init();
  }

  /// Sees to a device that came or went, then lets the classes work.
  void task() {
    if (not port.ctrl.connected()) {
      drop();
      state = empty;
      tries = 0;
      return;
    }
    if (state == ready and port.lost()) {
      drop();
      state = empty;
    }
    auto const now = Clock{}.now();
    switch (state) {
    case empty:
      since = now;
      state = settling;
      break;
    case settling:
      if (now - since >= 100 * ms) {
        since = now;
        why   = enumerate();
        state = why ? ready : ++tries < 3 ? empty : failed;
        if (why) {
          tries = 0;
        }
      }
      break;
    case ready:
      (get<Classes>().service(), ...);
      break;
    case failed:
      break;
    }
  }

  /// The device, once it is configured.
  [[nodiscard]] auto device() const -> std::optional<host_device> {
    return state == ready ? found : std::nullopt;
  }

  /// Why there is none though something is plugged in; success until three
  /// tries have failed. It takes a new plug to try again.
  [[nodiscard]] auto status() const -> hal::result<> {
    return state == failed ? why : hal::result<>{};
  }

  /// One of the classes, as `get<usb::keyboard>()`.
  template <template <typename> typename Class>
  auto get() -> Class<port_type> & {
    return std::get<Class<port_type>>(classes);
  }

private:
  static constexpr auto ms = mp_units::si::milli<mp_units::si::second>;

  void drop() {
    if (found) {
      found.reset();
      (get<Classes>().stop(), ...);
    }
  }

  /// GET_DESCRIPTOR into all of to.
  auto read(std::uint8_t type, std::span<std::uint8_t> to) -> hal::result<> {
    auto const r = port.control({0x80, request::get_descriptor,
                                 static_cast<std::uint16_t>(type << 8U), 0,
                                 static_cast<std::uint16_t>(to.size())},
                                to);
    if (not r) {
      return std::unexpected(r.error());
    }
    if (*r != to.size() or to[1] != type) {
      return std::unexpected(hal::Error::bus);
    }
    return {};
  }

  /// From a bus reset to a configured device whose interfaces are taken.
  auto enumerate() -> hal::result<> {
    port.address     = 0;
    port.silent      = 0;
    auto const speed = port.ctrl.reset_port(500 * ms);
    if (not speed) {
      return std::unexpected(speed.error());
    }
    auto const word = [](auto const &b, std::size_t i) {
      return static_cast<std::uint16_t>(b[i] | b[i + 1] << 8U);
    };

    // EP0's packet size first: it is in the first 8 bytes.
    std::array<std::uint8_t, 18> d{};
    if (auto const r = read(1, std::span{d}.first(8)); not r) {
      return r;
    }
    if (d[7] != 8 and d[7] != 16 and d[7] != 32 and d[7] != 64) {
      return std::unexpected(hal::Error::bus);
    }
    port.ctrl.open(0, d[7]);
    constexpr std::uint8_t address = 1;
    if (auto const r = port.control({0, request::set_address, address, 0, 0});
        not r) {
      return std::unexpected(r.error());
    }
    wait(10 * ms); // 2 in the specification, more for the slow ones
    port.address = address;
    if (auto const r = read(1, d); not r) {
      return r;
    }

    std::array<std::uint8_t, 256> config{};
    if (auto const r = read(2, std::span{config}.first(9)); not r) {
      return r;
    }
    std::size_t const n = word(config, 2);
    if (n < 9) {
      return std::unexpected(hal::Error::bus);
    }
    auto const all = std::span{config}.first(std::min(n, config.size()));
    if (auto const r = read(2, all); not r) {
      return r;
    }
    if (auto const r =
          port.control({0, request::set_configuration, config[5], 0, 0});
        not r) {
      return std::unexpected(r.error());
    }
    found = host_device{word(d, 8), word(d, 10), d[4], *speed};
    offer(all);
    return {};
  }

  void wait(hal::milliseconds t) {
    auto const start = Clock{}.now();
    while (Clock{}.now() - start < t) {}
  }

  /// Offers each interface to the classes. The device wrote d: anything may be
  /// in it.
  void offer(std::span<std::uint8_t const> d) {
    std::optional<host_interface> i;

    auto const give = [&] {
      if (i) {
        static_cast<void>((get<Classes>().start(port, *i) or ...));
      }
    };
    while (d.size() >= 2 and d[0] >= 2 and d[0] <= d.size()) {
      if (d[1] == 4 and d[0] >= 9) { // INTERFACE
        give();
        i.reset();
        if (d[3] == 0) {
          i = host_interface{.number   = d[2],
                             .class_id = d[5],
                             .subclass = d[6],
                             .protocol = d[7]};
        }
      } else if (d[1] == 5 and d[0] >= 7 and i and
                 i->count < i->endpoints.size()) { // ENDPOINT
        host_endpoint const e{
          .address  = d[2],
          .type     = static_cast<hal::usb_ep_type>(d[3] & 3U),
          .size     = static_cast<std::uint16_t>((d[4] | d[5] << 8U) & 0x7FFU),
          .interval = d[6]};
        if ((e.address & 0xFU) != 0 and e.size != 0) {
          i->endpoints[i->count++] = e;
        }
      }
      d = d.subspan(d[0]);
    }
    give();
  }

  enum state_t : std::uint8_t { empty, settling, ready, failed };

  port_type                         port{};
  std::tuple<Classes<port_type>...> classes{};
  std::optional<host_device>        found{};
  hal::result<>                     why{};
  hal::milliseconds                 since{};
  state_t                           state = empty;
  std::uint8_t                      tries = 0;
};

/// @}
} // namespace erworks::usb
