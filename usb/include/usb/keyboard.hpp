#pragma once

/// @defgroup keyboard USB keyboard
/// A keyboard on a usb::host, in the boot protocol, which every keyboard has:
/// up to six keys and the modifiers at once.
///
/// @code
/// while (auto const k = host.get<usb::keyboard>().next()) {
///   if (char const c = k->character(); k->pressed and c != 0) { put(c); }
/// }
/// @endcode
///
/// shortcut: no lock keys or their LEDs, no repeat, and the characters of a US
/// layout only; the application has every key's code to do its own.
#include <usb/host.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace erworks::usb {
/// @addtogroup keyboard
/// @{

/// A key that went down or up.
struct key_event {
  std::uint8_t code;      ///< Its usage: 4 is A; 0xE0 to 0xE7 the modifiers.
  bool         pressed;   ///< Down, not up.
  std::uint8_t modifiers; ///< Held then: bit n for code 0xE0 + n.

  /// What it types on a US keyboard, '\n' for Enter; 0 for nothing, also with
  /// Ctrl, Alt or GUI.
  [[nodiscard]] constexpr auto character() const -> char {
    constexpr std::string_view plain  = "1234567890\n\x1b\b\t -=[]\\#;'`,./";
    constexpr std::string_view upper  = "!@#$%^&*()\n\x1b\b\t _+{}|~:\"~<>?";
    constexpr std::string_view keypad = "/*-+\n1234567890.";
    static_assert(plain.size() == 0x39 - 0x1E and upper.size() == plain.size());
    if ((modifiers & 0xDDU) != 0) {
      return 0;
    }
    bool const shift = (modifiers & 0x22U) != 0;
    if (code >= 0x04 and code <= 0x1D) {
      return static_cast<char>((shift ? 'A' : 'a') + (code - 0x04));
    }
    if (code >= 0x1E and code < 0x1E + plain.size()) {
      return (shift ? upper : plain)[code - 0x1EU];
    }
    if (code >= 0x54 and code < 0x54 + keypad.size()) {
      return keypad[code - 0x54U];
    }
    return 0;
  }
};

/// The class, for usb::host.
/// @tparam Port the host's port.
template <typename Port>
class keyboard {
public:
  /// Whether there is one.
  [[nodiscard]] auto present() const -> bool {
    return port != nullptr;
  }

  /// The next key that went down or up. When the keyboard is pulled out, the
  /// keys that were down go up.
  auto next() -> std::optional<key_event> {
    if (auto const m =
          static_cast<std::uint8_t>(told.modifiers ^ now.modifiers);
        m != 0) {
      auto const bit  = static_cast<std::uint8_t>(m & -m);
      told.modifiers ^= bit;
      return event(static_cast<std::uint8_t>(0xE0 + std::countr_zero(bit)),
                   (told.modifiers & bit) != 0);
    }
    for (auto &k : told.keys) {
      if (k != 0 and not std::ranges::contains(now.keys, k)) {
        return event(std::exchange(k, 0), false);
      }
    }
    for (auto const k : now.keys) {
      if (k != 0 and not std::ranges::contains(told.keys, k)) {
        // There is room: what is gone from now has just been removed.
        *std::ranges::find(told.keys, 0) = k;
        return event(k, true);
      }
    }
    return std::nullopt;
  }

  /// @cond INTERNAL
  auto start(Port &p, host_interface const &i) -> bool {
    // HID, boot interface, keyboard
    if (present() or i.class_id != 3 or i.subclass != 1 or i.protocol != 1) {
      return false;
    }
    auto const e = i.find(hal::usb_ep_type::interrupt, true);
    if (not e or e->size < 8 or e->size > report.size()) {
      return false;
    }
    // SET_PROTOCOL: boot. One that knows no other may refuse.
    if (auto const r = p.control({0x21, 0x0B, 0, i.number, 0});
        not r and r.error() != hal::Error::denied) {
      return false;
    }
    // SET_IDLE: a report only when something changes.
    static_cast<void>(p.control({0x21, 0x0A, 0, i.number, 0}));
    in = *e;
    p.open(in);
    last = clock{}.now();
    port = &p;
    return true;
  }

  void stop() {
    port = nullptr;
    now  = {};
  }

  void service() {
    // A report waits in the keyboard until the one before has been told.
    if (not present() or now != told) {
      return;
    }
    if (clock{}.now() - last < std::max<int>(in.interval, 1) * ms) {
      return;
    }
    auto const n = port->transfer(in, std::span{report}.first(in.size), 2 * ms);
    last         = clock{}.now();
    if (not n) {
      if (n.error() == hal::Error::denied) {
        static_cast<void>(port->clear_halt(in));
      }
      return;
    }
    if (*n < 3) {
      return;
    }
    state s{.modifiers = report[0]};
    std::ranges::copy(
      std::span{report}.first(std::min<std::size_t>(*n, 8)).subspan(2),
      s.keys.begin());
    for (auto k = s.keys.begin(); k != s.keys.end(); ++k) {
      if (std::find(s.keys.begin(), k, *k) != k) {
        *k = 0; // told twice
      }
    }
    // 1 to 3: too many keys at once, or a fault.
    if (std::ranges::none_of(s.keys, [](auto k) {
          return k >= 1 and k <= 3;
        })) {
      now = s;
    }
  }

  /// @endcond

private:
  using clock              = typename Port::clock;
  static constexpr auto ms = mp_units::si::milli<mp_units::si::second>;

  struct state {
    std::uint8_t                modifiers = 0;
    std::array<std::uint8_t, 6> keys{};

    // In any order.
    auto operator==(state const &o) const -> bool {
      return modifiers == o.modifiers and
             std::ranges::is_permutation(keys, o.keys);
    }
  };

  [[nodiscard]] auto event(std::uint8_t code, bool pressed) const -> key_event {
    return {code, pressed, told.modifiers};
  }

  Port                        *port = nullptr;
  host_endpoint                in{};
  hal::milliseconds            last{};
  state                        told{}, now{};
  std::array<std::uint8_t, 64> report{};
};

/// @}
} // namespace erworks::usb
