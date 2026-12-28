#pragma once

/// @defgroup fwupdate Firmware update
/// Firmware update: an image (32-byte header + payload) is staged into a slot
/// of any hal::flash_memory (internal flash, W25Qxx, ...), checked by CRC
/// there, and installed into the app slot by the bootloader.
///
/// @code
/// fwupdate::slot stage{w25q{}, 0, 512 * 1024};
/// fwupdate::serial_link link{vcp};
/// if (fwupdate::receive(link, stage, 1000 * ms)) { chip::reset(); }
/// // bootloader:
/// fwupdate::slot app{mcu::flash{}, 16 * 1024, 240 * 1024};
/// if (fwupdate::verify(stage)) { (void)fwupdate::install(stage, app); }
/// @endcode
///
/// A chip that can swap its flash banks needs no bootloader and no copy: the
/// image is staged where it will run, in the other bank, and goes back when it
/// doesn't prove itself. See activate(), start_trial() and confirm().
///
/// Every call blocks until it is done (`hal::wait`): call them from main(), not
/// from an interrupt, with the platform's clock running.
///
/// The CRC is the STM32 CRC unit's: CRC-32 poly 0x04C11DB7, init
/// 0xFFFFFFFF, over 32-bit little-endian words MSB first, no reflection, no
/// final XOR. So payloads are padded to whole words (the PC tool pads with
/// 0xFF) and the hardware unit checks them as well as soft_crc.
///
/// Wire protocol (receive), all little-endian: the host sends the header,
/// the device answers ACK or NAK. Then chunks of up to 256 payload bytes,
/// each followed by its CRC (u32); the device programs the chunk and answers
/// ACK, or NAK for a bad CRC (the host resends it, 3 tries). After the last
/// chunk the device writes the header, verifies the slot and answers ACK or
/// NAK. The header goes in last, so a half-received slot never looks valid.
#include <hal/crc.hpp>
#include <hal/error.hpp>
#include <hal/flash.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>
#include <hal/wait.hpp>

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::fwupdate {
/// @addtogroup fwupdate
/// @{

namespace hal = erworks::hal;
using hal::Error;
using hal::result;

/// "ERFW", little-endian.
inline constexpr std::uint32_t magic          = 0x5746'5245;
/// Header layout version.
inline constexpr std::uint16_t header_version = 1;
/// Header bytes.
inline constexpr std::size_t   header_size    = 32;
/// Bytes for each of a bootable slot's marks: the most that a chip programs at
/// once.
inline constexpr std::size_t   mark_size      = 32;
/// With slot::bootable: 3 marks for the starts on trial, one for confirm(),
/// then the header.
inline constexpr std::size_t   trailer_size   = 4 * mark_size + header_size;
/// Payload bytes per protocol chunk.
inline constexpr std::size_t   chunk_size     = 256;
/// Protocol answers.
inline constexpr std::byte     ack{0x06};
inline constexpr std::byte     nak{0x15}; ///< See ack.

/// CRC in software, as the STM32 CRC unit computes it. Meets hal::crc_unit.
/// feed() takes whole words; a tail under 4 bytes is padded with 0xFF.
struct soft_crc {
  mutable std::uint32_t crc = 0xFFFF'FFFFU; ///< So far.

  /// Back to the init value.
  void reset() const {
    crc = 0xFFFF'FFFFU;
  }

  /// Adds data.
  /// @param data the bytes, as little-endian words.
  /// @return the CRC so far.
  auto feed(std::span<std::byte const> data) const -> std::uint32_t {
    for (std::size_t i = 0; i < data.size(); i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4; ++k) {
        auto const b  = i + k < data.size() ? data[i + k] : std::byte{0xFF};
        w            |= std::to_integer<std::uint32_t>(b) << (8 * k);
      }
      crc ^= w;
      for (int bit = 0; bit < 32; ++bit) {
        crc = (crc & 0x8000'0000U) ? (crc << 1) ^ 0x04C1'1DB7U : crc << 1;
      }
    }
    return crc;
  }
};

static_assert(hal::crc_unit<soft_crc>);

/// What the header says.
struct image_header {
  std::uint16_t flags   = 0; ///< Reserved, 0.
  std::uint32_t version = 0; ///< Firmware version, the builder's numbering.
  std::uint32_t size    = 0; ///< Payload bytes, a multiple of 4.
  std::uint32_t crc     = 0; ///< Payload CRC.

  /// Field by field.
  friend constexpr auto operator==(image_header const &, image_header const &)
    -> bool = default;
};

namespace detail {
  inline auto get32(std::span<std::byte const> b, std::size_t at)
    -> std::uint32_t {
    std::uint32_t v = 0;
    for (std::size_t k = 0; k < 4; ++k) {
      v |= std::to_integer<std::uint32_t>(b[at + k]) << (8 * k);
    }
    return v;
  }

  inline void put32(std::span<std::byte> b, std::size_t at, std::uint32_t v) {
    for (std::size_t k = 0; k < 4; ++k) {
      b[at + k] = static_cast<std::byte>(v >> (8 * k));
    }
  }

  template <hal::crc_unit Crc>
  auto crc_of(Crc const &c, std::span<std::byte const> b) -> std::uint32_t {
    c.reset();
    return c.feed(b);
  }
} // namespace detail

/// The 32 header bytes: magic, header version (u16), flags (u16), version,
/// size, crc, 8 reserved (a signature later), then the CRC of the first 28.
/// @param h the header.
/// @param c the CRC unit.
template <hal::crc_unit Crc = soft_crc>
auto encode(image_header const &h, Crc const &c = Crc{})
  -> std::array<std::byte, header_size> {
  std::array<std::byte, header_size> b{};
  detail::put32(b, 0, magic);
  detail::put32(b, 4, header_version | (std::uint32_t{h.flags} << 16));
  detail::put32(b, 8, h.version);
  detail::put32(b, 12, h.size);
  detail::put32(b, 16, h.crc);
  detail::put32(b, 28, detail::crc_of(c, std::span{b}.first(28)));
  return b;
}

/// Parses and checks the header bytes.
/// @param b the 32 bytes.
/// @param c the CRC unit.
/// @return the header; Error::absent for no magic (an erased slot),
/// Error::crc for a bad header CRC, Error::denied for an unknown layout or a
/// size that isn't whole words.
template <hal::crc_unit Crc = soft_crc>
auto decode(std::span<std::byte const, header_size> b, Crc const &c = Crc{})
  -> result<image_header> {
  if (detail::get32(b, 0) != magic) {
    return std::unexpected(Error::absent);
  }
  if (detail::get32(b, 28) != detail::crc_of(c, b.first(28))) {
    return std::unexpected(Error::crc);
  }
  auto const   v = detail::get32(b, 4);
  image_header h{.flags   = static_cast<std::uint16_t>(v >> 16),
                 .version = detail::get32(b, 8),
                 .size    = detail::get32(b, 12),
                 .crc     = detail::get32(b, 16)};
  if ((v & 0xFFFFU) != header_version or h.size % 4 != 0) {
    return std::unexpected(Error::denied);
  }
  return h;
}

namespace detail {
  /// What a flash memory programs at once, but at least a word.
  template <hal::flash_memory Flash>
  constexpr std::size_t unit = [] {
    constexpr std::size_t n = Flash::program_size;
    static_assert(32 % n == 0,
                  "fwupdate: this flash programs more than 32 bytes at once");
    return std::max<std::size_t>(4, n);
  }();
} // namespace detail

/// A region of a flash memory: the stage (header + payload) or the app
/// (payload only). start must be the start of an erase block.
/// @tparam Flash the memory type.
template <hal::flash_memory Flash>
struct slot {
  Flash         flash{};      ///< The memory.
  std::uint32_t start    = 0; ///< First address.
  std::uint32_t size     = 0; ///< Bytes.
  /// The payload at start, to run from there, and the header in the last 32
  /// bytes: a flash bank. False: the header, then the payload.
  bool          bootable = false;

  /// Where the header is.
  [[nodiscard]] constexpr auto header_at() const -> std::uint32_t {
    return bootable ? start + size - header_size : start;
  }

  /// Where the payload starts.
  [[nodiscard]] constexpr auto payload_at() const -> std::uint32_t {
    return bootable ? start : start + header_size;
  }

  /// The largest payload.
  [[nodiscard]] constexpr auto payload_max() const -> std::uint32_t {
    return size - (bootable ? trailer_size : header_size);
  }
};

/// Reads a slot's header and checks the payload CRC.
/// @param s the stage slot.
/// @param c the CRC unit.
/// @param t timeout per flash call.
/// @return the header; decode()'s errors, Error::denied for a payload larger
/// than the slot, Error::crc for a bad payload, or a flash error.
template <hal::flash_memory Flash, hal::crc_unit Crc = soft_crc>
auto verify(slot<Flash> const &s,
            Crc const         &c = Crc{},
            hal::milliseconds t = 100 * hal::units::ms) -> result<image_header>;

namespace detail {
  /// The slot's header, its payload unchecked.
  template <hal::flash_memory Flash, hal::crc_unit Crc>
  auto read_header(slot<Flash> const &s, Crc const &c, hal::milliseconds t)
    -> result<image_header> {
    std::array<std::byte, header_size> hb{};
    if (auto r = hal::wait(s.flash.read(s.header_at(), hb), t); not r) {
      return std::unexpected(r.error());
    }
    return decode(std::span<std::byte const, header_size>{hb}, c);
  }

  /// CRC of len bytes of flash from addr.
  template <hal::flash_memory Flash, hal::crc_unit Crc>
  auto flash_crc(Flash const      &f,
                 std::uint32_t     addr,
                 std::uint32_t     len,
                 Crc const        &c,
                 hal::milliseconds t) -> result<std::uint32_t> {
    std::array<std::byte, chunk_size> buf{};
    c.reset();
    std::uint32_t crc = 0xFFFF'FFFFU;
    for (std::uint32_t done = 0; done < len;) {
      auto const n    = std::min<std::uint32_t>(chunk_size, len - done);
      auto const part = std::span{buf}.first(n);
      if (auto r = hal::wait(f.read(addr + done, part), t); not r) {
        return std::unexpected(r.error());
      }
      crc   = c.feed(part);
      done += n;
    }
    return crc;
  }

  /// Programs a slot front to back, erasing each block the first time it is
  /// reached. Writes start at whole units, in rising order; the last one is
  /// padded with 0xFF to a whole unit.
  template <hal::flash_memory Flash>
  struct writer {
    slot<Flash> const &s;
    hal::milliseconds  t;
    std::uint32_t      erased_to = 0; ///< First address not yet erased.

    auto put(std::uint32_t addr, std::span<std::byte const> b) -> result<> {
      if (addr < s.start or addr + b.size() > s.start + s.size) {
        return std::unexpected(Error::denied);
      }
      while (erased_to < addr + b.size()) {
        auto const blk = s.flash.block_at(std::max(erased_to, addr));
        if (auto r = hal::wait(s.flash.erase(blk.start), t); not r) {
          return r;
        }
        erased_to = blk.start + blk.size;
      }
      auto const whole = b.size() / unit<Flash> * unit<Flash>;
      if (whole != 0) {
        if (auto r = hal::wait(s.flash.program(addr, b.first(whole)), t);
            not r) {
          return r;
        }
      }
      if (whole == b.size()) {
        return {};
      }
      std::array<std::byte, unit<Flash>> last{};
      last.fill(std::byte{0xFF});
      std::ranges::copy(b.subspan(whole), last.begin());
      return hal::wait(
        s.flash.program(addr + static_cast<std::uint32_t>(whole), last), t);
    }
  };

  /// Stages one image: payload in pieces, then the header, then verify().
  template <hal::flash_memory Flash, hal::crc_unit Crc>
  struct stager {
    slot<Flash> const &s;
    Crc const         &c;
    hal::milliseconds  t;
    image_header       h{};
    writer<Flash>      w{s, t, s.start};
    std::uint32_t      done = 0;

    auto begin(std::span<std::byte const, header_size> hb) -> result<> {
      auto const got = decode(hb, c);
      if (not got) {
        return std::unexpected(got.error());
      }
      if (got->size > s.payload_max()) {
        return std::unexpected(Error::denied);
      }
      h = *got;
      if (s.bootable) { // the old header would outlive the old payload
        return hal::wait(s.flash.erase(s.flash.block_at(s.header_at()).start),
                         t);
      }
      return {};
    }

    auto put(std::span<std::byte const> b) -> result<> {
      if (b.size() > h.size - done) {
        return std::unexpected(Error::denied);
      }
      auto r  = w.put(s.payload_at() + done, b);
      done   += static_cast<std::uint32_t>(b.size());
      return r;
    }

    auto finish() -> result<image_header> {
      auto const hb = encode(h, c);
      if (auto r = w.put(s.header_at(), hb); not r) {
        return std::unexpected(r.error());
      }
      return verify(s, c, t);
    }
  };
} // namespace detail

template <hal::flash_memory Flash, hal::crc_unit Crc>
auto verify(slot<Flash> const &s, Crc const &c, hal::milliseconds t)
  -> result<image_header> {
  auto const h = detail::read_header(s, c, t);
  if (not h) {
    return h;
  }
  if (h->size > s.payload_max()) {
    return std::unexpected(Error::denied);
  }
  auto const crc = detail::flash_crc(s.flash, s.payload_at(), h->size, c, t);
  if (not crc) {
    return std::unexpected(crc.error());
  }
  if (*crc != h->crc) {
    return std::unexpected(Error::crc);
  }
  return h;
}

/// A byte link to the update host: `send(bytes, t)` and `read(bytes, t)`,
/// which fills all of bytes or fails.
/// @tparam T the link type.
template <typename T>
concept byte_link = requires(T                         &l,
                             std::span<std::byte const> tx,
                             std::span<std::byte>       rx,
                             hal::milliseconds          t) {
  { l.send(tx, t) } -> std::same_as<result<>>;
  { l.read(rx, t) } -> std::same_as<result<>>;
};

/// Receives an image over a link into the stage (see the file comment for
/// the protocol).
/// @param link the link to the host.
/// @param s the stage slot.
/// @param t timeout per read from the host and per flash call.
/// @param c the CRC unit.
/// @return the staged header; Error::timeout, a header error, Error::crc
/// after 3 bad copies of one chunk or a bad slot, or a flash error.
template <byte_link Link, hal::flash_memory Flash, hal::crc_unit Crc = soft_crc>
auto receive(Link              &link,
             slot<Flash> const &s,
             hal::milliseconds  t,
             Crc const         &c = Crc{}) -> result<image_header> {
  auto answer = [&](result<> const &r) -> result<> {
    std::array const b{r ? ack : nak};
    if (auto sent = link.send(b, t); not sent) {
      return sent;
    }
    return r;
  };
  detail::stager<Flash, Crc>         st{s, c, t};
  std::array<std::byte, header_size> hb{};
  if (auto r = link.read(hb, t); not r) {
    return std::unexpected(r.error());
  }
  if (auto r = answer(st.begin(hb)); not r) {
    return std::unexpected(r.error());
  }
  std::array<std::byte, chunk_size + 4> buf{};
  for (int tries = 0; st.done < st.h.size;) {
    auto const n     = std::min<std::size_t>(chunk_size, st.h.size - st.done);
    auto const chunk = std::span{buf}.first(n + 4);
    if (auto r = link.read(chunk, t); not r) {
      return std::unexpected(r.error());
    }
    if (detail::crc_of(c, chunk.first(n)) != detail::get32(chunk, n)) {
      // A failed NAK send shows up as the resend timing out.
      (void) answer(std::unexpected(Error::crc));
      if (++tries == 3) {
        return std::unexpected(Error::crc);
      }
      continue;
    }
    tries = 0;
    if (auto r = answer(st.put(chunk.first(n))); not r) {
      return std::unexpected(r.error());
    }
  }
  auto const h = st.finish();
  if (auto r = answer(h ? result<>{} : std::unexpected(h.error())); not r) {
    return std::unexpected(r.error());
  }
  return h;
}

/// Stages an image from a file (header included), e.g. a fatfs file.
/// @param file has `read(span<byte>) -> expected<size_t, E>` (fewer bytes at
/// the end).
/// @param s the stage slot.
/// @param t timeout per flash call.
/// @param c the CRC unit.
/// @return the staged header; Error::bus when the file can't be read or is
/// short, a header error, or a flash error.
template <typename File, hal::flash_memory Flash, hal::crc_unit Crc = soft_crc>
auto load(File              &file,
          slot<Flash> const &s,
          hal::milliseconds  t = 100 * hal::units::ms,
          Crc const         &c = Crc{}) -> result<image_header> {
  auto fill = [&](std::span<std::byte> b) -> result<> {
    auto const got = file.read(b);
    if (not got or *got != b.size()) {
      return std::unexpected(Error::bus);
    }
    return {};
  };
  detail::stager<Flash, Crc>        st{s, c, t};
  std::array<std::byte, chunk_size> buf{};
  auto const                        hb = std::span{buf}.first<header_size>();
  if (auto r = fill(hb); not r) {
    return std::unexpected(r.error());
  }
  if (auto r = st.begin(hb); not r) {
    return std::unexpected(r.error());
  }
  while (st.done < st.h.size) {
    auto const part = std::span{buf}.first(
      std::min<std::size_t>(chunk_size, st.h.size - st.done));
    if (auto r = fill(part); not r) {
      return std::unexpected(r.error());
    }
    if (auto r = st.put(part); not r) {
      return std::unexpected(r.error());
    }
  }
  return st.finish();
}

/// Copies a valid stage into the app slot, checks the copy, then erases the
/// block with the stage's header. Power lost at any point leaves the stage
/// valid, so the next boot installs again.
/// @param stage the stage slot.
/// @param app the app slot (payload only, from its vector table on).
/// @param c the CRC unit.
/// @param t timeout per flash call.
/// @return the installed header; verify()'s errors, Error::denied for a
/// payload larger than the app slot, Error::crc for a bad copy, or a flash
/// error.
template <hal::flash_memory S,
          hal::flash_memory A,
          hal::crc_unit     Crc = soft_crc>
auto install(slot<S> const    &stage,
             slot<A> const    &app,
             Crc const        &c = Crc{},
             hal::milliseconds t = 1000 * hal::units::ms)
  -> result<image_header> {
  auto const h = verify(stage, c, t);
  if (not h) {
    return h;
  }
  if (h->size > app.size) {
    return std::unexpected(Error::denied);
  }
  detail::writer<A>                 w{app, t, app.start};
  std::array<std::byte, chunk_size> buf{};
  for (std::uint32_t done = 0; done < h->size;) {
    auto const part =
      std::span{buf}.first(std::min<std::uint32_t>(chunk_size, h->size - done));
    if (auto r =
          hal::wait(stage.flash.read(stage.payload_at() + done, part), t);
        not r) {
      return std::unexpected(r.error());
    }
    if (auto r = w.put(app.start + done, part); not r) {
      return std::unexpected(r.error());
    }
    done += static_cast<std::uint32_t>(part.size());
  }
  auto const crc = detail::flash_crc(app.flash, app.start, h->size, c, t);
  if (not crc) {
    return std::unexpected(crc.error());
  }
  if (*crc != h->crc) {
    return std::unexpected(Error::crc);
  }
  if (auto r = hal::wait(
        stage.flash.erase(stage.flash.block_at(stage.header_at()).start), t);
      not r) {
    return std::unexpected(r.error());
  }
  return h;
}

/// Option bytes that can make the other flash bank the first one from the next
/// reset on: `swap_banks(timeout)`, such as stm32hal's
/// `hal::options<mcu::flash, 2048>` on F429.
/// @tparam T the option byte type.
template <typename T>
concept bank_swap = requires(T const &o, hal::milliseconds t) {
  { o.swap_banks(t) } -> std::same_as<result<>>;
};

/// How the running image stands.
enum class trial : std::uint8_t {
  over,   ///< Confirmed, or put there by a programmer: nothing to do.
  open,   ///< Not confirmed yet: confirm() it once it works.
  failed, ///< The banks are swapped back: reset now.
};

namespace detail {
  /// The 3 starts on trial, then confirmed: erased until they are so.
  template <hal::flash_memory Flash>
  auto read_marks(slot<Flash> const &s, hal::milliseconds t)
    -> result<std::array<bool, 4>> {
    std::array<std::byte, 4 * mark_size> b{};
    if (auto r = hal::wait(s.flash.read(s.header_at() - 4 * mark_size, b), t);
        not r) {
      return std::unexpected(r.error());
    }
    std::array<bool, 4> m{};
    for (std::size_t i = 0; i < m.size(); ++i) {
      m[i] = get32(b, mark_size * i) != 0xFFFF'FFFFU;
    }
    return m;
  }

  template <hal::flash_memory Flash>
  auto mark(slot<Flash> const &s, std::uint32_t i, hal::milliseconds t)
    -> result<> {
    std::array<std::byte, unit<Flash>> const zero{};
    return hal::wait(
      s.flash.program(s.header_at() - 4 * mark_size + mark_size * i, zero), t);
  }
} // namespace detail

/// Checks the image staged in the other bank and makes the chip start it from
/// the next reset on. Reset after it; the new image is then on trial.
/// @param other the other bank, bootable.
/// @param options swaps the banks.
/// @param c the CRC unit.
/// @param t timeout per flash call.
/// @return the image's header; verify()'s errors, Error::denied for a slot
/// that isn't bootable, or swap_banks()'s errors.
template <hal::flash_memory Flash,
          bank_swap         Options,
          hal::crc_unit     Crc = soft_crc>
auto activate(slot<Flash> const &other,
              Options const     &options,
              Crc const         &c = Crc{},
              hal::milliseconds  t = 1000 * hal::units::ms)
  -> result<image_header> {
  if (not other.bootable) {
    return std::unexpected(Error::denied);
  }
  auto const h = verify(other, c, t);
  if (not h) {
    return h;
  }
  if (auto r = options.swap_banks(t); not r) {
    return std::unexpected(r.error());
  }
  return h;
}

/// Counts this start of an image that isn't confirmed yet, and after three
/// swaps back to the image before it. Call it first in main(), at every start,
/// with a watchdog on that also catches an image that hangs: only a reset gets
/// here again. A power cycle counts as a start too.
///
/// It goes back only to a confirmed image that nothing was staged over since;
/// without one the running image stays, on trial.
/// @param running the bank the program runs from, bootable.
/// @param other the other bank, bootable.
/// @param options swaps the banks.
/// @param c the CRC unit, for the headers only.
/// @param t timeout per flash call.
/// @return how the image stands; a flash error, or swap_banks()'s.
template <hal::flash_memory Flash,
          bank_swap         Options,
          hal::crc_unit     Crc = soft_crc>
auto start_trial(slot<Flash> const &running,
                 slot<Flash> const &other,
                 Options const     &options,
                 Crc const         &c = Crc{},
                 hal::milliseconds t = 1000 * hal::units::ms) -> result<trial> {
  if (not running.bootable or not other.bootable) {
    return std::unexpected(Error::denied);
  }
  if (not detail::read_header(running, c, t)) {
    return trial::over;
  }
  auto const now = detail::read_marks(running, t);
  if (not now) {
    return std::unexpected(now.error());
  }
  if ((*now)[3]) {
    return trial::over;
  }
  for (std::uint32_t i = 0; i < 3; ++i) {
    if (not(*now)[i]) {
      if (auto r = detail::mark(running, i, t); not r) {
        return std::unexpected(r.error());
      }
      return trial::open;
    }
  }
  auto const before = detail::read_marks(other, t);
  if (not before) {
    return std::unexpected(before.error());
  }
  if (not(*before)[3] or not detail::read_header(other, c, t)) {
    return trial::open;
  }
  if (auto r = options.swap_banks(t); not r) {
    return std::unexpected(r.error());
  }
  return trial::failed;
}

/// Ends the running image's trial: it works and stays. Do this before staging
/// the next image, which overwrites the one to go back to. Does nothing when
/// it is confirmed already, or was put there by a programmer.
/// @param running the bank the program runs from, bootable.
/// @param c the CRC unit, for the header only.
/// @param t timeout per flash call.
/// @return nothing, or a flash error.
template <hal::flash_memory Flash, hal::crc_unit Crc = soft_crc>
auto confirm(slot<Flash> const &running,
             Crc const         &c = Crc{},
             hal::milliseconds  t = 1000 * hal::units::ms) -> result<> {
  if (not running.bootable) {
    return std::unexpected(Error::denied);
  }
  if (not detail::read_header(running, c, t)) {
    return {};
  }
  auto const now = detail::read_marks(running, t);
  if (not now) {
    return std::unexpected(now.error());
  }
  return (*now)[3] ? result<>{} : detail::mark(running, 3, t);
}

/// @}
} // namespace erworks::fwupdate
