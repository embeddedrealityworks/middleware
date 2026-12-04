#pragma once

/// @file
/// FAT12/16/32 file system on a hal::block_device: mount, files (read,
/// write, seek), directories (list, mkdir, remove, rename in place) and
/// format. One 512-byte sector window per volume; no heap.
///
/// @code
/// fatfs::volume<sd_card> v{};
/// if (auto r = v.mount(); not r) { ... }
/// auto f = v.open("/LOG/DATA.TXT", fatfs::mode::append);   // fatfs::result<file>
/// f->write(std::as_bytes(std::span{"hello\n", 6}));
/// f->close();                                            // size into the entry
/// for (auto d = v.open_dir("/LOG"); auto e = d->next(); ) { if (not *e) break; ... }
/// @endcode
///
/// Paths are absolute or relative to the root, '/' separated, matched
/// without case against the long name or the 8.3 name. Updates go data, then
/// FAT (every copy), then directory entry, so a cut leaves at worst lost
/// clusters, not a file pointing at garbage.
///
/// shortcut: new names must fit 8.3 (no LFN entries written); long names
/// are read, as ASCII ('?' for the rest). Add the LFN writer and UTF-8 when a
/// user needs them.
/// Timestamps come from Clock: any type with `now() -> hal::date_time`, such
/// as a hal::real_time_clock. Without one (fatfs::no_clock) they are
/// 1980-01-01 00:00.
/// @code
/// fatfs::volume<sd_card, rtc> v{};                         // stamped from rtc::now()
/// @endcode
/// shortcut: one sector at a time through the window; multi-block transfers
/// for big reads and writes when speed matters.
#include <hal/block.hpp>
#include <hal/error.hpp>
#include <hal/rtc.hpp>
#include <hal/time.hpp>

#include <algorithm>
#include <concepts>
#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace erworks::fatfs {

/// What went wrong.
enum class Error : std::uint8_t {
  io,           ///< The block device failed.
  not_fat,      ///< No FAT volume on the device.
  corrupt,      ///< A chain or a field out of range.
  not_found,    ///< No such file or directory.
  exists,       ///< The name is taken.
  full,         ///< No free cluster, or the fixed root directory is full.
  invalid_name, ///< Empty, or does not fit 8.3.
  not_dir,      ///< A path component is a file.
  is_dir,       ///< A file operation on a directory.
  not_empty,    ///< Removing a directory with entries in it.
  denied,       ///< Writing a file opened for reading.
  too_small,    ///< format: too few blocks for FAT16.
};

template <typename T = void>
using result = std::expected<T, Error>;

/// How open() treats the file.
enum class mode : std::uint8_t {
  read,   ///< Must exist; read only.
  write,  ///< Created, or cut to 0 bytes.
  append, ///< Created if missing; writes go at the end.
  update, ///< Must exist; read and write from the start.
};

/// Directory entry attributes.
namespace attr {
inline constexpr std::uint8_t read_only = 0x01;
inline constexpr std::uint8_t hidden    = 0x02;
inline constexpr std::uint8_t system    = 0x04;
inline constexpr std::uint8_t volume_id = 0x08;
inline constexpr std::uint8_t directory = 0x10;
inline constexpr std::uint8_t archive   = 0x20;
inline constexpr std::uint8_t lfn       = 0x0F;
} // namespace attr

/// One directory entry as listed.
struct entry {
  std::array<char, 256> buf{};
  std::size_t           len        = 0;
  std::uint8_t          attributes = 0;
  std::uint32_t         size       = 0;
  std::uint32_t         cluster    = 0; ///< First cluster; 0 when empty.
  hal::date_time        modified{};     ///< Last write, to 2 s.

  [[nodiscard]] auto name() const -> std::string_view { return {buf.data(), len}; }
  [[nodiscard]] auto is_dir() const -> bool { return (attributes & attr::directory) != 0; }
};

namespace detail {
inline constexpr std::size_t   sector    = hal::block_size;
inline constexpr std::uint32_t eoc       = 0xFFFF'FFFFU; // end of chain, internally
inline constexpr std::uint32_t no_sector = 0xFFFF'FFFFU;

/// FAT date (bits: year since 1980, month, day) and time (hour, minute,
/// second / 2); years outside 1980..2107 are clamped.
constexpr auto fat_date(hal::date_time const &t) -> std::uint16_t {
  auto const y = std::clamp<unsigned>(t.year, 1980, 2107) - 1980U;
  return static_cast<std::uint16_t>(y << 9U | (t.month & 0xFU) << 5U | (t.day & 0x1FU));
}
constexpr auto fat_time(hal::date_time const &t) -> std::uint16_t {
  return static_cast<std::uint16_t>((t.hour & 0x1FU) << 11U | (t.minute & 0x3FU) << 5U |
                                    (t.second / 2U & 0x1FU));
}
constexpr auto from_fat(std::uint16_t date, std::uint16_t time) -> hal::date_time {
  return {.year   = static_cast<std::uint16_t>(1980U + (date >> 9U)),
          .month  = static_cast<std::uint8_t>(date >> 5U & 0xFU),
          .day    = static_cast<std::uint8_t>(date & 0x1FU),
          .hour   = static_cast<std::uint8_t>(time >> 11U),
          .minute = static_cast<std::uint8_t>(time >> 5U & 0x3FU),
          .second = static_cast<std::uint8_t>((time & 0x1FU) * 2U)};
}

constexpr auto ld16(std::byte const *p) -> std::uint16_t {
  return static_cast<std::uint16_t>(std::to_integer<unsigned>(p[0]) |
                                    std::to_integer<unsigned>(p[1]) << 8U);
}
constexpr auto ld32(std::byte const *p) -> std::uint32_t {
  return std::uint32_t{ld16(p)} | std::uint32_t{ld16(p + 2)} << 16U;
}
constexpr void st16(std::byte *p, std::uint32_t v) {
  p[0] = std::byte(v & 0xFFU);
  p[1] = std::byte((v >> 8U) & 0xFFU);
}
constexpr void st32(std::byte *p, std::uint32_t v) {
  st16(p, v & 0xFFFFU);
  st16(p + 2, v >> 16U);
}

constexpr auto upper(char c) -> char {
  return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
}
constexpr auto iequal(std::string_view a, std::string_view b) -> bool {
  return std::ranges::equal(a, b, [](char x, char y) { return upper(x) == upper(y); });
}

/// "readme.txt" to "README  TXT"; nullopt when it does not fit 8.3.
constexpr auto to_83(std::string_view n) -> std::optional<std::array<char, 11>> {
  constexpr std::string_view bad = "\"*+,./:;<=>?[\\]|";
  auto const dot  = n.rfind('.');
  auto const base = n.substr(0, dot);
  auto const ext  = dot == std::string_view::npos ? std::string_view{} : n.substr(dot + 1);
  if (base.empty() || base.size() > 8 || ext.size() > 3 ||
      (dot != std::string_view::npos && ext.empty())) {
    return std::nullopt;
  }
  std::array<char, 11> out{};
  out.fill(' ');
  auto const put = [&](std::string_view s, std::size_t at) {
    for (char c : s) {
      if (static_cast<unsigned char>(c) <= 0x20 || bad.find(c) != std::string_view::npos) {
        return false;
      }
      out[at++] = upper(c);
    }
    return true;
  };
  if (not put(base, 0) || not put(ext, 8)) {
    return std::nullopt;
  }
  if (out[0] == '\xE5') {
    out[0] = '\x05'; // E5 marks a free entry
  }
  return out;
}

/// The checksum an LFN entry keeps of its 8.3 name.
constexpr auto lfn_checksum(std::byte const *sfn) -> std::uint8_t {
  std::uint8_t s = 0;
  for (int i = 0; i < 11; ++i) {
    s = static_cast<std::uint8_t>(((s & 1U) << 7U) + (s >> 1U) + std::to_integer<unsigned>(sfn[i]));
  }
  return s;
}

/// An 8.3 entry name as "NAME.EXT", in lower case where the NT flags say.
constexpr void sfn_name(std::byte const *e, entry &out) {
  auto const nt = std::to_integer<unsigned>(e[12]);
  auto const ch = [&](int i, bool lower) {
    auto c = static_cast<char>(std::to_integer<unsigned char>(e[i]));
    if (i == 0 && c == '\x05') {
      c = '\xE5';
    }
    return lower && c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
  };
  out.len = 0;
  for (int i = 0; i < 8 && e[i] != std::byte{' '}; ++i) {
    out.buf[out.len++] = ch(i, (nt & 0x08U) != 0);
  }
  if (e[8] != std::byte{' '}) {
    out.buf[out.len++] = '.';
    for (int i = 8; i < 11 && e[i] != std::byte{' '}; ++i) {
      out.buf[out.len++] = ch(i, (nt & 0x10U) != 0);
    }
  }
}

/// Splits "/a/b/c" into "/a/b" and "c".
constexpr auto split(std::string_view p) -> std::pair<std::string_view, std::string_view> {
  while (!p.empty() && p.back() == '/') {
    p.remove_suffix(1);
  }
  auto const s = p.rfind('/');
  if (s == std::string_view::npos) {
    return {{}, p};
  }
  return {p.substr(0, s), p.substr(s + 1)};
}
} // namespace detail

/// No clock: every timestamp is 1980-01-01 00:00.
struct no_clock {
  static constexpr auto now() -> hal::date_time { return {.year = 1980}; }
};

/// A time source for timestamps: `now()` gives the calendar time.
template <typename T>
concept clock_source = requires(T const &c) {
  { c.now() } -> std::same_as<hal::date_time>;
};

template <typename Vol>
class file;
template <typename Vol>
class dir_reader;

/// A mounted FAT volume on Dev.
/// @tparam Dev the block device (hal::block_device).
/// @tparam Clock where timestamps come from (fatfs::clock_source).
template <hal::block_device Dev, clock_source Clock = no_clock>
class volume {
public:
  /// @param d the device.
  /// @param c the clock.
  /// @param t timeout for each block transfer.
  explicit volume(Dev d = Dev{}, Clock c = Clock{},
                  hal::milliseconds t = 1000U * mp_units::si::unit_symbols::ms)
    : dev{std::move(d)}, clock{std::move(c)}, timeout{t} {}

  volume(volume const &)                     = delete;
  auto operator=(volume const &) -> volume & = delete;

  /// Finds the volume: a boot sector at block 0, or the first FAT partition
  /// of an MBR. Checks the BPB before trusting it.
  auto mount() -> result<> {
    win_lba = detail::no_sector;
    dirty   = false;
    if (auto r = load(0); not r) {
      return r;
    }
    std::uint32_t base = 0;
    if (not bpb_ok()) {
      if (win[510] != std::byte{0x55} || win[511] != std::byte{0xAA}) {
        return std::unexpected(Error::not_fat);
      }
      auto const type = std::to_integer<unsigned>(win[446 + 4]);
      if (type != 0x01 && type != 0x04 && type != 0x06 && type != 0x0B && type != 0x0C &&
          type != 0x0E) {
        return std::unexpected(Error::not_fat);
      }
      base = detail::ld32(&win[446 + 8]);
      if (auto r = load(base); not r) {
        return r;
      }
      if (not bpb_ok()) {
        return std::unexpected(Error::not_fat);
      }
    }
    auto const *b       = win.data();
    spc                 = std::to_integer<std::uint8_t>(b[13]);
    auto const rsvd     = detail::ld16(b + 14);
    n_fats              = std::to_integer<std::uint8_t>(b[16]);
    root_entries        = detail::ld16(b + 17);
    std::uint32_t total = detail::ld16(b + 19);
    if (total == 0) {
      total = detail::ld32(b + 32);
    }
    fat_size = detail::ld16(b + 22);
    if (fat_size == 0) {
      fat_size = detail::ld32(b + 36);
    }
    auto const root_secs = (std::uint32_t{root_entries} * 32 + detail::sector - 1) / detail::sector;
    fat_lba              = base + rsvd;
    root_lba             = fat_lba + std::uint32_t{n_fats} * fat_size;
    data_lba             = root_lba + root_secs;
    auto const meta      = std::uint64_t{rsvd} + std::uint64_t{n_fats} * fat_size + root_secs;
    if (fat_size == 0 || total <= meta || std::uint64_t{base} + total > dev.block_count()) {
      return std::unexpected(Error::corrupt);
    }
    n_clusters = static_cast<std::uint32_t>((total - meta) / spc);
    bits       = n_clusters < 4085 ? 12 : n_clusters < 65525 ? 16 : 32;
    // The FAT must hold an entry for every cluster.
    if (std::uint64_t{fat_size} * detail::sector * 8 / bits < std::uint64_t{n_clusters} + 2) {
      return std::unexpected(Error::corrupt);
    }
    fsinfo_lba = 0;
    if (bits == 32) {
      if (root_entries != 0) {
        return std::unexpected(Error::corrupt);
      }
      root_clus = detail::ld32(b + 44);
      if (not valid(root_clus)) {
        return std::unexpected(Error::corrupt);
      }
      auto const fsi = detail::ld16(b + 48);
      fsinfo_lba     = fsi != 0 && fsi < rsvd ? base + fsi : 0;
    } else {
      if (root_entries == 0) {
        return std::unexpected(Error::corrupt);
      }
      root_clus = 0;
    }
    next_free = 2;
    hinted    = false;
    return {};
  }

  /// Opens a file. mode::write and mode::append create it if missing.
  auto open(std::string_view path, mode m) -> result<file<volume>> {
    auto f = find(path);
    if (not f && f.error() == Error::not_found && (m == mode::write || m == mode::append)) {
      auto [parent, leaf] = detail::split(path);
      if (auto r = create(parent, leaf, 0, 0); not r) {
        return std::unexpected(r.error());
      }
      f = find(path);
    }
    if (not f) {
      return std::unexpected(f.error());
    }
    if (f->root || f->e.is_dir()) {
      return std::unexpected(Error::is_dir);
    }
    file<volume> out{*this, f->lba, f->off, f->e.cluster, f->e.size, m != mode::read};
    if (m == mode::write && f->e.cluster != 0) {
      if (auto r = free_chain(f->e.cluster); not r) {
        return std::unexpected(r.error());
      }
      out.first = 0;
      out.size_ = 0;
      out.dirty = true;
      if (auto r = out.sync(); not r) {
        return std::unexpected(r.error());
      }
    }
    if (m == mode::append) {
      out.pos = out.size_;
    }
    return out;
  }

  /// Lists a directory.
  auto open_dir(std::string_view path) -> result<dir_reader<volume>> {
    auto f = find(path);
    if (not f) {
      return std::unexpected(f.error());
    }
    if (not f->root && not f->e.is_dir()) {
      return std::unexpected(Error::not_dir);
    }
    return dir_reader<volume>{*this, f->root ? root_start() : dir_of(f->e.cluster)};
  }

  /// The entry at path (not the root).
  auto stat(std::string_view path) -> result<entry> {
    auto f = find(path);
    if (not f) {
      return std::unexpected(f.error());
    }
    if (f->root) {
      return std::unexpected(Error::invalid_name);
    }
    return f->e;
  }

  /// Makes a directory; its parent must exist.
  auto mkdir(std::string_view path) -> result<> {
    auto [parent, leaf] = detail::split(path);
    auto p              = find(parent);
    if (not p) {
      return std::unexpected(p.error());
    }
    auto const parent_clus = p->root ? 0U : p->e.cluster; // ".." of a root child is 0
    auto       c           = alloc(0);
    if (not c) {
      return std::unexpected(c.error());
    }
    if (auto r = zero_cluster(*c); not r) {
      return r;
    }
    if (auto r = load(cluster_lba(*c)); not r) {
      return r;
    }
    write_sfn(&win[0], std::array<char, 11>{'.', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' '},
              attr::directory, *c, 0);
    write_sfn(&win[32], std::array<char, 11>{'.', '.', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' '},
              attr::directory, parent_clus, 0);
    dirty = true;
    if (auto r = create(parent, leaf, attr::directory, *c); not r) {
      static_cast<void>(free_chain(*c));
      return r;
    }
    return flush();
  }

  /// Removes a file, or an empty directory.
  auto remove(std::string_view path) -> result<> {
    auto f = find(path);
    if (not f) {
      return std::unexpected(f.error());
    }
    if (f->root) {
      return std::unexpected(Error::invalid_name);
    }
    if (f->e.is_dir()) {
      dir_reader<volume> d{*this, dir_of(f->e.cluster)};
      auto            n = d.next();
      if (not n) {
        return std::unexpected(n.error());
      }
      if (*n) {
        return std::unexpected(Error::not_empty);
      }
    }
    if (f->e.cluster != 0) {
      if (auto r = free_chain(f->e.cluster); not r) {
        return r;
      }
    }
    if (auto r = drop_entries(f->dir, f->first_idx, f->idx + 1); not r) {
      return r;
    }
    return flush();
  }

  /// Gives the entry at path a new name in the same directory.
  auto rename(std::string_view path, std::string_view new_name) -> result<> {
    auto const sfn = detail::to_83(new_name);
    if (not sfn) {
      return std::unexpected(Error::invalid_name);
    }
    auto f = find(path);
    if (not f) {
      return std::unexpected(f.error());
    }
    if (f->root) {
      return std::unexpected(Error::invalid_name);
    }
    if (auto t = find_in(f->dir, new_name); t) {
      return std::unexpected(Error::exists);
    } else if (t.error() != Error::not_found) {
      return std::unexpected(t.error());
    }
    if (auto r = drop_entries(f->dir, f->first_idx, f->idx); not r) {
      return r;
    }
    if (auto r = load(f->lba); not r) {
      return r;
    }
    for (std::size_t i = 0; i < 11; ++i) {
      win[f->off + i] = std::byte(static_cast<unsigned char>((*sfn)[i]));
    }
    win[f->off + 12] = std::byte{0};
    dirty            = true;
    return flush();
  }

  /// Writes the window back.
  auto flush() -> result<> {
    if (not dirty) {
      return {};
    }
    if (auto r = put(win_lba, win); not r) {
      return r;
    }
    // A FAT sector goes to every copy.
    if (win_lba >= fat_lba && win_lba < fat_lba + fat_size) {
      for (std::uint32_t k = 1; k < n_fats; ++k) {
        if (auto r = put(win_lba + k * fat_size, win); not r) {
          return r;
        }
      }
    }
    dirty = false;
    return {};
  }

  /// FAT12, 16 or 32 (0 before mount).
  [[nodiscard]] auto type() const -> unsigned { return bits; }
  /// Clusters in the data area.
  [[nodiscard]] auto clusters() const -> std::uint32_t { return n_clusters; }
  /// Bytes per cluster.
  [[nodiscard]] auto cluster_bytes() const -> std::uint32_t { return spc * std::uint32_t{detail::sector}; }

private:
  friend class file<volume>;
  friend class dir_reader<volume>;

  // Where a found entry sits: its 8.3 entry, and the first of its LFN entries.
  struct found {
    entry         e{};
    bool          root      = false;
    std::uint32_t dir       = 0; // the directory it is in
    std::uint32_t idx       = 0;
    std::uint32_t first_idx = 0;
    std::uint32_t lba       = 0;
    std::uint16_t off       = 0;
  };

  // LFN pieces gathered before their 8.3 entry.
  struct lfn_state {
    std::array<char, 256> buf{};
    std::uint32_t         first = 0;
    std::uint8_t          seq   = 0; // the next expected order, 0 when none
    std::uint8_t          sum   = 0;
    std::size_t           len   = 0;
  };

  auto bpb_ok() const -> bool {
    auto const *b   = win.data();
    auto const  j   = std::to_integer<unsigned>(b[0]);
    auto const  s   = std::to_integer<unsigned>(b[13]);
    auto const  nf  = std::to_integer<unsigned>(b[16]);
    auto const  med = std::to_integer<unsigned>(b[21]);
    return (j == 0xEB || j == 0xE9 || j == 0xE8) && detail::ld16(b + 11) == detail::sector &&
           s != 0 && (s & (s - 1)) == 0 && detail::ld16(b + 14) != 0 && (nf == 1 || nf == 2) &&
           (med == 0xF0 || med >= 0xF8);
  }

  auto io(hal::result<> r) -> result<> {
    if (not r) {
      return std::unexpected(Error::io);
    }
    return {};
  }
  auto put(std::uint32_t lba, std::span<std::byte const> b) -> result<> {
    return io(dev.write(lba, b, timeout));
  }

  auto load(std::uint32_t lba) -> result<> {
    if (lba == win_lba) {
      return {};
    }
    if (auto r = flush(); not r) {
      return r;
    }
    win_lba = detail::no_sector;
    if (auto r = io(dev.read(lba, std::span<std::byte>{win}, timeout)); not r) {
      return r;
    }
    win_lba = lba;
    return {};
  }

  // The window becomes lba without reading it (the caller fills all of it).
  auto take(std::uint32_t lba) -> result<> {
    if (lba != win_lba) {
      if (auto r = flush(); not r) {
        return r;
      }
      win_lba = lba;
    }
    return {};
  }

  [[nodiscard]] auto valid(std::uint32_t c) const -> bool { return c >= 2 && c < n_clusters + 2; }
  [[nodiscard]] auto cluster_lba(std::uint32_t c) const -> std::uint32_t {
    return data_lba + (c - 2) * spc;
  }
  [[nodiscard]] auto root_start() const -> std::uint32_t { return root_clus; }
  // A directory's start; cluster 0 (a ".." to the root) is the root.
  [[nodiscard]] auto dir_of(std::uint32_t c) const -> std::uint32_t {
    return c == 0 ? root_start() : c;
  }

  auto fat_byte(std::uint32_t off) -> result<std::byte *> {
    if (auto r = load(fat_lba + off / detail::sector); not r) {
      return std::unexpected(r.error());
    }
    return &win[off % detail::sector];
  }

  // The raw FAT entry of cluster c.
  auto get(std::uint32_t c) -> result<std::uint32_t> {
    if (bits == 12) {
      auto const off = c + c / 2;
      auto       lo  = fat_byte(off);
      if (not lo) {
        return std::unexpected(lo.error());
      }
      auto const b0 = std::to_integer<std::uint32_t>(**lo);
      auto       hi = fat_byte(off + 1);
      if (not hi) {
        return std::unexpected(hi.error());
      }
      auto const v = b0 | std::to_integer<std::uint32_t>(**hi) << 8U;
      return (c & 1U) != 0 ? v >> 4U : v & 0xFFFU;
    }
    auto p = fat_byte(c * (bits / 8));
    if (not p) {
      return std::unexpected(p.error());
    }
    return bits == 16 ? std::uint32_t{detail::ld16(*p)} : detail::ld32(*p) & 0x0FFF'FFFFU;
  }

  auto set(std::uint32_t c, std::uint32_t v) -> result<> {
    if (auto r = forget_fsinfo(); not r) {
      return r;
    }
    if (bits == 12) {
      auto const off = c + c / 2;
      v &= 0xFFFU;
      auto lo = fat_byte(off);
      if (not lo) {
        return std::unexpected(lo.error());
      }
      **lo  = (c & 1U) != 0 ? std::byte((std::to_integer<unsigned>(**lo) & 0x0FU) | (v << 4U & 0xF0U))
                            : std::byte(v & 0xFFU);
      dirty = true;
      auto hi = fat_byte(off + 1);
      if (not hi) {
        return std::unexpected(hi.error());
      }
      **hi  = (c & 1U) != 0 ? std::byte(v >> 4U)
                            : std::byte((std::to_integer<unsigned>(**hi) & 0xF0U) | (v >> 8U));
      dirty = true;
      return {};
    }
    auto p = fat_byte(c * (bits / 8));
    if (not p) {
      return std::unexpected(p.error());
    }
    if (bits == 16) {
      detail::st16(*p, v);
    } else {
      detail::st32(*p, (detail::ld32(*p) & 0xF000'0000U) | (v & 0x0FFF'FFFFU));
    }
    dirty = true;
    return {};
  }

  [[nodiscard]] auto end_mark() const -> std::uint32_t {
    return bits == 12 ? 0xFFFU : bits == 16 ? 0xFFFFU : 0x0FFF'FFFFU;
  }

  // The cluster after c, or eoc; a link out of range is corruption.
  auto next(std::uint32_t c) -> result<std::uint32_t> {
    auto v = get(c);
    if (not v) {
      return v;
    }
    if (*v >= (end_mark() & ~7U)) {
      return detail::eoc;
    }
    if (not valid(*v)) {
      return std::unexpected(Error::corrupt);
    }
    return *v;
  }

  // The free count in FSInfo goes stale with the first FAT change; mark it
  // unknown (allowed by the spec) rather than keep it up to date.
  auto forget_fsinfo() -> result<> {
    if (hinted || fsinfo_lba == 0) {
      hinted = true;
      return {};
    }
    hinted = true;
    if (auto r = load(fsinfo_lba); not r) {
      return r;
    }
    if (detail::ld32(&win[0]) == 0x4161'5252U && detail::ld32(&win[484]) == 0x6141'7272U) {
      detail::st32(&win[488], 0xFFFF'FFFFU);
      detail::st32(&win[492], 0xFFFF'FFFFU);
      dirty = true;
    }
    return {};
  }

  // A free cluster, marked end of chain and linked after prev (0: none).
  auto alloc(std::uint32_t prev) -> result<std::uint32_t> {
    for (std::uint32_t i = 0; i < n_clusters; ++i) {
      auto const c = 2 + (next_free - 2 + i) % n_clusters;
      auto       v = get(c);
      if (not v) {
        return v;
      }
      if (*v == 0) {
        if (auto r = set(c, end_mark()); not r) {
          return std::unexpected(r.error());
        }
        if (prev != 0) {
          if (auto r = set(prev, c); not r) {
            return std::unexpected(r.error());
          }
        }
        next_free = c + 1 < n_clusters + 2 ? c + 1 : 2;
        return c;
      }
    }
    return std::unexpected(Error::full);
  }

  auto free_chain(std::uint32_t c) -> result<> {
    for (std::uint32_t n = 0; c != detail::eoc; ++n) {
      if (not valid(c) || n > n_clusters) { // n: a loop in the chain
        return std::unexpected(Error::corrupt);
      }
      auto nx = next(c);
      if (not nx) {
        return std::unexpected(nx.error());
      }
      if (auto r = set(c, 0); not r) {
        return r;
      }
      c = *nx;
    }
    return {};
  }

  auto zero_cluster(std::uint32_t c) -> result<> {
    for (std::uint32_t s = 0; s < spc; ++s) {
      if (auto r = take(cluster_lba(c) + s); not r) {
        return r;
      }
      win.fill(std::byte{0});
      dirty = true;
    }
    return {};
  }

  // The sector holding entry idx of directory dir (0: the FAT12/16 root),
  // or nullopt past its end.
  auto entry_lba(std::uint32_t dir, std::uint32_t idx) -> result<std::optional<std::uint32_t>> {
    constexpr std::uint32_t per_sector = detail::sector / 32;
    if (dir == 0) {
      if (idx >= root_entries) {
        return std::nullopt;
      }
      return root_lba + idx / per_sector;
    }
    auto const per_cluster = spc * per_sector;
    auto       c           = dir;
    for (std::uint32_t hop = idx / per_cluster; hop > 0; --hop) {
      auto n = next(c);
      if (not n) {
        return std::unexpected(n.error());
      }
      if (*n == detail::eoc) {
        return std::nullopt;
      }
      c = *n;
    }
    return cluster_lba(c) + (idx % per_cluster) / per_sector;
  }

  // The next 8.3 entry from idx on (skipping free, volume label and LFN
  // entries, gathering the LFN), or nullopt at the end of the directory.
  // idx ends past the entry returned.
  auto read_entry(std::uint32_t dir, std::uint32_t &idx) -> result<std::optional<found>> {
    lfn_state l{};
    for (;; ++idx) {
      auto lba = entry_lba(dir, idx);
      if (not lba) {
        return std::unexpected(lba.error());
      }
      if (not *lba) {
        return std::nullopt;
      }
      if (auto r = load(**lba); not r) {
        return std::unexpected(r.error());
      }
      auto const  off = static_cast<std::uint16_t>((idx % (detail::sector / 32)) * 32);
      auto const *e   = &win[off];
      auto const  b0  = std::to_integer<unsigned>(e[0]);
      if (b0 == 0) {
        return std::nullopt;
      }
      auto const a = std::to_integer<std::uint8_t>(e[11]);
      if (b0 == 0xE5) {
        l.seq = 0;
        continue;
      }
      if ((a & 0x3FU) == attr::lfn) {
        gather(l, e, idx);
        continue;
      }
      if ((a & attr::volume_id) != 0) {
        l.seq = 0;
        continue;
      }
      found f{};
      f.dir          = dir;
      f.idx          = idx;
      f.lba          = **lba;
      f.off          = off;
      f.e.attributes = a;
      f.e.size       = detail::ld32(e + 28);
      f.e.cluster    = std::uint32_t{detail::ld16(e + 20)} << 16U | detail::ld16(e + 26);
      f.e.modified   = detail::from_fat(detail::ld16(e + 24), detail::ld16(e + 22));
      if (bits != 32) {
        f.e.cluster &= 0xFFFFU;
      }
      if (l.seq == 1 && l.sum == detail::lfn_checksum(e)) {
        f.e.buf       = l.buf;
        f.e.len       = l.len;
        f.first_idx   = l.first;
      } else {
        detail::sfn_name(e, f.e);
        f.first_idx = idx;
      }
      ++idx;
      return f;
    }
  }

  static void gather(lfn_state &l, std::byte const *e, std::uint32_t idx) {
    auto const ord = std::to_integer<std::uint8_t>(e[0]);
    auto const n   = static_cast<std::uint8_t>(ord & 0x1FU);
    auto const sum = std::to_integer<std::uint8_t>(e[13]);
    if ((ord & 0x40U) != 0) {
      if (n == 0 || n > 20) {
        l.seq = 0;
        return;
      }
      l     = lfn_state{};
      l.first = idx;
      l.sum = sum;
      l.len = std::min<std::size_t>(n * 13U, 255); // shorter if a piece ends in 0
    } else if (l.seq == 0 || n != l.seq - 1 || sum != l.sum) {
      l.seq = 0;
      return;
    }
    l.seq = n;
    constexpr std::array<std::uint8_t, 13> at{1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
    for (std::size_t i = 0; i < at.size(); ++i) {
      auto const ch  = detail::ld16(e + at[i]);
      auto const pos = (n - 1U) * 13U + i;
      if (ch == 0x0000 || ch == 0xFFFF) {
        l.len = std::min<std::size_t>(l.len, pos);
        break;
      }
      if (pos < 255) {
        l.buf[pos] = ch < 0x80 ? static_cast<char>(ch) : '?';
      }
    }
  }

  auto find_in(std::uint32_t dir, std::string_view name) -> result<found> {
    for (std::uint32_t idx = 0;;) {
      auto f = read_entry(dir, idx);
      if (not f) {
        return std::unexpected(f.error());
      }
      if (not *f) {
        return std::unexpected(Error::not_found);
      }
      auto const sfn = [&] {
        entry s{};
        detail::sfn_name(&win[(**f).off], s);
        return s;
      }();
      if (detail::iequal((**f).e.name(), name) || detail::iequal(sfn.name(), name)) {
        return **f;
      }
    }
  }

  auto find(std::string_view path) -> result<found> {
    found cur{};
    cur.root = true;
    while (!path.empty()) {
      auto const s    = path.find('/');
      auto const part = path.substr(0, s);
      path            = s == std::string_view::npos ? std::string_view{} : path.substr(s + 1);
      if (part.empty()) {
        continue;
      }
      if (not cur.root && not cur.e.is_dir()) {
        return std::unexpected(Error::not_dir);
      }
      auto n = find_in(cur.root ? root_start() : dir_of(cur.e.cluster), part);
      if (not n) {
        return n;
      }
      cur = *n;
    }
    return cur;
  }

  void write_sfn(std::byte *e, std::array<char, 11> const &name, std::uint8_t a,
                 std::uint32_t clus, std::uint32_t size) const {
    auto const now  = clock.now();
    auto const date = detail::fat_date(now);
    auto const time = detail::fat_time(now);
    std::fill_n(e, 32, std::byte{0});
    for (std::size_t i = 0; i < 11; ++i) {
      e[i] = std::byte(static_cast<unsigned char>(name[i]));
    }
    e[11] = std::byte{a};
    e[13] = std::byte((now.second & 1U) * 100U); // created, 10 ms units past time
    detail::st16(e + 14, time);                  // created
    detail::st16(e + 16, date);
    detail::st16(e + 18, date); // accessed
    detail::st16(e + 20, clus >> 16U);
    detail::st16(e + 22, time); // written
    detail::st16(e + 24, date);
    detail::st16(e + 26, clus & 0xFFFFU);
    detail::st32(e + 28, size);
  }

  // A new 8.3 entry in the directory at parent.
  auto create(std::string_view parent, std::string_view leaf, std::uint8_t a,
              std::uint32_t clus) -> result<> {
    auto const sfn = detail::to_83(leaf);
    if (not sfn) {
      return std::unexpected(Error::invalid_name);
    }
    auto p = find(parent);
    if (not p) {
      return std::unexpected(p.error());
    }
    if (not p->root && not p->e.is_dir()) {
      return std::unexpected(Error::not_dir);
    }
    auto const dir = p->root ? root_start() : dir_of(p->e.cluster);
    if (auto t = find_in(dir, leaf); t) {
      return std::unexpected(Error::exists);
    } else if (t.error() != Error::not_found) {
      return std::unexpected(t.error());
    }
    // The first free entry, growing the directory when there is none.
    for (std::uint32_t idx = 0;; ++idx) {
      auto lba = entry_lba(dir, idx);
      if (not lba) {
        return std::unexpected(lba.error());
      }
      if (not *lba) {
        if (dir == 0) {
          return std::unexpected(Error::full);
        }
        auto last = dir;
        for (;;) {
          auto n = next(last);
          if (not n) {
            return std::unexpected(n.error());
          }
          if (*n == detail::eoc) {
            break;
          }
          last = *n;
        }
        auto c = alloc(last);
        if (not c) {
          return std::unexpected(c.error());
        }
        if (auto r = zero_cluster(*c); not r) {
          return r;
        }
        lba = entry_lba(dir, idx);
        if (not lba || not *lba) {
          return std::unexpected(Error::corrupt);
        }
      }
      if (auto r = load(**lba); not r) {
        return r;
      }
      auto *e  = &win[(idx % (detail::sector / 32)) * 32];
      auto  b0 = std::to_integer<unsigned>(e[0]);
      if (b0 == 0 || b0 == 0xE5) {
        write_sfn(e, *sfn, a, clus, 0);
        dirty = true;
        return flush();
      }
    }
  }

  // Marks entries [from, to) of dir free.
  auto drop_entries(std::uint32_t dir, std::uint32_t from, std::uint32_t to) -> result<> {
    for (auto idx = from; idx < to; ++idx) {
      auto lba = entry_lba(dir, idx);
      if (not lba || not *lba) {
        return std::unexpected(lba ? Error::corrupt : lba.error());
      }
      if (auto r = load(**lba); not r) {
        return r;
      }
      win[(idx % (detail::sector / 32)) * 32] = std::byte{0xE5};
      dirty                                   = true;
    }
    return {};
  }

  [[no_unique_address]] Dev               dev;
  [[no_unique_address]] Clock             clock;
  hal::milliseconds                       timeout;
  alignas(4) std::array<std::byte, detail::sector> win{};
  std::uint32_t win_lba      = detail::no_sector;
  bool          dirty        = false;
  bool          hinted       = false;
  std::uint8_t  spc          = 1;
  std::uint8_t  n_fats       = 0;
  unsigned      bits         = 0;
  std::uint16_t root_entries = 0;
  std::uint32_t fat_size     = 0;
  std::uint32_t fat_lba      = 0;
  std::uint32_t root_lba     = 0;
  std::uint32_t data_lba     = 0;
  std::uint32_t root_clus    = 0;
  std::uint32_t n_clusters   = 0;
  std::uint32_t fsinfo_lba   = 0;
  std::uint32_t next_free    = 2;
};

/// An open file. Its size goes into the directory entry on sync() or
/// close(); the volume must outlive it.
template <typename Vol>
class file {
public:
  /// Up to out.size() bytes from the position; fewer at the end.
  auto read(std::span<std::byte> out) -> result<std::size_t> {
    auto const n = static_cast<std::size_t>(std::min<std::uint64_t>(out.size(), size_ - pos));
    for (std::size_t done = 0; done < n;) {
      auto lba = sector_at(false);
      if (not lba) {
        return std::unexpected(lba.error());
      }
      if (auto r = v->load(*lba); not r) {
        return std::unexpected(r.error());
      }
      auto const off = pos % detail::sector;
      auto const k   = std::min<std::size_t>(detail::sector - off, n - done);
      std::copy_n(&v->win[off], k, out.data() + done);
      done += k;
      pos += static_cast<std::uint32_t>(k);
    }
    return n;
  }

  /// All of in at the position, growing the file; Error::full when the
  /// volume (or the 4 GiB limit) runs out, with what fit written.
  auto write(std::span<std::byte const> in) -> result<std::size_t> {
    if (not writable) {
      return std::unexpected(Error::denied);
    }
    if (std::uint64_t{pos} + in.size() > 0xFFFF'FFFFU) {
      return std::unexpected(Error::full);
    }
    for (std::size_t done = 0; done < in.size();) {
      auto lba = sector_at(true);
      if (not lba) {
        return std::unexpected(lba.error());
      }
      auto const off = pos % detail::sector;
      auto const k   = std::min<std::size_t>(detail::sector - off, in.size() - done);
      // A whole sector, or one past the end, needs no read first.
      auto const fresh = (off == 0 && (k == detail::sector || pos >= size_));
      if (auto r = fresh ? v->take(*lba) : v->load(*lba); not r) {
        return std::unexpected(r.error());
      }
      if (fresh && k < detail::sector) {
        v->win.fill(std::byte{0});
      }
      std::copy_n(in.data() + done, k, &v->win[off]);
      v->dirty = true;
      done += k;
      pos += static_cast<std::uint32_t>(k);
      size_ = std::max(size_, pos);
      dirty = true;
    }
    return in.size();
  }

  /// To byte p, at most the size.
  auto seek(std::uint32_t p) -> result<> {
    pos = std::min(p, size_);
    return {};
  }

  [[nodiscard]] auto size() const -> std::uint32_t { return size_; }
  [[nodiscard]] auto tell() const -> std::uint32_t { return pos; }

  /// Data, then the entry's size and first cluster, to the device.
  auto sync() -> result<> {
    if (dirty) {
      if (auto r = v->flush(); not r) { // data and FAT before the entry
        return r;
      }
      if (auto r = v->load(entry_lba); not r) {
        return r;
      }
      auto *e = &v->win[entry_off];
      detail::st16(e + 20, first >> 16U);
      detail::st16(e + 26, first & 0xFFFFU);
      detail::st32(e + 28, size_);
      auto const now  = v->clock.now();
      auto const date = detail::fat_date(now);
      detail::st16(e + 18, date); // accessed
      detail::st16(e + 22, detail::fat_time(now)); // written
      detail::st16(e + 24, date);
      e[11] |= std::byte{attr::archive};
      v->dirty = true;
      dirty    = false;
    }
    return v->flush();
  }

  auto close() -> result<> { return sync(); }

private:
  friend Vol;

  file(Vol &vol, std::uint32_t lba, std::uint16_t off, std::uint32_t clus,
       std::uint32_t sz, bool w)
    : v{&vol}, entry_lba{lba}, entry_off{off}, first{clus}, size_{sz}, writable{w} {}

  // The sector holding byte pos; grow lets it add clusters at the end.
  auto sector_at(bool grow) -> result<std::uint32_t> {
    auto const cb   = v->cluster_bytes();
    auto const want = pos / cb;
    if (first == 0) {
      if (not grow) {
        return std::unexpected(Error::corrupt); // size > 0 with no cluster
      }
      auto c = v->alloc(0);
      if (not c) {
        return std::unexpected(c.error());
      }
      first = *c;
      dirty = true;
    }
    if (cache_clus == 0 || want < cache_idx) {
      cache_clus = first;
      cache_idx  = 0;
    }
    while (cache_idx < want) {
      auto n = v->next(cache_clus);
      if (not n) {
        return std::unexpected(n.error());
      }
      if (*n == detail::eoc) {
        if (not grow) {
          return std::unexpected(Error::corrupt); // chain shorter than the size
        }
        n = v->alloc(cache_clus);
        if (not n) {
          return std::unexpected(n.error());
        }
      }
      cache_clus = *n;
      ++cache_idx;
    }
    return v->cluster_lba(cache_clus) + (pos % cb) / detail::sector;
  }

  Vol          *v;
  std::uint32_t entry_lba;
  std::uint16_t entry_off;
  std::uint32_t first;
  std::uint32_t size_;
  std::uint32_t pos        = 0;
  std::uint32_t cache_clus = 0; // the cluster of index cache_idx in the chain
  std::uint32_t cache_idx  = 0;
  bool          writable;
  bool          dirty = false;
};

/// The entries of a directory, without "." and "..".
template <typename Vol>
class dir_reader {
public:
  /// The next entry, or nullopt at the end.
  auto next() -> result<std::optional<entry>> {
    for (;;) {
      auto f = v->read_entry(dir, idx);
      if (not f) {
        return std::unexpected(f.error());
      }
      if (not *f) {
        return std::nullopt;
      }
      auto const n = (**f).e.name();
      if (n != "." && n != "..") {
        return (**f).e;
      }
    }
  }

private:
  friend Vol;
  dir_reader(Vol &vol, std::uint32_t d) : v{&vol}, dir{d} {}

  Vol          *v;
  std::uint32_t dir;
  std::uint32_t idx = 0;
};

/// Formats the whole device: an MBR with one partition at 1 MiB, FAT16
/// below 512 MiB, FAT32 above (cluster sizes from Microsoft's fatgen103).
/// Everything on it is lost.
template <hal::block_device Dev>
auto format(Dev const &dev,
            hal::milliseconds t = 1000U * mp_units::si::unit_symbols::ms)
  -> result<> {
  constexpr std::uint32_t start = 2048;
  auto const              disk  = dev.block_count();
  if (disk <= start + 8400) {
    return std::unexpected(Error::too_small);
  }
  auto const size  = disk - start;
  bool const fat32 = size >= 1'048'576;
  std::uint8_t spc = 0;
  if (fat32) {
    spc = size <= 16'777'216 ? 8 : size <= 33'554'432 ? 16 : size <= 67'108'864 ? 32 : 64;
  } else {
    spc = size <= 32'680 ? 2 : size <= 262'144 ? 4 : size <= 524'288 ? 8 : 16;
  }
  std::uint16_t const rsvd      = fat32 ? 32 : 1;
  std::uint16_t const root_ents = fat32 ? 0 : 512;
  std::uint32_t const root_secs = root_ents * 32U / detail::sector;
  // fatgen103's FAT size, which may be a little more than needed.
  auto const tmp1 = size - (rsvd + root_secs);
  auto       tmp2 = 256U * spc + 2U;
  if (fat32) {
    tmp2 /= 2;
  }
  auto const fat_sz   = (tmp1 + tmp2 - 1) / tmp2;
  auto const clusters = (size - rsvd - root_secs - 2 * fat_sz) / spc;
  if (fat32 ? clusters < 65'525 : clusters < 4'085 || clusters >= 65'525) {
    return std::unexpected(Error::too_small);
  }

  std::array<std::byte, detail::sector> b{};
  auto const write = [&](std::uint32_t lba) -> result<> {
    if (not dev.write(lba, b, t)) {
      return std::unexpected(Error::io);
    }
    return {};
  };

  // MBR.
  b.fill(std::byte{0});
  auto *p = &b[446];
  p[1]    = std::byte{0xFE}; // CHS unused: LBA only
  p[2]    = std::byte{0xFF};
  p[3]    = std::byte{0xFF};
  p[4]    = std::byte{fat32 ? std::uint8_t{0x0C} : std::uint8_t{0x0E}};
  p[5]    = std::byte{0xFE};
  p[6]    = std::byte{0xFF};
  p[7]    = std::byte{0xFF};
  detail::st32(p + 8, start);
  detail::st32(p + 12, size);
  b[510] = std::byte{0x55};
  b[511] = std::byte{0xAA};
  if (auto r = write(0); not r) {
    return r;
  }

  // Boot sector.
  b.fill(std::byte{0});
  constexpr std::string_view oem = "MSWIN4.1";
  b[0] = std::byte{0xEB};
  b[1] = std::byte{fat32 ? std::uint8_t{0x58} : std::uint8_t{0x3C}};
  b[2] = std::byte{0x90};
  std::ranges::transform(oem, &b[3], [](char c) { return std::byte(c); });
  detail::st16(&b[11], detail::sector);
  b[13] = std::byte{spc};
  detail::st16(&b[14], rsvd);
  b[16] = std::byte{2};
  detail::st16(&b[17], root_ents);
  b[21] = std::byte{0xF8};
  detail::st16(&b[24], 63);
  detail::st16(&b[26], 255);
  detail::st32(&b[28], start);
  detail::st32(&b[32], size);
  auto const tail = [&](std::size_t at, std::string_view fs) {
    b[at]     = std::byte{0x80};
    b[at + 2] = std::byte{0x29};
    detail::st32(&b[at + 3], 0x2026'0000U ^ size); // volume serial
    std::ranges::transform(std::string_view{"NO NAME    "}, &b[at + 7],
                           [](char c) { return std::byte(c); });
    std::ranges::transform(fs, &b[at + 18], [](char c) { return std::byte(c); });
  };
  if (fat32) {
    detail::st32(&b[36], fat_sz);
    detail::st32(&b[44], 2); // root cluster
    detail::st16(&b[48], 1); // FSInfo
    detail::st16(&b[50], 6); // backup boot sector
    tail(64, "FAT32   ");
  } else {
    detail::st16(&b[22], fat_sz);
    tail(36, "FAT16   ");
  }
  b[510] = std::byte{0x55};
  b[511] = std::byte{0xAA};
  if (auto r = write(start); not r) {
    return r;
  }
  if (fat32) {
    if (auto r = write(start + 6); not r) {
      return r;
    }
    b.fill(std::byte{0});
    detail::st32(&b[0], 0x4161'5252U);
    detail::st32(&b[484], 0x6141'7272U);
    detail::st32(&b[488], 0xFFFF'FFFFU); // free count unknown
    detail::st32(&b[492], 0xFFFF'FFFFU);
    detail::st32(&b[508], 0xAA55'0000U);
    if (auto r = write(start + 1); not r) {
      return r;
    }
    if (auto r = write(start + 7); not r) {
      return r;
    }
  }

  // Both FATs and the root directory zeroed, then the reserved entries.
  b.fill(std::byte{0});
  auto const fat_lba   = start + rsvd;
  auto const zero_from = fat_lba;
  auto const zero_to   = fat_lba + 2 * fat_sz + (fat32 ? spc : root_secs);
  for (auto lba = zero_from; lba < zero_to; ++lba) {
    if (auto r = write(lba); not r) {
      return r;
    }
  }
  if (fat32) {
    detail::st32(&b[0], 0x0FFF'FFF8U);
    detail::st32(&b[4], 0x0FFF'FFFFU);
    detail::st32(&b[8], 0x0FFF'FFFFU); // the root directory's one cluster
  } else {
    detail::st32(&b[0], 0xFFFF'FFF8U);
  }
  for (std::uint32_t k = 0; k < 2; ++k) {
    if (auto r = write(fat_lba + k * fat_sz); not r) {
      return r;
    }
  }
  return {};
}

} // namespace erworks::fatfs
