#pragma once

// Test helpers for fatfs/: a sparse RAM block device (blocks never written read
// as zeros, so a >512 MiB volume is cheap), image files in and out, and
// whole-file read/write.
#include <fatfs/fatfs.hpp>

#include "clock.hpp"

#include <hal/sender.hpp>

#include <async/just.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace fatfs = erworks::fatfs;
namespace hal   = erworks::hal;

namespace {
using block = std::array<std::byte, hal::block_size>;

struct disk {
  std::unordered_map<std::uint32_t, block> blocks;
  std::uint32_t                            count;
  std::uint32_t                            writes = 0;
};

struct ram {
  std::shared_ptr<disk> d;

  [[nodiscard]] auto init() const -> async::sender auto {
    return async::just();
  }

  [[nodiscard]] auto block_count() const -> std::uint32_t {
    return d->count;
  }

  [[nodiscard]] auto read(std::uint32_t lba, std::span<std::byte> out) const
    -> async::sender auto {
    return hal::result_of([d = d, lba, out]() -> hal::result<> {
      for (std::size_t i = 0; i < out.size() / hal::block_size; ++i) {
        auto const it = d->blocks.find(lba + static_cast<std::uint32_t>(i));
        auto      *o  = out.data() + i * hal::block_size;
        if (it == d->blocks.end()) {
          std::fill_n(o, hal::block_size, std::byte{0});
        } else {
          std::ranges::copy(it->second, o);
        }
      }
      return {};
    });
  }

  [[nodiscard]] auto write(std::uint32_t              lba,
                           std::span<std::byte const> in) const -> async::sender
    auto {
    return hal::result_of([d = d, lba, in]() -> hal::result<> {
      if (lba + in.size() / hal::block_size > d->count) {
        return std::unexpected(hal::Error::bus);
      }
      for (std::size_t i = 0; i < in.size() / hal::block_size; ++i) {
        block b{};
        std::copy_n(in.data() + i * hal::block_size, hal::block_size,
                    b.begin());
        d->blocks[lba + static_cast<std::uint32_t>(i)] = b;
        ++d->writes;
      }
      return {};
    });
  }

  // Test access to a byte.
  [[nodiscard]] auto at(std::uint32_t lba, std::size_t off) const
    -> std::byte & {
    return d->blocks[lba][off];
  }
};

static_assert(hal::block_device<ram>);

auto make(std::uint32_t blocks) -> ram {
  return ram{std::make_shared<disk>(disk{{}, blocks})};
}

auto pattern(std::size_t n, unsigned seed = 1) -> std::vector<std::byte> {
  std::vector<std::byte> v(n);
  std::uint32_t          x = seed;
  for (auto &b : v) {
    x = x * 1'103'515'245U + 12345U;
    b = std::byte(x >> 24U);
  }
  return v;
}

auto read_all(auto &v, std::string_view path) -> std::vector<std::byte> {
  auto f = v.open(path, fatfs::mode::read);
  if (not f) {
    return {};
  }
  std::vector<std::byte> out(f->size());
  auto                   n = f->read(out);
  out.resize(n ? *n : 0);
  return out;
}

auto write_all(auto                      &v,
               std::string_view           path,
               std::span<std::byte const> data,
               fatfs::mode m = fatfs::mode::write) -> fatfs::result<> {
  auto f = v.open(path, m);
  if (not f) {
    return std::unexpected(f.error());
  }
  if (auto r = f->write(data); not r) {
    return std::unexpected(r.error());
  }
  return f->close();
}

auto names(auto &v, std::string_view path) -> std::vector<std::string> {
  std::vector<std::string> out;
  auto                     d = v.open_dir(path);
  if (not d) {
    return out;
  }
  for (auto e = d->next(); e && *e; e = d->next()) {
    out.emplace_back((**e).name());
  }
  return out;
}

inline auto
  st16(ram const &r, std::uint32_t lba, std::size_t off, std::uint32_t v) {
  r.at(lba, off)     = std::byte(v & 0xFFU);
  r.at(lba, off + 1) = std::byte(v >> 8U);
}

constexpr std::uint32_t mib  = 2048; // blocks
constexpr std::uint32_t part = 2048; // where format puts the volume

// An image file as a disk; all-zero blocks are left out.
inline auto load(std::string const &path) -> ram {
  std::ifstream in{path, std::ios::binary};
  in.seekg(0, std::ios::end);
  auto const n = static_cast<std::uint32_t>(in.tellg() / hal::block_size);
  in.seekg(0);
  auto const d = make(n);
  block      b{};
  for (std::uint32_t lba = 0; lba < n; ++lba) {
    in.read(reinterpret_cast<char *>(b.data()), b.size());
    if (std::ranges::any_of(b, [](std::byte x) {
          return x != std::byte{0};
        })) {
      d.d->blocks[lba] = b;
    }
  }
  return d;
}

// Blocks [from, from + count) of a disk as an image file (sparse where zero).
inline void save(ram const         &d,
                 std::string const &path,
                 std::uint32_t      from,
                 std::uint32_t      count) {
  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  for (auto const &[lba, b] : d.d->blocks) {
    if (lba >= from && lba < from + count) {
      out.seekp(static_cast<std::streamoff>(lba - from) * hal::block_size);
      out.write(reinterpret_cast<char const *>(b.data()), b.size());
    }
  }
  if (count > 0 &&
      not d.d->blocks.contains(from + count - 1)) { // the full length
    out.seekp(static_cast<std::streamoff>(count) * hal::block_size - 1);
    out.put(0);
  }
}
} // namespace
