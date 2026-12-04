// Host tests of fat/: format, files, directories, remount, FAT12 packing,
// long names read, corrupt volumes. The disk is a sparse RAM block device:
// blocks never written read as zeros, so a >512 MiB FAT32 volume is cheap.
#include <fat/fat.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace fat = erworks::fat;
namespace hal = erworks::hal;

namespace {
using block = std::array<std::byte, hal::block_size>;

struct disk {
  std::unordered_map<std::uint32_t, block> blocks;
  std::uint32_t                            count;
  std::uint32_t                            writes = 0;
};

struct ram {
  std::shared_ptr<disk> d;

  [[nodiscard]] auto init(hal::milliseconds) const -> hal::result<> { return {}; }
  [[nodiscard]] auto block_count() const -> std::uint32_t { return d->count; }
  [[nodiscard]] auto read(std::uint32_t lba, std::span<std::byte> out, hal::milliseconds) const
    -> hal::result<> {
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
  }
  [[nodiscard]] auto write(std::uint32_t lba, std::span<std::byte const> in,
                           hal::milliseconds) const -> hal::result<> {
    if (lba + in.size() / hal::block_size > d->count) {
      return std::unexpected(hal::Error::bus);
    }
    for (std::size_t i = 0; i < in.size() / hal::block_size; ++i) {
      block b{};
      std::copy_n(in.data() + i * hal::block_size, hal::block_size, b.begin());
      d->blocks[lba + static_cast<std::uint32_t>(i)] = b;
      ++d->writes;
    }
    return {};
  }
  // Test access to a byte.
  [[nodiscard]] auto at(std::uint32_t lba, std::size_t off) const -> std::byte & {
    return d->blocks[lba][off];
  }
};
static_assert(hal::block_device<ram>);

auto make(std::uint32_t blocks) -> ram { return ram{std::make_shared<disk>(disk{{}, blocks})}; }

auto pattern(std::size_t n, unsigned seed = 1) -> std::vector<std::byte> {
  std::vector<std::byte> v(n);
  std::uint32_t          x = seed;
  for (auto &b : v) {
    x = x * 1'103'515'245U + 12'345U;
    b = std::byte(x >> 24U);
  }
  return v;
}

auto read_all(fat::volume<ram> &v, std::string_view path) -> std::vector<std::byte> {
  auto f = v.open(path, fat::mode::read);
  if (not f) {
    return {};
  }
  std::vector<std::byte> out(f->size());
  auto                   n = f->read(out);
  out.resize(n ? *n : 0);
  return out;
}

auto write_all(fat::volume<ram> &v, std::string_view path, std::span<std::byte const> data,
               fat::mode m = fat::mode::write) -> fat::result<> {
  auto f = v.open(path, m);
  if (not f) {
    return std::unexpected(f.error());
  }
  if (auto r = f->write(data); not r) {
    return std::unexpected(r.error());
  }
  return f->close();
}

auto names(fat::volume<ram> &v, std::string_view path) -> std::vector<std::string> {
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

auto st16(ram const &r, std::uint32_t lba, std::size_t off, std::uint32_t v) {
  r.at(lba, off)     = std::byte(v & 0xFFU);
  r.at(lba, off + 1) = std::byte(v >> 8U);
}

constexpr std::uint32_t mib = 2048; // blocks
constexpr std::uint32_t part = 2048; // where format puts the volume

static_assert(fat::detail::to_83("readme.txt") ==
              std::array<char, 11>{'R', 'E', 'A', 'D', 'M', 'E', ' ', ' ', 'T', 'X', 'T'});
static_assert(not fat::detail::to_83("toolongname.txt"));
static_assert(not fat::detail::to_83("a.b.c"));
static_assert(not fat::detail::to_83("a.text"));
static_assert(not fat::detail::to_83(".x"));
static_assert(not fat::detail::to_83("a b"));
} // namespace

auto main() -> int {
  using boost::ut::expect;
  using boost::ut::operator""_test;

  "format FAT16, write, read, seek, remount"_test = [] {
    auto const d = make(16 * mib);
    expect(fat::format(d).has_value());
    {
      fat::volume<ram> v{d};
      expect(v.mount().has_value());
      expect(v.type() == 16U);
      auto const data = pattern(3000);
      expect(write_all(v, "/a.txt", data).has_value());
      expect(read_all(v, "A.TXT") == data);
      auto f = v.open("a.txt", fat::mode::read);
      expect(f.has_value() and f->size() == 3000U);
      expect(f->seek(1500).has_value());
      std::array<std::byte, 700> part_buf{};
      auto n = f->read(part_buf);
      expect(n.has_value() and *n == 700U);
      expect(std::ranges::equal(part_buf, std::span{data}.subspan(1500, 700)));
      expect(f->seek(5000).has_value() and f->tell() == 3000U);
      n = f->read(part_buf);
      expect(n.has_value() and *n == 0U);
      expect(not f->write(part_buf).has_value()); // opened for reading
    }
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(read_all(v, "/A.TXT") == pattern(3000));
    expect(names(v, "/") == std::vector<std::string>{"A.TXT"});
  };

  "append, update, truncate"_test = [] {
    auto const d = make(16 * mib);
    expect(fat::format(d).has_value());
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    auto const a = pattern(1000, 1);
    auto const b = pattern(2000, 2);
    expect(write_all(v, "f.bin", a, fat::mode::append).has_value()); // creates
    expect(write_all(v, "f.bin", b, fat::mode::append).has_value());
    auto ab = a;
    ab.insert(ab.end(), b.begin(), b.end());
    expect(read_all(v, "f.bin") == ab);
    {
      auto f = v.open("f.bin", fat::mode::update);
      expect(f.has_value());
      auto const p = pattern(10, 3);
      expect(f->seek(995).has_value() and f->write(p).has_value() and f->close().has_value());
      std::ranges::copy(p, ab.begin() + 995);
    }
    expect(read_all(v, "f.bin") == ab);
    expect(write_all(v, "f.bin", pattern(10, 4)).has_value()); // write cuts it
    expect(read_all(v, "f.bin") == pattern(10, 4));
    expect(v.open("nope.bin", fat::mode::read).error() == fat::Error::not_found);
    expect(v.open("nope.bin", fat::mode::update).error() == fat::Error::not_found);
  };

  "directories"_test = [] {
    auto const d = make(16 * mib);
    expect(fat::format(d).has_value());
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(v.mkdir("/logs").has_value());
    expect(v.mkdir("/logs").error() == fat::Error::exists);
    expect(v.mkdir("/logs/old").has_value());
    expect(write_all(v, "/logs/old/x.bin", pattern(5000)).has_value());
    expect(write_all(v, "/logs/y.bin", pattern(10)).has_value());
    expect(names(v, "/LOGS") == std::vector<std::string>{"OLD", "Y.BIN"});
    expect(read_all(v, "/logs/old/x.bin") == pattern(5000));
    expect(v.stat("/logs").has_value() and v.stat("/logs")->is_dir());
    expect(v.open("/logs", fat::mode::read).error() == fat::Error::is_dir);
    expect(v.open("/logs/y.bin/z", fat::mode::read).error() == fat::Error::not_dir);
    expect(v.open_dir("/logs/y.bin").error() == fat::Error::not_dir);
    expect(v.remove("/logs/old").error() == fat::Error::not_empty);
    expect(v.remove("/logs/old/x.bin").has_value());
    expect(v.remove("/logs/old").has_value());
    expect(names(v, "/logs") == std::vector<std::string>{"Y.BIN"});
    expect(v.rename("/logs/y.bin", "z.dat").has_value());
    expect(v.rename("/logs/z.dat", "bad name").error() == fat::Error::invalid_name);
    expect(names(v, "/logs") == std::vector<std::string>{"Z.DAT"});
    expect(read_all(v, "/logs/z.dat") == pattern(10));
    expect(write_all(v, "/logs/w.dat", {}).has_value());
    expect(v.rename("/logs/w.dat", "z.dat").error() == fat::Error::exists);
    expect(v.open("/toolongname.txt", fat::mode::write).error() == fat::Error::invalid_name);
    expect(v.open("/nodir/a.txt", fat::mode::write).error() == fat::Error::not_found);
  };

  "the fixed FAT16 root holds 512 entries"_test = [] {
    auto const d = make(16 * mib);
    expect(fat::format(d).has_value());
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    for (int i = 0; i < 512; ++i) {
      expect(write_all(v, "F" + std::to_string(i), {}).has_value()) << i;
    }
    expect(write_all(v, "F512", {}).error() == fat::Error::full);
    expect(v.remove("F7").has_value());
    expect(write_all(v, "G", {}).has_value()); // reuses the freed entry
    expect(names(v, "/")[7] == "G");
  };

  "fill the volume, free it, fill again"_test = [] {
    auto const d = make(5 * mib); // 8192 blocks after the MBR gap: under FAT16's 8400
    expect(fat::format(d).error() == fat::Error::too_small);
    auto const e = make(8 * mib);
    expect(fat::format(e).has_value());
    fat::volume<ram> v{e};
    expect(v.mount().has_value());
    auto const capacity = std::uint64_t{v.clusters()} * v.cluster_bytes();
    auto const chunk    = pattern(64 * 1024);
    std::uint64_t written = 0;
    {
      auto f = v.open("big", fat::mode::write);
      expect(f.has_value());
      for (;;) {
        auto r = f->write(chunk);
        if (not r) {
          expect(r.error() == fat::Error::full);
          break;
        }
        written += chunk.size();
      }
      written = f->size();
      expect(f->close().has_value());
    }
    // All of the data area but the root's: FAT16 keeps no cluster for it.
    expect(written == capacity) << written << capacity;
    expect(write_all(v, "more", pattern(1)).error() == fat::Error::full);
    expect(v.remove("big").has_value());
    expect(write_all(v, "more", pattern(100'000)).has_value());
    expect(read_all(v, "more") == pattern(100'000));
  };

  "FAT32: a root that grows, chains across FAT sectors"_test = [] {
    auto const d = make(520 * mib); // over 512 MiB: FAT32, 4 KiB clusters
    expect(fat::format(d).has_value());
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(v.type() == 32U and v.cluster_bytes() == 4096U);
    // 128 entries per 4 KiB cluster: 200 files take a second root cluster.
    for (int i = 0; i < 200; ++i) {
      expect(write_all(v, "N" + std::to_string(i), pattern(10, static_cast<unsigned>(i))).has_value());
    }
    expect(names(v, "/").size() == 200U);
    expect(read_all(v, "N199") == pattern(10, 199));
    // 128 FAT32 entries per FAT sector: 600 KiB is 150 clusters.
    auto const big = pattern(600 * 1024);
    expect(write_all(v, "/big.bin", big).has_value());
    expect(v.mkdir("/sub").has_value());
    expect(write_all(v, "/sub/in.bin", pattern(10)).has_value());
    fat::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(read_all(w, "/big.bin") == big);
    expect(read_all(w, "/sub/in.bin") == pattern(10));
    // FSInfo's free count is marked unknown after the first change.
    expect(d.at(part + 1, 488) == std::byte{0xFF});
  };

  "FAT12: a hand-made floppy, chain packing"_test = [] {
    auto const d = make(2880);
    // 1.44 MB floppy BPB at block 0, no MBR.
    auto const b = [&](std::size_t off, unsigned v) { d.at(0, off) = std::byte(v); };
    b(0, 0xEB);
    b(1, 0x3C);
    b(2, 0x90);
    st16(d, 0, 11, 512);
    b(13, 1);    // sectors per cluster
    st16(d, 0, 14, 1); // reserved
    b(16, 2);    // FATs
    st16(d, 0, 17, 224);
    st16(d, 0, 19, 2880);
    b(21, 0xF0);
    st16(d, 0, 22, 9);
    b(510, 0x55);
    b(511, 0xAA);
    d.at(1, 0) = std::byte{0xF0}; // FAT entries 0 and 1
    d.at(1, 1) = std::byte{0xFF};
    d.at(1, 2) = std::byte{0xFF};
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(v.type() == 12U);
    expect(write_all(v, "/three.bin", pattern(1500)).has_value()); // clusters 2, 3, 4
    // 2 -> 3, 3 -> 4, 4 -> end, 12 bits each, in both FATs.
    for (std::uint32_t lba : {1U, 10U}) {
      expect(d.at(lba, 3) == std::byte{0x03} and d.at(lba, 4) == std::byte{0x40} and
             d.at(lba, 5) == std::byte{0x00} and d.at(lba, 6) == std::byte{0xFF} and
             d.at(lba, 7) == std::byte{0x0F});
    }
    fat::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(read_all(w, "three.bin") == pattern(1500));
    expect(v.remove("three.bin").has_value());
    expect(d.at(1, 3) == std::byte{0} and d.at(1, 6) == std::byte{0});
  };

  "long names are read"_test = [] {
    auto const d = make(16 * mib);
    expect(fat::format(d).has_value());
    fat::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(write_all(v, "LONGFI~1.TXT", pattern(20)).has_value());
    // Move the 8.3 entry to slot 2 and put "Long file name.txt" (18
    // chars: 2 LFN entries) in slots 0 and 1, as a PC would.
    auto const fat_sz   = std::to_integer<std::uint32_t>(d.at(part, 22)) |
                        std::to_integer<std::uint32_t>(d.at(part, 23)) << 8U;
    auto const root_lba = part + 1 + 2 * fat_sz;
    for (std::size_t i = 0; i < 32; ++i) {
      d.at(root_lba, 64 + i) = d.at(root_lba, i);
    }
    auto const sum = fat::detail::lfn_checksum(&d.at(root_lba, 64));
    std::u16string_view const name = u"Long file name.txt";
    auto const lfn = [&](std::size_t slot, unsigned ord, std::size_t from) {
      auto const base = slot * 32;
      for (std::size_t i = 0; i < 32; ++i) {
        d.at(root_lba, base + i) = std::byte{0};
      }
      d.at(root_lba, base)      = std::byte(ord);
      d.at(root_lba, base + 11) = std::byte{0x0F};
      d.at(root_lba, base + 13) = std::byte{sum};
      constexpr std::array<std::size_t, 13> at{1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
      for (std::size_t i = 0; i < 13; ++i) {
        auto const k  = from + i;
        unsigned   ch = k < name.size() ? name[k] : k == name.size() ? 0U : 0xFFFFU;
        st16(d, root_lba, base + at[i], ch);
      }
    };
    lfn(0, 0x42, 13); // last piece first
    lfn(1, 0x01, 0);
    fat::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(names(w, "/") == std::vector<std::string>{"Long file name.txt"});
    expect(read_all(w, "/long FILE name.TXT") == pattern(20));
    expect(read_all(w, "/LONGFI~1.TXT") == pattern(20)); // the 8.3 name works too
    expect(w.remove("/Long file name.txt").has_value());
    expect(d.at(root_lba, 0) == std::byte{0xE5} and d.at(root_lba, 32) == std::byte{0xE5} and
           d.at(root_lba, 64) == std::byte{0xE5});
  };

  "corrupt volumes fail cleanly"_test = [] {
    auto const fresh = [] {
      auto const d = make(16 * mib);
      expect(fat::format(d).has_value());
      return d;
    };
    {
      auto const d = make(16 * mib); // never formatted
      fat::volume<ram> v{d};
      expect(v.mount().error() == fat::Error::not_fat);
    }
    {
      auto const d = fresh();
      st16(d, part, 11, 1024); // bytes per sector
      fat::volume<ram> v{d};
      expect(v.mount().error() == fat::Error::not_fat);
    }
    {
      auto const d = fresh();
      st16(d, part, 19, 0);
      d.at(part, 32) = std::byte{0xFF}; // total sectors past the device
      d.at(part, 33) = std::byte{0xFF};
      d.at(part, 34) = std::byte{0xFF};
      fat::volume<ram> v{d};
      expect(v.mount().error() == fat::Error::corrupt);
    }
    {
      auto const d = fresh();
      st16(d, part, 22, 1); // a FAT too small for the clusters
      fat::volume<ram> v{d};
      expect(v.mount().error() == fat::Error::corrupt);
    }
    {
      auto const d = fresh();
      fat::volume<ram> v{d};
      expect(v.mount().has_value());
      expect(write_all(v, "loop.bin", pattern(3000)).has_value()); // clusters 2..4
      // 4 -> 2: a loop in the chain.
      auto const fat_lba = part + 1;
      st16(d, fat_lba, 8, 2);
      fat::volume<ram> w{d};
      expect(w.mount().has_value());
      expect(w.remove("loop.bin").error() == fat::Error::corrupt);
    }
    {
      auto const d = fresh();
      fat::volume<ram> v{d};
      expect(v.mount().has_value());
      expect(write_all(v, "bad.bin", pattern(3000)).has_value());
      st16(d, part + 1, 6, 0xFFF7); // 3 -> a bad-cluster mark, mid-file
      fat::volume<ram> x{d};
      expect(x.mount().has_value());
      auto f = x.open("bad.bin", fat::mode::read);
      std::array<std::byte, 3000> buf{};
      expect(f.has_value() and f->read(buf).error() == fat::Error::corrupt);
    }
  };

  return 0;
}
