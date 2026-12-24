// Host tests of fatfs/: format, files, directories, remount, FAT12 packing,
// long names read, corrupt volumes. The disk is a sparse RAM block device:
// blocks never written read as zeros, so a >512 MiB FAT32 volume is cheap.
#include "fatfs_util.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace {
// A listed name: as written with LFN, the 8.3 form without.
auto listed(std::vector<std::string> as_written, std::vector<std::string> as_83)
  -> std::vector<std::string> {
  return fatfs::config::lfn ? as_written : as_83;
}

static_assert(fatfs::detail::to_83("readme.txt") ==
              std::array<char, 11>{'R', 'E', 'A', 'D', 'M', 'E', ' ', ' ', 'T',
                                   'X', 'T'});
static_assert(not fatfs::detail::to_83("toolongname.txt"));
static_assert(not fatfs::detail::to_83("a.b.c"));
static_assert(not fatfs::detail::to_83("a.text"));
static_assert(not fatfs::detail::to_83(".x"));
static_assert(not fatfs::detail::to_83("a b"));

// FAT dates and times: 2026-12-04 13:37:58.
static_assert(fatfs::detail::fat_date({2026, 12, 4, 13, 37, 58}) == 0x5D84);
static_assert(fatfs::detail::fat_time({2026, 12, 4, 13, 37, 58}) == 0x6CBD);
static_assert(fatfs::detail::from_fat(0x5D84, 0x6CBD) ==
              hal::date_time{2026, 12, 4, 13, 37, 58});
static_assert(fatfs::detail::fat_date({2200, 1, 1}) >> 9U ==
              127); // clamped to 2107
static_assert(fatfs::detail::fat_date({1970, 1, 1}) >> 9U == 0); // and to 1980

struct test_clock {
  static inline hal::date_time t{};

  [[nodiscard]] auto now() const -> hal::date_time {
    return t;
  }
};

static_assert(fatfs::clock_source<test_clock> &&
              fatfs::clock_source<fatfs::no_clock>);
} // namespace

auto main() -> int {
  using boost::ut::expect;
  using boost::ut::operator""_test;

  "format FAT16, write, read, seek, remount"_test = [] {
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    {
      fatfs::volume<ram> v{d};
      expect(v.mount().has_value());
      expect(v.type() == 16U);
      auto const data = pattern(3000);
      expect(write_all(v, "/a.txt", data).has_value());
      expect(read_all(v, "A.TXT") == data);
      auto f = v.open("a.txt", fatfs::mode::read);
      expect(f.has_value() and f->size() == 3000U);
      expect(f->seek(1500).has_value());
      std::array<std::byte, 700> part_buf{};
      auto                       n = f->read(part_buf);
      expect(n.has_value() and *n == 700U);
      expect(std::ranges::equal(part_buf, std::span{data}.subspan(1500, 700)));
      expect(f->seek(5000).has_value() and f->tell() == 3000U);
      n = f->read(part_buf);
      expect(n.has_value() and *n == 0U);
      expect(not f->write(part_buf).has_value()); // opened for reading
    }
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(read_all(v, "/A.TXT") == pattern(3000));
    expect(names(v, "/") == listed({"a.txt"}, {"A.TXT"}));
  };

  "append, update, truncate"_test = [] {
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    auto const a = pattern(1000, 1);
    auto const b = pattern(2000, 2);
    expect(
      write_all(v, "f.bin", a, fatfs::mode::append).has_value()); // creates
    expect(write_all(v, "f.bin", b, fatfs::mode::append).has_value());
    auto ab = a;
    ab.insert(ab.end(), b.begin(), b.end());
    expect(read_all(v, "f.bin") == ab);
    {
      auto f = v.open("f.bin", fatfs::mode::update);
      expect(f.has_value());
      auto const p = pattern(10, 3);
      expect(f->seek(995).has_value() and f->write(p).has_value() and
             f->close().has_value());
      std::ranges::copy(p, ab.begin() + 995);
    }
    expect(read_all(v, "f.bin") == ab);
    expect(write_all(v, "f.bin", pattern(10, 4)).has_value()); // write cuts it
    expect(read_all(v, "f.bin") == pattern(10, 4));
    expect(v.open("nope.bin", fatfs::mode::read).error() ==
           fatfs::Error::not_found);
    expect(v.open("nope.bin", fatfs::mode::update).error() ==
           fatfs::Error::not_found);
  };

  "directories"_test = [] {
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(v.mkdir("/logs").has_value());
    expect(v.mkdir("/logs").error() == fatfs::Error::exists);
    expect(v.mkdir("/logs/old").has_value());
    expect(write_all(v, "/logs/old/x.bin", pattern(5000)).has_value());
    expect(write_all(v, "/logs/y.bin", pattern(10)).has_value());
    expect(names(v, "/LOGS") == listed({"old", "y.bin"}, {"OLD", "Y.BIN"}));
    expect(read_all(v, "/logs/old/x.bin") == pattern(5000));
    expect(v.stat("/logs").has_value() and v.stat("/logs")->is_dir());
    expect(v.open("/logs", fatfs::mode::read).error() == fatfs::Error::is_dir);
    expect(v.open("/logs/y.bin/z", fatfs::mode::read).error() ==
           fatfs::Error::not_dir);
    expect(v.open_dir("/logs/y.bin").error() == fatfs::Error::not_dir);
    expect(v.remove("/logs/old").error() == fatfs::Error::not_empty);
    expect(v.remove("/logs/old/x.bin").has_value());
    expect(v.remove("/logs/old").has_value());
    expect(names(v, "/logs") == listed({"y.bin"}, {"Y.BIN"}));
    expect(v.rename("/logs/y.bin", "z.dat").has_value());
    expect(v.rename("/logs/z.dat", "bad:name").error() ==
           fatfs::Error::invalid_name);
    expect(names(v, "/logs") == listed({"z.dat"}, {"Z.DAT"}));
    expect(read_all(v, "/logs/z.dat") == pattern(10));
    expect(write_all(v, "/logs/w.dat", {}).has_value());
    expect(v.rename("/logs/w.dat", "z.dat").error() == fatfs::Error::exists);
    expect(v.open("/toolongname.txt", fatfs::mode::write).has_value() ==
           fatfs::config::lfn);
    expect(v.open("/nodir/a.txt", fatfs::mode::write).error() ==
           fatfs::Error::not_found);
  };

  "the fixed FAT16 root holds 512 entries"_test = [] {
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    for (int i = 0; i < 512; ++i) {
      expect(write_all(v, "F" + std::to_string(i), {}).has_value()) << i;
    }
    expect(write_all(v, "F512", {}).error() == fatfs::Error::full);
    expect(v.remove("F7").has_value());
    expect(write_all(v, "G", {}).has_value()); // reuses the freed entry
    expect(names(v, "/")[7] == "G");
  };

  "fill the volume, free it, fill again"_test = [] {
    auto const d =
      make(5 * mib); // 8192 blocks after the MBR gap: under FAT16's 8400
    expect(fatfs::format(d).error() == fatfs::Error::too_small);
    auto const e = make(8 * mib);
    expect(fatfs::format(e).has_value());
    fatfs::volume<ram> v{e};
    expect(v.mount().has_value());
    auto const    capacity = std::uint64_t{v.clusters()} * v.cluster_bytes();
    auto const    chunk    = pattern(64 * 1024);
    std::uint64_t written  = 0;
    {
      auto f = v.open("big", fatfs::mode::write);
      expect(f.has_value());
      for (;;) {
        auto r = f->write(chunk);
        if (not r) {
          expect(r.error() == fatfs::Error::full);
          break;
        }
        written += chunk.size();
      }
      written = f->size();
      expect(f->close().has_value());
    }
    // All of the data area but the root's: FAT16 keeps no cluster for it.
    expect(written == capacity) << written << capacity;
    expect(write_all(v, "more", pattern(1)).error() == fatfs::Error::full);
    expect(v.remove("big").has_value());
    expect(write_all(v, "more", pattern(100'000)).has_value());
    expect(read_all(v, "more") == pattern(100'000));
  };

  "FAT32: a root that grows, chains across FAT sectors"_test = [] {
    auto const d = make(520 * mib); // over 512 MiB: FAT32, 4 KiB clusters
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(v.type() == 32U and v.cluster_bytes() == 4096U);
    // 128 entries per 4 KiB cluster: 200 files take a second root cluster.
    for (int i = 0; i < 200; ++i) {
      expect(write_all(v, "N" + std::to_string(i),
                       pattern(10, static_cast<unsigned>(i)))
               .has_value());
    }
    expect(names(v, "/").size() == 200U);
    expect(read_all(v, "N199") == pattern(10, 199));
    // 128 FAT32 entries per FAT sector: 600 KiB is 150 clusters.
    auto const big = pattern(600 * 1024);
    expect(write_all(v, "/big.bin", big).has_value());
    expect(v.mkdir("/sub").has_value());
    expect(write_all(v, "/sub/in.bin", pattern(10)).has_value());
    fatfs::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(read_all(w, "/big.bin") == big);
    expect(read_all(w, "/sub/in.bin") == pattern(10));
    // FSInfo's free count is marked unknown after the first change.
    expect(d.at(part + 1, 488) == std::byte{0xFF});
  };

  "FAT12: a hand-made floppy, chain packing"_test = [] {
    auto const d = make(2880);
    // 1.44 MB floppy BPB at block 0, no MBR.
    auto const b = [&](std::size_t off, unsigned v) {
      d.at(0, off) = std::byte(v);
    };
    b(0, 0xEB);
    b(1, 0x3C);
    b(2, 0x90);
    st16(d, 0, 11, 512);
    b(13, 1);          // sectors per cluster
    st16(d, 0, 14, 1); // reserved
    b(16, 2);          // FATs
    st16(d, 0, 17, 224);
    st16(d, 0, 19, 2880);
    b(21, 0xF0);
    st16(d, 0, 22, 9);
    b(510, 0x55);
    b(511, 0xAA);
    d.at(1, 0) = std::byte{0xF0}; // FAT entries 0 and 1
    d.at(1, 1) = std::byte{0xFF};
    d.at(1, 2) = std::byte{0xFF};
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    expect(v.type() == 12U);
    expect(write_all(v, "/three.bin", pattern(1500))
             .has_value()); // clusters 2, 3, 4
    // 2 -> 3, 3 -> 4, 4 -> end, 12 bits each, in both FATs.
    for (std::uint32_t lba : {1U, 10U}) {
      expect(
        d.at(lba, 3) == std::byte{0x03} and d.at(lba, 4) == std::byte{0x40} and
        d.at(lba, 5) == std::byte{0x00} and d.at(lba, 6) == std::byte{0xFF} and
        d.at(lba, 7) == std::byte{0x0F});
    }
    fatfs::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(read_all(w, "three.bin") == pattern(1500));
    expect(v.remove("three.bin").has_value());
    expect(d.at(1, 3) == std::byte{0} and d.at(1, 6) == std::byte{0});
  };

  "long names are read"_test = [] {
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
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
    auto const sum = fatfs::detail::lfn_checksum(&d.at(root_lba, 64));
    std::u16string_view const name = u"Long file name.txt";
    auto const lfn = [&](std::size_t slot, unsigned ord, std::size_t from) {
      auto const base = slot * 32;
      for (std::size_t i = 0; i < 32; ++i) {
        d.at(root_lba, base + i) = std::byte{0};
      }
      d.at(root_lba, base)      = std::byte(ord);
      d.at(root_lba, base + 11) = std::byte{0x0F};
      d.at(root_lba, base + 13) = std::byte{sum};
      constexpr std::array<std::size_t, 13> at{1,  3,  5,  7,  9,  14, 16,
                                               18, 20, 22, 24, 28, 30};
      for (std::size_t i = 0; i < 13; ++i) {
        auto const k  = from + i;
        unsigned   ch = k < name.size()    ? name[k]
                        : k == name.size() ? 0U
                                           : 0xFFFFU;
        st16(d, root_lba, base + at[i], ch);
      }
    };
    lfn(0, 0x42, 13); // last piece first
    lfn(1, 0x01, 0);
    fatfs::volume<ram> w{d};
    expect(w.mount().has_value());
    if constexpr (fatfs::config::lfn) {
      expect(names(w, "/") == std::vector<std::string>{"Long file name.txt"});
      expect(read_all(w, "/long FILE name.TXT") == pattern(20));
    } else { // the 8.3 name only
      expect(names(w, "/") == std::vector<std::string>{"LONGFI~1.TXT"});
      expect(w.stat("/Long file name.txt").error() == fatfs::Error::not_found);
    }
    expect(read_all(w, "/LONGFI~1.TXT") ==
           pattern(20)); // the 8.3 name works too
    // Removed with its LFN entries, in either build.
    expect(w.remove("/LONGFI~1.TXT").has_value());
    expect(d.at(root_lba, 0) == std::byte{0xE5} and
           d.at(root_lba, 32) == std::byte{0xE5} and
           d.at(root_lba, 64) == std::byte{0xE5});
  };

  "long names written"_test = [] {
    if constexpr (not fatfs::config::lfn) {
      return;
    }
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    auto const fat_sz   = std::to_integer<std::uint32_t>(d.at(part, 22)) |
                          std::to_integer<std::uint32_t>(d.at(part, 23)) << 8U;
    auto const root_lba = part + 1 + 2 * fat_sz;
    auto const sfn_at   = [&](std::size_t slot) {
      std::string n;
      for (std::size_t i = 0; i < 11; ++i) {
        n += static_cast<char>(
          std::to_integer<unsigned char>(d.at(root_lba, slot * 32 + i)));
      }
      return n;
    };
    // 18 characters: two LFN entries, then the alias.
    expect(write_all(v, "Long file name.txt", pattern(5)).has_value());
    expect(d.at(root_lba, 0) == std::byte{0x42} and
           d.at(root_lba, 32) == std::byte{0x01});
    expect(sfn_at(2) == "LONGFI~1TXT") << sfn_at(2);
    expect(write_all(v, "Long file name 2.txt", pattern(6)).has_value());
    expect(sfn_at(5) == "LONGFI~2TXT") << sfn_at(5);
    // Only the case differs from 8.3: an LFN, and the alias without ~1.
    expect(write_all(v, "readme.txt", pattern(7)).has_value());
    expect(sfn_at(7) == "README  TXT") << sfn_at(7);
    // Upper case 8.3: no LFN.
    expect(write_all(v, "PLAIN.TXT", {}).has_value());
    expect(sfn_at(8) == "PLAIN   TXT")
      << sfn_at(8); // right after readme's entries
    // Spaces, dots, '+' and a long extension in the alias.
    expect(write_all(v, ".my file+v1.2.backup", {}).has_value());
    expect(sfn_at(11) == "MYFILE~1BAC") << sfn_at(11);
    expect(names(v, "/") == std::vector<std::string>{"Long file name.txt",
                                                     "Long file name 2.txt",
                                                     "readme.txt", "PLAIN.TXT",
                                                     ".my file+v1.2.backup"});
    expect(read_all(v, "LONG FILE NAME.TXT") == pattern(5));
    expect(read_all(v, "longfi~2.txt") == pattern(6)); // the alias works too
    // 255 units is the limit; reserved characters and a trailing dot or
    // space are not names.
    expect(write_all(v, std::string(255, 'x'), pattern(3)).has_value());
    expect(read_all(v, std::string(255, 'X')) == pattern(3));
    expect(write_all(v, std::string(256, 'y'), {}).error() ==
           fatfs::Error::invalid_name);
    for (auto const *bad :
         {"a:b", "a*b", "a?b", "a\\b", "a|b", "a<b", "a\"b", "end.", "end "}) {
      expect(write_all(v, bad, {}).error() == fatfs::Error::invalid_name)
        << bad;
    }
    // A case change is a rename of the same entry; a taken name is not.
    expect(v.rename("readme.txt", "ReadMe.txt").has_value());
    expect(v.rename("ReadMe.txt", "Long file name.txt").error() ==
           fatfs::Error::exists);
    expect(v.rename("Long file name 2.txt", "Second, renamed.txt").has_value());
    expect(read_all(v, "second, renamed.txt") == pattern(6));
    expect(not v.stat("Long file name 2.txt").has_value());
    // Long names in a subdirectory grown past its cluster (1 KiB: 32
    // entries; each name below takes 3).
    expect(v.mkdir("/A long directory name").has_value());
    for (int i = 0; i < 30; ++i) {
      expect(
        write_all(v, "/A long directory name/entry number " + std::to_string(i),
                  pattern(4, static_cast<unsigned>(i)))
          .has_value());
    }
    expect(names(v, "/a long directory name").size() == 30U);
    expect(read_all(v, "/A long directory name/entry number 29") ==
           pattern(4, 29));
    expect(v.remove("/A long directory name/entry number 5").has_value());
    expect(names(v, "/A long directory name").size() == 29U);
    fatfs::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(read_all(w, "/A long directory name/entry number 0") ==
           pattern(4, 0));
  };

  "UTF-8 names"_test = [] {
    if constexpr (not fatfs::config::lfn) {
      return;
    }
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    fatfs::volume<ram> v{d};
    expect(v.mount().has_value());
    std::string const umlaut =
      "M\xC3\xA4\xC3\xA4r\xC3\xA4 \xE2\x82\xAC.txt";  // "Määrä €.txt"
    std::string const piano = "\xF0\x9F\x8E\xB9.mid"; // U+1F3B9, a pair
    if constexpr (fatfs::config::utf8) {
      expect(write_all(v, umlaut, pattern(8)).has_value());
      expect(write_all(v, piano, pattern(9)).has_value());
      expect(names(v, "/") == std::vector<std::string>{umlaut, piano});
      expect(read_all(v, umlaut) == pattern(8));
      expect(read_all(v, piano) == pattern(9));
      // Bad UTF-8: a lone continuation byte, an overlong '/', a surrogate,
      // a cut sequence, past U+10FFFF.
      for (std::string const bad : {"a\x80", "\xC0\xAF", "\xED\xA0\x80",
                                    "\xE2\x82", "\xF4\x90\x80\x80"}) {
        expect(write_all(v, bad, {}).error() == fatfs::Error::invalid_name);
      }
      fatfs::volume<ram> w{d};
      expect(w.mount().has_value());
      expect(read_all(w, umlaut) == pattern(8));
    } else {
      // ASCII only: not a name to make; a PC's shows with '?'.
      expect(write_all(v, umlaut, {}).error() == fatfs::Error::invalid_name);
    }
  };

  "timestamps from the clock"_test = [] {
    auto const d = make(16 * mib);
    expect(fatfs::format(d).has_value());
    test_clock::t = {2026, 12, 4, 13, 37, 59};
    fatfs::volume<ram, test_clock> v{d};
    expect(v.mount().has_value());
    expect(write_all(v, "a.txt", pattern(10)).has_value());
    expect(v.mkdir("dir").has_value());
    auto const made = hal::date_time{2026, 12, 4, 13, 37, 58}; // 2 s steps
    expect(v.stat("a.txt")->modified == made);
    expect(v.stat("dir")->modified == made);
    test_clock::t = {2027, 1, 2, 3, 4, 6};
    {
      auto f = v.open("a.txt", fatfs::mode::update);
      expect(f.has_value());
      expect(f->close().has_value()); // nothing written: the time stays
    }
    expect(v.stat("a.txt")->modified == made);
    expect(write_all(v, "a.txt", pattern(5), fatfs::mode::append).has_value());
    expect(v.stat("a.txt")->modified == test_clock::t);
    // The creation time stays: bytes 14..17 of the entry, odd second in
    // byte 13.
    auto const fat_sz   = std::to_integer<std::uint32_t>(d.at(part, 22)) |
                          std::to_integer<std::uint32_t>(d.at(part, 23)) << 8U;
    auto const root_lba = part + 1 + 2 * fat_sz;
    auto const e =
      fatfs::config::lfn ? 32U : 0U; // "a.txt" has an LFN entry first
    expect(d.at(root_lba, e + 13) == std::byte{100});
    expect(fatfs::detail::from_fat(
             fatfs::detail::ld16(&d.at(root_lba, e + 16)),
             fatfs::detail::ld16(&d.at(root_lba, e + 14))) == made);
    // Without a clock: 1980-01-01.
    fatfs::volume<ram> w{d};
    expect(w.mount().has_value());
    expect(write_all(w, "b.txt", pattern(1)).has_value());
    expect(w.stat("b.txt")->modified == hal::date_time{1980, 1, 1});
  };

  "corrupt volumes fail cleanly"_test = [] {
    auto const fresh = [] {
      auto const d = make(16 * mib);
      expect(fatfs::format(d).has_value());
      return d;
    };
    {
      auto const         d = make(16 * mib); // never formatted
      fatfs::volume<ram> v{d};
      expect(v.mount().error() == fatfs::Error::not_fat);
    }
    {
      auto const d = fresh();
      st16(d, part, 11, 1024); // bytes per sector
      fatfs::volume<ram> v{d};
      expect(v.mount().error() == fatfs::Error::not_fat);
    }
    {
      auto const d = fresh();
      st16(d, part, 19, 0);
      d.at(part, 32) = std::byte{0xFF}; // total sectors past the device
      d.at(part, 33) = std::byte{0xFF};
      d.at(part, 34) = std::byte{0xFF};
      fatfs::volume<ram> v{d};
      expect(v.mount().error() == fatfs::Error::corrupt);
    }
    {
      auto const d = fresh();
      st16(d, part, 22, 1); // a FAT too small for the clusters
      fatfs::volume<ram> v{d};
      expect(v.mount().error() == fatfs::Error::corrupt);
    }
    {
      auto const         d = fresh();
      fatfs::volume<ram> v{d};
      expect(v.mount().has_value());
      expect(
        write_all(v, "loop.bin", pattern(3000)).has_value()); // clusters 2..4
      // 4 -> 2: a loop in the chain.
      auto const fat_lba = part + 1;
      st16(d, fat_lba, 8, 2);
      fatfs::volume<ram> w{d};
      expect(w.mount().has_value());
      expect(w.remove("loop.bin").error() == fatfs::Error::corrupt);
    }
    {
      auto const         d = fresh();
      fatfs::volume<ram> v{d};
      expect(v.mount().has_value());
      expect(write_all(v, "bad.bin", pattern(3000)).has_value());
      st16(d, part + 1, 6, 0xFFF7); // 3 -> a bad-cluster mark, mid-file
      fatfs::volume<ram> x{d};
      expect(x.mount().has_value());
      auto                        f = x.open("bad.bin", fatfs::mode::read);
      std::array<std::byte, 3000> buf{};
      expect(f.has_value() and f->read(buf).error() == fatfs::Error::corrupt);
    }
  };

  return 0;
}
