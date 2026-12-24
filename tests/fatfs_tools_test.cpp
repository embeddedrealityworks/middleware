// fatfs/ against dosfstools: images made by mkfs.fat (FAT12/16/32, with a
// volume label) and by our format() get our changes, then must pass
// `fsck.fat -n` and list the paths we made; our reader reads them back.
// Arguments: mkfs.fat, fsck.fat, a scratch directory.
#include "fatfs_util.hpp"

#include <boost/ut.hpp>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {
std::string mkfs;
std::string fsck;
std::string dir;

struct check {
  int         status = -1;
  std::string out;
};

// fsck.fat -n -l: exit status and what it printed.
auto run_fsck(std::string const &img) -> check {
  check c{};
  auto *p = popen((fsck + " -n -l '" + img + "' 2>&1").c_str(), "r");
  if (p == nullptr) {
    return c;
  }
  std::array<char, 256> buf{};
  while (std::fgets(buf.data(), buf.size(), p) != nullptr) {
    c.out += buf.data();
  }
  c.status = pclose(p);
  return c;
}

auto lists(check const &c, std::string const &path) -> bool {
  return c.out.find("Checking file " + path + "\n") != std::string::npos;
}

// 40 units: 4 LFN entries; with UTF-8, two-byte and four-byte characters.
std::string const long_name =
  fatfs::config::utf8
    ? "S\xC3\xA4\xC3\xA4t\xC3\xB6 \xF0\x9F\x8E\xB9 and a long tail 1234567.txt"
    : "A file with quite a long name 123456.txt";

// The same changes on any volume: nested directories, a file over many
// clusters, appends, a remove, a rename, a directory grown past one cluster.
template <typename V>
void exercise(V &v, std::size_t big) {
  using boost::ut::expect;
  expect(v.mkdir("/DIR").has_value());
  expect(v.mkdir("/DIR/SUB").has_value());
  expect(write_all(v, "/DIR/SUB/BIG.BIN", pattern(big)).has_value());
  expect(write_all(v, "/A.TXT", pattern(100, 2)).has_value());
  expect(
    write_all(v, "/B.TXT", pattern(700, 3), fatfs::mode::append).has_value());
  expect(
    write_all(v, "/B.TXT", pattern(900, 4), fatfs::mode::append).has_value());
  expect(v.remove("/A.TXT").has_value());
  expect(v.rename("/B.TXT", "C.TXT").has_value());
  for (int i = 0; i < 70;
       ++i) { // 72 entries with . and ..: past a 2 KiB cluster
    expect(write_all(v, "/DIR/F" + std::to_string(i),
                     pattern(10, static_cast<unsigned>(i)))
             .has_value());
  }
  expect(v.remove("/DIR/F3").has_value());
  if constexpr (fatfs::config::lfn) {
    expect(v.mkdir("/A long directory").has_value());
    expect(write_all(v, "/A long directory/" + long_name, pattern(3000, 5))
             .has_value());
    expect(write_all(v, "/A long directory/to be renamed.txt", pattern(10, 6))
             .has_value());
    expect(
      v.rename("/A long directory/to be renamed.txt", "Renamed, still long.txt")
        .has_value());
    expect(write_all(v, "/A long directory/gone soon.txt", {}).has_value());
    expect(v.remove("/A long directory/gone soon.txt").has_value());
  }
}

template <typename V>
void verify(V &v, std::size_t big) {
  using boost::ut::expect;
  expect(read_all(v, "/DIR/SUB/BIG.BIN") == pattern(big));
  auto c = pattern(700, 3);
  auto d = pattern(900, 4);
  c.insert(c.end(), d.begin(), d.end());
  expect(read_all(v, "/C.TXT") == c);
  expect(read_all(v, "/DIR/F69") == pattern(10, 69));
  expect(not v.stat("/A.TXT").has_value());
  expect(names(v, "/DIR").size() == 70U); // SUB and 69 files
  if constexpr (fatfs::config::lfn) {
    expect(names(v, "/A long directory") ==
           std::vector<std::string>{long_name, "Renamed, still long.txt"});
    expect(read_all(v, "/a long directory/" + long_name) == pattern(3000, 5));
    expect(read_all(v, "/A long directory/renamed, still long.txt") ==
           pattern(10, 6));
  }
}

void expect_clean(std::string const &img) {
  using boost::ut::expect;
  auto const c = run_fsck(img);
  expect(c.status == 0) << c.out;
  expect(lists(c, "/DIR/SUB/BIG.BIN") and lists(c, "/C.TXT") and
         lists(c, "/DIR/F69") and not lists(c, "/A.TXT") and
         not lists(c, "/DIR/F3"))
    << c.out;
}
} // namespace

auto main(int argc, char **argv) -> int {
  using boost::ut::expect;
  using boost::ut::operator""_test;
  if (argc != 4) {
    std::fputs("usage: fatfs_tools_test MKFS FSCK DIR\n", stderr);
    return 2;
  }
  mkfs = argv[1];
  fsck = argv[2];
  dir  = argv[3];

  struct kind {
    unsigned    bits;
    std::string opts; // mkfs.fat options
    unsigned    kib;  // image size
    std::size_t big;  // bytes in BIG.BIN
  };

  for (auto const &k : {
         kind{12, "-F 12 -s 4",    1440, 200'000},
         kind{16, "-F 16 -s 4",   32768, 500'000},
         kind{32, "-F 32 -s 4", 300'000, 500'000}
  }) {
    auto const img = dir + "/mkfs" + std::to_string(k.bits) + ".img";
    auto const name =
      "mkfs.fat FAT" + std::to_string(k.bits) + ", our changes, fsck";
    boost::ut::test(name) = [&] {
      std::remove(img.c_str());
      auto const made =
        std::system((mkfs + " -C -n TESTVOL --invariant " + k.opts + " '" +
                     img + "' " + std::to_string(k.kib) + " >/dev/null")
                      .c_str());
      expect(made == 0);
      auto const d = load(img);
      {
        fatfs::volume<ram> v{d};
        expect(v.mount().has_value());
        expect(v.type() == k.bits);
        expect(names(v, "/").empty()); // the volume label is not a file
        exercise(v, k.big);
      }
      save(d, img, 0, d.block_count());
      expect_clean(img);
      auto const         e = load(img);
      fatfs::volume<ram> w{e};
      expect(w.mount().has_value());
      verify(w, k.big);
    };
  }

  for (auto const mib_count : {16U, 520U}) {
    auto const img  = dir + "/format" + std::to_string(mib_count) + ".img";
    auto const name = "our format, " + std::to_string(mib_count) + " MiB, fsck";
    boost::ut::test(name) = [&] {
      auto const d = make(mib_count * mib);
      expect(fatfs::format(d).has_value());
      {
        fatfs::volume<ram> v{d};
        expect(v.mount().has_value());
        expect(v.type() == (mib_count > 512 ? 32U : 16U));
        exercise(v, 500'000);
      }
      // fsck.fat reads a volume, not a partitioned disk: the partition only.
      save(d, img, part, d.block_count() - part);
      expect_clean(img);
      fatfs::volume<ram> w{d};
      expect(w.mount().has_value());
      verify(w, 500'000);
    };
  }
  return 0;
}
