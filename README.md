# middleware

Header-only libraries on top of [hal](https://github.com/embeddedrealityworks/hal),
picked with `-Dmiddlewares=` (default all):

- `fatfs`: FAT12/16/32 file system on any `hal::block_device`, timestamps from
  any clock with `now() -> hal::date_time` (`fatfs/include/fatfs/fatfs.hpp`).
- `midi`: Universal MIDI Packet, the MIDI 1.0 byte stream (DIN) and USB-MIDI
  1.0 packets (`midi/include/midi/`).
- `usb`: USB device core (chapter 9) on any `hal::usb_controller`, polled,
  and a class-compliant USB-MIDI 1.0 class (`usb/include/usb/`).

## fatfs name options

Long file names and UTF-8 cost flash and stack, so they are build options:

| Option | Names |
|---|---|
| (default) | 8.3 only, ASCII. A PC's long-name entries are still deleted with their file. |
| `-Dfatfs_lfn=true` | Long names read and written, up to 255 characters; a `NAME~N` alias is made for each. ASCII only. |
| `-Dfatfs_lfn=true -Dfatfs_utf8=true` | Long names as UTF-8, any Unicode character. |

From a superproject:

```meson
subproject('middleware', default_options: {'fatfs_lfn': true, 'fatfs_utf8': true})
```

Or compile with `-DERWORKS_FATFS_LFN=1 -DERWORKS_FATFS_UTF8=1`.

### What they cost

Cortex-M3 (the NUCLEO-F103RB app's flags: clang, `-Os`), for a program that
mounts, appends, reads, seeks, lists a directory, makes and removes a
directory, renames and stats (everything except `format()`, which doesn't
depend on the name options):

| | flash (code + constants) | `fatfs::entry` | stack, deepest call |
|---|---|---|---|
| 8.3 | 8.3 KB | 36 B | 0.5 KB |
| LFN | 10.1 KB (+1.9 KB) | 280 B | 1.8 KB |
| LFN + UTF-8 | 10.6 KB (+2.3 KB) | 792 B | 1.8 KB |

- `fatfs::volume` is 564 B in all three: the 512-byte sector buffer and the
  volume's state.
- Stack is the sum of the library's frames along the deepest path, measured
  with `-fstack-usage`. The worst paths are opening a file and creating a
  long-named one.
- Your code adds the `entry` objects it holds, for example while listing a
  directory.

The long-name builds need the extra stack mostly for a name's 255 UTF-16
characters (510 B), plus the `entry` they are converted into. Leave the
options off on parts with little RAM, such as an F103 with 20 KB.

## Tests

```sh
meson setup build-host . && meson test -C build-host
```

- `fatfs` is tested in all three name builds, whatever the options say.
- When dosfstools is installed, `fatfs_tools_*` also checks every change it
  makes with `fsck.fat -n`, on images from `mkfs.fat` and from our `format()`.
