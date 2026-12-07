# middleware

Header-only libraries on top of [hal](https://github.com/embeddedrealityworks/hal),
picked with `-Dmiddlewares=` (default all):

- `fatfs`: FAT12/16/32 file system on any `hal::block_device`, timestamps from
  any clock with `now() -> hal::date_time` (`fatfs/include/fatfs/fatfs.hpp`).
- `fwupdate`: firmware update: an image staged into any `hal::flash_memory`
  over a UART, USB CDC or CAN link or from a file, CRC-checked, and installed
  by a bootloader; `fwupdate/tools/fwupdate.py` packs and sends images.
- `midi`: Universal MIDI Packet, the MIDI 1.0 byte stream (DIN) and USB-MIDI
  1.0 packets (`midi/include/midi/`).
- `usb`: USB device core (chapter 9) on any `hal::usb_controller`, polled,
  and a class-compliant USB-MIDI 1.0 class (`usb/include/usb/`).

## Documentation

Each part has an AsciiDoc manual in `<part>/docs/` (usage, design, status):
[fatfs](fatfs/docs/index.adoc), [fwupdate](fwupdate/docs/index.adoc), [midi](midi/docs/index.adoc),
[usb](usb/docs/index.adoc). With asciidoctor installed, `ninja -C build docs`
renders them to HTML in `build/<part>/docs/manual/`, and with doxygen the API
reference from the headers' comments to `build/<part>/docs/html/`. fatfs's long name and
UTF-8 options, and what they cost, are in [its manual](fatfs/docs/names.adoc).

## Tests

```sh
meson setup build-host . && meson test -C build-host
```

- `fatfs` is tested in all three name builds, whatever the options say.
- When dosfstools is installed, `fatfs_tools_*` also checks every change it
  makes with `fsck.fat -n`, on images from `mkfs.fat` and from our `format()`.
