#!/usr/bin/env python3
"""fwupdate host tool: pack a .bin into an image, send it to a device.

  fwupdate.py pack app.bin app.img --version 3
  fwupdate.py bank app.bin bank.bin --kb 1024 --version 3
  fwupdate.py send app.img --uart /dev/ttyACM0 [--baud 115200]
  fwupdate.py send app.img --can can0 [--rx-id 0x7F1 --tx-id 0x7F0]

bank makes the first image of a chip that updates by swapping flash banks, to
be written to 0x08000000 with a programmer.

The image format and protocol are in fwupdate/docs/index.adoc. pack needs
only the stdlib; send needs pyserial (--uart) or python-can (--can).
"""
import argparse
import struct
import sys

MAGIC = 0x57465245  # "ERFW"
ACK, NAK = 0x06, 0x15
CHUNK = 256


def crc32_stm32(data: bytes) -> int:
    """The STM32 CRC unit: little-endian words, MSB first; tail padded with 0xFF."""
    data = data + b'\xff' * (-len(data) % 4)
    crc = 0xFFFFFFFF
    for (w,) in struct.iter_unpack('<I', data):
        crc ^= w
        for _ in range(32):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def pack(payload: bytes, version: int) -> bytes:
    payload = payload + b'\xff' * (-len(payload) % 4)
    head = struct.pack('<IHHIII8x', MAGIC, 1, 0, version, len(payload), crc32_stm32(payload))
    return head + struct.pack('<I', crc32_stm32(head)) + payload


def bank(payload: bytes, version: int, size: int) -> bytes:
    """A whole bank: payload, 0xFF, 3 trial marks (unused), confirmed, header."""
    image = pack(payload, version)
    head, payload = image[:32], image[32:]
    if len(payload) > size - 160:
        sys.exit(f'{len(payload)} bytes do not fit a bank of {size} (160 for the header and marks)')
    return payload.ljust(size - 64, b'\xff') + bytes(32) + head


class Uart:
    def __init__(self, port, baud, timeout):
        import serial  # pyserial
        self.s = serial.Serial(port, baud, timeout=timeout)

    def send(self, b):
        self.s.write(b)

    def answer(self):
        b = self.s.read(1)
        if not b:
            sys.exit('no answer from the device')
        return b[0]


class Can:
    def __init__(self, channel, rx_id, tx_id, timeout):
        import can  # python-can
        self.can, self.bus, self.rx, self.tx, self.t = can, can.Bus(channel=channel, interface='socketcan'), rx_id, tx_id, timeout

    def send(self, b):
        for i in range(0, len(b), 8):
            self.bus.send(self.can.Message(arbitration_id=self.tx, data=b[i:i + 8],
                                           is_extended_id=self.tx > 0x7FF))

    def answer(self):
        while True:
            m = self.bus.recv(self.t)
            if m is None:
                sys.exit('no answer from the device')
            if m.arbitration_id == self.rx and m.dlc:
                return m.data[0]


def send(link, image: bytes):
    link.send(image[:32])
    if link.answer() != ACK:
        sys.exit('header refused (too big for the slot, or corrupt)')
    payload = image[32:]
    for i in range(0, len(payload), CHUNK):
        chunk = payload[i:i + CHUNK]
        for _ in range(3):
            link.send(chunk + struct.pack('<I', crc32_stm32(chunk)))
            if link.answer() == ACK:
                break
        else:
            sys.exit(f'chunk at {i} refused 3 times')
        print(f'\r{i + len(chunk)}/{len(payload)}', end='', flush=True)
    print()
    if link.answer() != ACK:
        sys.exit('device rejected the staged image')
    print('staged and verified')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    pk = sub.add_parser('pack')
    pk.add_argument('bin')
    pk.add_argument('img')
    pk.add_argument('--version', type=lambda s: int(s, 0), default=0)
    bk = sub.add_parser('bank')
    bk.add_argument('bin')
    bk.add_argument('out')
    bk.add_argument('--kb', type=int, required=True, help='size of one bank')
    bk.add_argument('--version', type=lambda s: int(s, 0), default=0)
    sd = sub.add_parser('send')
    sd.add_argument('img')
    sd.add_argument('--uart')
    sd.add_argument('--baud', type=int, default=115200)
    sd.add_argument('--can')
    sd.add_argument('--tx-id', type=lambda s: int(s, 0), default=0x7F0, help='host to device')
    sd.add_argument('--rx-id', type=lambda s: int(s, 0), default=0x7F1, help='device to host')
    sd.add_argument('--timeout', type=float, default=5.0, help='seconds per answer (erases are slow)')
    a = p.parse_args()
    if a.cmd == 'pack':
        with open(a.bin, 'rb') as f, open(a.img, 'wb') as o:
            o.write(pack(f.read(), a.version))
        return
    if a.cmd == 'bank':
        with open(a.bin, 'rb') as f:
            data = bank(f.read(), a.version, a.kb * 1024)
        with open(a.out, 'wb') as o:
            o.write(data)
        return
    with open(a.img, 'rb') as f:
        image = f.read()
    if a.uart:
        send(Uart(a.uart, a.baud, a.timeout), image)
    elif a.can:
        send(Can(a.can, a.rx_id, a.tx_id, a.timeout), image)
    else:
        sys.exit('give --uart or --can')


if __name__ == '__main__':
    main()
