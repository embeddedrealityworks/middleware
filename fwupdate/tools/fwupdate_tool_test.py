# fwupdate.py self-check, stdlib only: python3 fwupdate/tools/fwupdate_tool_test.py
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('fwupdate', Path(__file__).with_name('fwupdate.py'))
fw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fw)

# ST's reference value for the CRC unit.
assert fw.crc32_stm32(bytes.fromhex('78563412')) == 0xDF8A8A2B
# The same header bytes the C++ encode() gives (tests/fwupdate_test.cpp).
img = fw.pack(bytes.fromhex('78563412'), 7)
assert img[:32].hex() == '455246570100000007000000040000002b8a8adf00000000000000008752396a', img[:32].hex()
# Padding to whole words.
assert len(fw.pack(b'abcde', 0)) == 32 + 8

# A bank: payload first, header last, confirmed, no trial starts used.
b = fw.bank(bytes.fromhex('78563412'), 7, 1024)
assert len(b) == 1024 and b[:4].hex() == '78563412' and b[-32:] == img[:32]
assert b[4:-64] == b'\xff' * (1024 - 68) and b[-64:-32] == bytes(32)
fw.bank(bytes(1024 - 160), 0, 1024)
try:
    fw.bank(bytes(1024 - 159), 0, 1024)
    raise AssertionError('too big, yet taken')
except SystemExit:
    pass


class Fake:
    """A device that NAKs the first copy of chunk 1."""
    def __init__(self):
        self.sent, self.answers = [], []
    def send(self, b):
        self.sent.append(bytes(b))
        self.answers.append(fw.NAK if len(self.sent) == 3 else fw.ACK)
    def answer(self):
        return self.answers.pop(0) if self.answers else fw.ACK


f = Fake()
fw.send(f, fw.pack(bytes(600), 1))
assert [len(s) for s in f.sent] == [32, 260, 260, 260, 92], [len(s) for s in f.sent]
print('fwupdate tool ok')
