# over UART: [U(0x55) 1B][slot A(0x41)/B(0x42) 1B][image size 4B][image: image size B]
# image:     [magic 4B][version 4B][crc 4B][end 4B][init 4B][step 4B][.bin n B]
# all little endian
# image size = 24 + n B

import struct, sys, zlib, time
import serial

path = sys.argv[1]
port = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyACM0"

img = bytearray(open(path, "rb").read())
end = struct.unpack_from("<I", img, 12)[0]          # header.end tells which slot it was built for
slot = b"A" if end < 0x20014000 else b"B"
img[8:12] = bytes(4)
img[8:12] = struct.pack("<I", zlib.crc32(img))      # same CRC as the board, crc field counted as zero

with serial.Serial(port, 115200, timeout=3) as s:
    s.reset_input_buffer()
    s.write(b"U" + slot + struct.pack("<I", len(img)) + img)
    end = time.time() + 10
    while time.time() < end:
        line = s.readline().decode(errors="ignore").strip()
        print(line)
        if "# load" in line:
            print(line)
            sys.exit(0 if "ok" in line else 1)
print("no answer from the board")
sys.exit(1)
