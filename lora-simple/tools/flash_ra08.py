"""ASR6601 ROM UART uploader; protocol referenced from ASR's tremo_loader.py.
No OTP/option-byte writes. Requires manual BOOT/RESET; does not toggle DTR/RTS.
"""
import argparse, hashlib, json, struct, sys, time, zlib
from pathlib import Path
import serial
from serial.tools import list_ports

ADDRESS = 0x08000000
class Protocol:
    def __init__(self, port): self.port = port
    def read_exact(self, n):
        data = bytearray()
        while len(data) < n:
            part = self.port.read(n - len(data))
            if not part: raise RuntimeError("No response. Enter BOOT/download mode and check UART0 wiring.")
            data.extend(part)
        return bytes(data)
    def request(self, command, data=b""):
        head = struct.pack("<BBH", 0xfe, command, len(data)) + data
        packet = head + struct.pack("<IB", zlib.crc32(head) & 0xffffffff, 0xef)
        self.port.reset_input_buffer()
        if self.port.write(packet) != len(packet): raise RuntimeError("Short serial write")
        head = self.read_exact(4)
        start, status, length = struct.unpack("<BBH", head)
        if start != 0xfe or length > 512: raise RuntimeError("Invalid response header")
        rest = self.read_exact(length + 5)
        crc, end = struct.unpack("<IB", rest[length:])
        if end != 0xef or crc != zlib.crc32(head + rest[:length]) & 0xffffffff:
            raise RuntimeError("Invalid response CRC/framing")
        if status: raise RuntimeError(f"Bootloader rejected command {command}: status {status}")
        return rest[:length]

def validate_image(path):
    data = path.read_bytes()
    if not 8 <= len(data) <= 128 * 1024: raise RuntimeError("Not a 128KB ASR6601CB image")
    sp, reset = struct.unpack("<II", data[:8])
    if not (0x20000000 < sp <= 0x20004000 and reset & 1 and ADDRESS <= (reset & ~1) < ADDRESS + len(data)):
        raise RuntimeError("Wrong image vector table/address")
    manifest = path.with_name("firmware-manifest.json")
    if not manifest.exists(): raise RuntimeError("firmware-manifest.json is missing")
    info = json.loads(manifest.read_text())
    if info.get("sha256") != hashlib.sha256(data).hexdigest(): raise RuntimeError("Firmware SHA-256 mismatch")
    return data

def program(protocol, data, progress=print):
    protocol.request(1)  # SYNC, at 921600 baud (ASR ROM default).
    protocol.request(16, struct.pack("<I", 115200))
    protocol.port.baudrate = 115200  # Slower, more tolerant of adapter/cable quality.
    protocol.request(4, struct.pack("<II", ADDRESS, (len(data) + 4095) & ~4095))
    for offset in range(0, len(data), 512):
        chunk = data[offset:offset + 512]
        protocol.request(3, struct.pack("<II", ADDRESS + offset, len(chunk)) + chunk)
        progress(f"Written {offset + len(chunk)}/{len(data)} bytes")
    protocol.request(5, struct.pack("<III", ADDRESS, len(data), zlib.crc32(data) & 0xffffffff))
    # Verification succeeded. Do not turn a failed reset into an unverified success.
    progress("Firmware written and CRC32 verified. Release BOOT and press RESET to run.")

def main():
    parser = argparse.ArgumentParser(description="Ra-08-Kit / ASR6601 firmware flasher")
    parser.add_argument("--port")
    parser.add_argument("--image", type=Path)
    parser.add_argument("--list-ports", action="store_true")
    args = parser.parse_args()
    ports = list(list_ports.comports())
    if args.list_ports:
        for p in ports: print(p.device, p.description)
        return 0
    if not args.image:
        parser.error("Specify --image tx/ra08_tx.bin or --image rx/ra08_rx.bin")
    data = validate_image(args.image)
    port = args.port
    if not port:
        if len(ports) == 1: port = ports[0].device
        else:
            for p in ports: print(p.device, p.description)
            raise RuntimeError("Specify --port COMx (no port or multiple ports found)")
    print("Ra-08-Kit / ASR6601 ONLY. Connect 3.3V UART adapter to UART0 (GPIO16 RX, GPIO17 TX).")
    print("Enter download mode: hold BOOT, tap RESET, release BOOT. Starting in 3 seconds...", flush=True)
    time.sleep(3)
    # Open with DTR/RTS deasserted. The Kit may use an external USB-UART adapter.
    uart = serial.Serial(port=None, baudrate=921600, timeout=5, write_timeout=5)
    uart.dtr = False; uart.rts = False; uart.port = port
    with uart:
        time.sleep(0.1)
        program(Protocol(uart), data)
    return 0

if __name__ == "__main__":
    try: sys.exit(main())
    except Exception as e:
        print("FAILED:", e, file=sys.stderr)
        sys.exit(1)
