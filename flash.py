import importlib.util
import subprocess
import sys

REQUIRED = {
    "can": "python-can",
    "cantools": "cantools",
    "libusb_package": "libusb-package",
    "usb": "pyusb",
    "gs_usb": "gs-usb",
}

def ensure_dependencies():
    missing = [pip for mod, pip in REQUIRED.items()
               if importlib.util.find_spec(mod) is None]
    if missing:
        print(f"Installing missing packages: {', '.join(missing)}")
        subprocess.check_call([sys.executable, "-m", "pip", "install", *missing])

ensure_dependencies()

import argparse
import os
import queue
import struct
import threading
import time
from datetime import datetime

import can
import cantools
import libusb_package

KB = 1024
MAX_FIRMWARE_SIZE = 448 * KB
MAX_IN_FLIGHT = 8           # frames allowed in the adapter's TX queue at once
FLASH_SPAM_SECONDS = 0.25   # duration of the 0x01 spam sent at the start of a flash
CHUNK_SIZE = 16 * KB        # must match Flash::CHUNK_SIZE on the node
CHUNK_WORDS = CHUNK_SIZE // 4
CHUNK_ACK_TIMEOUT = 5.0     # seconds to wait for the node to program a chunk

POLY = 0x04C11DB7
MASK = 0xFFFFFFFF

parser = argparse.ArgumentParser(description="CAN bootloader firmware uploader")
parser.add_argument("-l", "--list", action="store_true",
                    help="listen for announcing devices, print their names and exit")
parser.add_argument("-t", "--time", type=float, default=2.0,
                    help="seconds to listen when using -l (default: 2)")
parser.add_argument("-r", "--repeat", action="store_true",
                    help="spam a frame with data 0x01 on the bootloader ID until Ctrl+C")
parser.add_argument("-v", "--verbose", action="store_true",
                    help="print every control frame sent and received (except announces/writes)")
parser.add_argument("--gap-us", type=float, default=0.0,
                    help="minimum microseconds between WRITE frames (default: 0, no pacing)")
parser.add_argument("--no-echo-flow", action="store_true",
                    help="disable adapter TX-echo flow control")
parser.add_argument("--dbc", default="./bootloader.dbc", help="path to bootloader.dbc")
parser.add_argument("firmware", nargs="?", default="./firmware.bin",
                    help="firmware binary to upload (default: ./firmware.bin)")
args = parser.parse_args()

DBC_PATH = args.dbc
FIRMWARE_PATH = args.firmware
MESSAGE_NAME = "bootloader"   # DBC message (C++: bootloader_bootloader_*)
MUX_SIGNAL = "s0"             # multiplexer signal (C++: message.s0)


# ---------------------------------------------------------------------------
# Timing helpers
# ---------------------------------------------------------------------------
def ts():
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


class Step:
    """Prints a timestamp when a step starts and when it ends, with its duration."""

    def __init__(self, start_msg, end_msg=None):
        self.start_msg = start_msg
        self.end_msg = end_msg or start_msg + " done"

    def __enter__(self):
        self.t0 = time.perf_counter()
        print(f"[{ts()}] {self.start_msg}...")
        return self

    def __exit__(self, exc_type, exc, tb):
        dt = time.perf_counter() - self.t0
        if exc_type is None:
            print(f"[{ts()}] {self.end_msg} ({dt:.3f} s)")
        else:
            print(f"[{ts()}] {self.start_msg} FAILED after {dt:.3f} s")
        return False  # never swallow exceptions (sys.exit still works)


# ---------------------------------------------------------------------------
# DBC
# ---------------------------------------------------------------------------
try:
    db = cantools.database.load_file(DBC_PATH)
    dbc_msg = db.get_message_by_name(MESSAGE_NAME)
    mux_sig = dbc_msg.get_signal_by_name(MUX_SIGNAL)
except Exception as e:
    print(f"ERROR: Failed to load '{MESSAGE_NAME}' from {DBC_PATH}: {type(e).__name__}: {e}")
    sys.exit(1)

BASE_ID = dbc_msg.frame_id
IS_EXTENDED = dbc_msg.is_extended_frame

# Used when the DBC has no VAL_ table for s0. Must match the MUX_* values in shared.h.
MUX_OVERRIDE = {
    "MUX_ANNOUNCE": 1,
    "MUX_REQUEST": 2,
    "MUX_REQUEST_OK": 3,
    "MUX_ERASE": 4,
    "MUX_ERASE_OK": 5,
    "MUX_WRITE": 6,
    "MUX_WRITE_OK": 7,
}

if mux_sig.choices:
    MUX = {str(name): int(value) for value, name in mux_sig.choices.items()}
else:
    MUX = dict(MUX_OVERRIDE)


def mux(name: str) -> int:
    """Look up a multiplexer value by name (tolerates a missing/extra MUX_ prefix)."""
    for key, value in MUX.items():
        if key == name or key.removeprefix("MUX_") == name.removeprefix("MUX_"):
            return value
    print(f"ERROR: '{name}' not found in {MUX_SIGNAL} value table: {sorted(MUX)}")
    sys.exit(1)


MUX_ANNOUNCE = mux("MUX_ANNOUNCE")
MUX_REQUEST = mux("MUX_REQUEST")
MUX_REQUEST_OK = mux("MUX_REQUEST_OK")
MUX_ERASE = mux("MUX_ERASE")
MUX_ERASE_OK = mux("MUX_ERASE_OK")
MUX_WRITE = mux("MUX_WRITE")
MUX_WRITE_OK = mux("MUX_WRITE_OK")


def signals_for(mux_value: int):
    """Names of the signals that exist in the frame for a given multiplexer value."""
    names = []
    for sig in dbc_msg.signals:
        ids = sig.multiplexer_ids
        if sig.name == MUX_SIGNAL or ids is None or mux_value in ids:
            names.append(sig.name)
    return names


def pack(mux_value: int, **values) -> can.Message:
    """Encode a bootloader frame; values not used by this mux are ignored."""
    data = {MUX_SIGNAL: mux_value}
    for name in signals_for(mux_value):
        if name != MUX_SIGNAL:
            data[name] = values.get(name, 0)
    payload = dbc_msg.encode(data, strict=True)
    return can.Message(arbitration_id=BASE_ID, data=payload, is_extended_id=IS_EXTENDED)


def unpack(msg: can.Message):
    """Decode a received frame into a dict of raw values, or None if it isn't ours."""
    if msg.arbitration_id != BASE_ID:
        return None
    try:
        return dbc_msg.decode(bytes(msg.data), decode_choices=False, scaling=False)
    except Exception:
        return None


def describe(msg: can.Message) -> str:
    """Human-readable frame: id, raw bytes and (if it decodes) the DBC signals."""
    text = f"id=0x{msg.arbitration_id:X} data={bytes(msg.data).hex(' ')}"
    try:
        text += f" -> {dbc_msg.decode(bytes(msg.data), decode_choices=False, scaling=False)}"
    except Exception as e:
        text += f" -> (decode failed: {e})"
    return text


# ---------------------------------------------------------------------------
# CAN bus
# ---------------------------------------------------------------------------
dll_dir = os.path.dirname(libusb_package.get_library_path())
os.environ["PATH"] = dll_dir + os.pathsep + os.environ["PATH"]

try:
    bus = can.Bus(interface="gs_usb", channel=0, index=0, bitrate=1000000)

except can.exceptions.CanInterfaceNotImplementedError as e:
    print(f"ERROR: CAN interface 'gs_usb' is not supported or not available: {e}")
    sys.exit(1)

except can.exceptions.CanInitializationError as e:
    print(f"ERROR: Failed to initialize CAN interface: {e}")
    sys.exit(1)

except OSError as e:
    print(f"ERROR: Operating system error while accessing CAN adapter: {e}")
    sys.exit(1)

except Exception as e:
    print(f"ERROR: Unexpected failure while initializing CAN bus: {type(e).__name__}: {e}")
    sys.exit(1)

rx_queue: "queue.Queue[can.Message]" = queue.Queue(maxsize=1024)
stop_event = threading.Event()

# Flow control: the adapter echoes each frame once it has gone out on the bus.
# We allow at most MAX_IN_FLIGHT un-echoed frames so its TX queue can't overflow.
in_flight = threading.BoundedSemaphore(MAX_IN_FLIGHT)
use_echo = not args.no_echo_flow


def reader():
    while not stop_event.is_set():
        try:
            m = bus.recv(timeout=0.1)
        except can.CanError:
            continue

        if m is None or m.is_remote_frame:
            continue

        if not m.is_rx:
            # TX echo: a frame we sent has left the adapter
            try:
                in_flight.release()
            except ValueError:
                pass
            continue

        try:
            rx_queue.put_nowait(m)
        except queue.Full:
            # Drop the oldest frame so the reader never blocks
            try:
                rx_queue.get_nowait()
            except queue.Empty:
                pass
            rx_queue.put_nowait(m)


reader_thread = threading.Thread(target=reader, daemon=True)
reader_thread.start()


def clear_rx():
    """Discard any frames received before now."""
    while True:
        try:
            rx_queue.get_nowait()
        except queue.Empty:
            return


def send_message(msg, timeout=2.0, quiet=False) -> bool:
    global use_echo
    deadline = time.time() + timeout
    acquired = False

    if use_echo:
        acquired = in_flight.acquire(timeout=0.5)
        if not acquired:
            print("\nWARNING: no TX echoes from adapter; disabling echo flow control "
                  "(use --gap-us to pace instead)")
            use_echo = False

    while time.time() < deadline:
        try:
            bus.send(msg)
            if args.verbose and not quiet:
                print(f"TX {describe(msg)}")
            return True

        except can.CanError:
            time.sleep(0.0005)

        except Exception as e:
            print(f"ERROR: Unexpected failure while sending CAN message: {type(e).__name__}: {e}")
            sys.exit(1)

    if acquired:
        in_flight.release()  # frame never went out, so no echo will come
    return False


def wait_response(accept_mux, token, timeout=None):
    """Wait for a bootloader frame whose mux is in accept_mux and whose token matches.

    token=None accepts any token. Other traffic (e.g. periodic announce
    frames) is skipped.
    """
    deadline = None if timeout is None else time.time() + timeout

    while True:
        remaining = None if deadline is None else deadline - time.time()
        if remaining is not None and remaining <= 0:
            return None

        try:
            msg = rx_queue.get(timeout=remaining)
        except queue.Empty:
            return None

        decoded = unpack(msg)
        if args.verbose and not (decoded and decoded.get(MUX_SIGNAL) == MUX_ANNOUNCE):
            print(f"RX {describe(msg)}")
        if decoded is None:
            continue
        if decoded[MUX_SIGNAL] not in accept_mux:
            continue
        if token is None or decoded.get("token", token) == token:
            return decoded


# ---------------------------------------------------------------------------
# Firmware
# ---------------------------------------------------------------------------
def stm32_crc(words, init=0xFFFFFFFF):
    """Emulates the STM32F4 hardware CRC unit.
    words: iterable of 32-bit ints (what you'd write to CRC->DR)."""
    crc = init                      # CRC->CR = CRC_CR_RESET
    for w in words:                 # CRC->DR = data[i]
        crc ^= (w & MASK)
        for _ in range(32):
            if crc & 0x80000000:
                crc = ((crc << 1) ^ POLY) & MASK
            else:
                crc = (crc << 1) & MASK
    return crc                      # read CRC->DR


def stm32_crc_bytes(buf, init=0xFFFFFFFF):
    """Same, but from a byte buffer laid out as it would be in MCU memory
    (little-endian words). Length must be a multiple of 4."""
    if len(buf) % 4:
        raise ValueError("length must be a multiple of 4")
    words = struct.unpack(f"<{len(buf)//4}I", buf)
    return stm32_crc(words, init)


def read_firmware():
    with open(FIRMWARE_PATH, "rb") as f:
        data = f.read()

    # Pad the data with FF bytes to 4-byte alignment
    data += b"\xFF" * (-len(data) % 4)

    if len(data) > MAX_FIRMWARE_SIZE:
        raise ValueError(f"Firmware larger than {MAX_FIRMWARE_SIZE} bytes ({len(data)} bytes)")

    words = [
        int.from_bytes(data[i:i + 4], "little")
        for i in range(0, len(data), 4)
    ]

    return words, len(words), stm32_crc(words)


def upload(words, token):
    total = len(words)
    step = 10                     # print every 10 %
    next_percent = step
    last_time = time.perf_counter()
    last_index = 0

    gap = args.gap_us / 1e6
    next_send = time.perf_counter()

    for i, word in enumerate(words):
        if gap:
            while time.perf_counter() < next_send:
                pass
            next_send = time.perf_counter() + gap

        msg = pack(MUX_WRITE, index=i, word=word, token=token)

        if not send_message(msg, quiet=True):
            print("Failed to upload firmware")
            sys.exit(1)

        # After each full chunk the node programs flash with interrupts off and
        # acks with WRITE_OK; don't send more until it has. The final (possibly
        # partial) chunk is acked by the completion WRITE_OK, awaited in main().
        if (i + 1) % CHUNK_WORDS == 0 and i + 1 < total:
            if wait_response({MUX_WRITE_OK}, token, timeout=CHUNK_ACK_TIMEOUT) is None:
                print(f"No ack for chunk ending at word {i} "
                      "(node missed frames or failed to program flash)")
                sys.exit(1)

        percent = (i + 1) * 100 // total
        if percent >= next_percent:
            now = time.perf_counter()
            frames = i + 1 - last_index
            kbps = frames * len(msg.data) * 8 / (now - last_time) / 1000
            print(f"[{ts()}] {percent:3d}%  {(i + 1) * 4:>7} / {total * 4} bytes  "
                  f"{kbps:.1f} Kbps", flush=True)
            last_time = now
            last_index = i + 1
            next_percent = (percent // step + 1) * step


def main():
    t_total = time.perf_counter()

    with Step("Reading firmware / computing CRC", "CRC computed"):
        words, size, crc = read_firmware()
    print(f"Size: {size} words ({size * 4} bytes)")
    print(f"CRC: {crc} (0x{crc:08X})")

    # Spam 0x01 for 250 ms at the start of the flash
    with Step(f"Spamming 0x01 for {FLASH_SPAM_SECONDS * 1000:.0f} ms", "Spam finished"):
        spam(FLASH_SPAM_SECONDS)
    clear_rx()

    # Step 1: REQUEST (word count + crc). The node replies with the session token.
    with Step("Sending REQUEST", "REQUEST sent"):
        if not send_message(pack(MUX_REQUEST, size=len(words), crc=crc)):
            print("Failed to send REQUEST")
            sys.exit(1)

    with Step("Waiting for response from node", "Node responded"):
        response = wait_response({MUX_REQUEST_OK}, None, timeout=1.0)
        if response is None:
            print("No response from node (is it in the bootloader and announcing?)")
            print("Re-run with -v to see the frames on the bus.")
            sys.exit(1)

    token = response.get("token", 0)
    print(f"Session token: 0x{token:08X}")

    # Step 2: ERASE
    clear_rx()
    with Step("Sending ERASE", "ERASE sent"):
        if not send_message(pack(MUX_ERASE, token=token)):
            print("Failed to send ERASE")
            sys.exit(1)

    with Step("Erasing flash", "Erased flash"):
        if wait_response({MUX_ERASE_OK}, token, timeout=15.0) is None:
            print("No response after erasing flash. Enter recovery mode and try again.")
            sys.exit(1)

    # Step 3: WRITE every word
    clear_rx()
    t_up = time.perf_counter()
    with Step("Uploading", "Upload sent"):
        upload(words, token)
    up_time = time.perf_counter() - t_up

    # The node replies once it has received the last word.
    with Step("Waiting for write confirmation", "Write confirmed"):
        if wait_response({MUX_WRITE_OK}, token, timeout=10.0) is None:
            print("No completion response from node")
            sys.exit(1)
    print("Upload complete")

    print(f"[{ts()}] Total: {time.perf_counter() - t_total:.3f} s "
          f"(upload {up_time:.3f} s, avg {size * 4 * 8 / up_time / 1000:.1f} Kbps payload)")


def decode_char(v: int) -> str:
    """Inverse of the node's 6-bit encodeChar(): 1-26 A-Z, 27-36 0-9, 37 _, 38 -, 39 space."""
    if 1 <= v <= 26:
        return chr(ord("A") + v - 1)
    if 27 <= v <= 36:
        return chr(ord("0") + v - 27)
    return {37: "_", 38: "-", 39: " "}.get(v, "")  # 0 = padding


def listen(duration: float):
    """Print every device that announces itself within `duration` seconds."""
    clear_rx()
    seen = {}
    print(f"Listening for {duration:.1f}s...")
    deadline = time.time() + duration

    while True:
        remaining = deadline - time.time()
        if remaining <= 0:
            break
        try:
            msg = rx_queue.get(timeout=remaining)
        except queue.Empty:
            break

        try:
            d = dbc_msg.decode(bytes(msg.data), decode_choices=False)
        except Exception:
            continue

        if d.get(MUX_SIGNAL) != MUX_ANNOUNCE:
            continue

        name = "".join(decode_char(int(d.get(f"c{i}", 0))) for i in range(8)).strip()
        key = (msg.arbitration_id, name)
        if key not in seen:
            print(f"  {name or '(unnamed)'}  (id 0x{msg.arbitration_id:X})")
        seen[key] = d.get("cpu_temperature")

    if not seen:
        print("No devices found")
    else:
        print(f"{len(seen)} device(s) found")


def spam(duration=None):
    """Send a single-byte 0x01 frame as fast as possible.

    Runs until Ctrl+C, or for `duration` seconds if given.
    """
    msg = can.Message(arbitration_id=0x01, is_extended_id=IS_EXTENDED)
    sent = 0
    t0 = time.perf_counter()
    deadline = None if duration is None else t0 + duration
    try:
        while deadline is None or time.perf_counter() < deadline:
            if send_message(msg, quiet=True):
                sent += 1
            else:
                print("\nSend failed (adapter queue stuck?)")
                break
    except KeyboardInterrupt:
        pass
    dt = time.perf_counter() - t0
    print(f"\nSent {sent} frames in {dt:.2f} s ({sent / dt:.0f} frames/s)")


try:
    if args.repeat:
        spam()
    elif args.list:
        listen(args.time)
    else:
        main()
finally:
    stop_event.set()
    reader_thread.join(timeout=1.0)
    bus.shutdown()
