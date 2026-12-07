#!/usr/bin/env python3
"""Live plotter and recorder for the XIAO -> S3 -> Mac sample stream (BINARY version).

HOW THE DATA GETS HERE
    Each XIAO samples at SAMPLE_RATE samples/s (2,000) and sends packets of BATCH_SIZE
    samples (20) over BLE to the ESP32-S3. The S3 wraps each packet in a binary "frame"
    and sends it to this Mac over the serial port PORT. This program reads those frames,
    checks them, plots them live and records every sample to a CSV file.

FRAME FORMAT (must match S3_BLE_Binary_Client.ino)
    byte 0       0xA5        sync byte 1 } every frame starts with these two bytes
    byte 1       0x5A        sync byte 2 }
    byte 2       type        1 = samples, 2 = text message
    byte 3       N           payload length in bytes (so at most 255)
    bytes 4..    payload     N bytes
    last byte    checksum    (type + N + sum of payload bytes) & 0xFF

    Samples payload (type 1), little-endian:
        uint8   module          which XIAO (1 or 2)
        uint32  first_counter   sample number of the first value (+1 per sample)
        uint64  t0_us           time of the first value, microseconds on that XIAO's clock
        uint16  period_us       microseconds between values (500 at 2,000 samples/s)
        uint8   count           how many values follow (BATCH_SIZE = 20)
        int24 x count           the 24-bit SIGNED values, 3 bytes each, little-endian
                                (two's complement, as the ADS1291 produces them)
    With 20 values: 16-byte header + 60 bytes of values = 76-byte payload, 81-byte frame.

    The app works out the value size from the payload length, so frames with 2-byte
    (16-bit, e.g. the old 12-bit test) values are still read correctly while the XIAO
    and S3 sketches are being updated.

    Text payload (type 2): an ASCII message from the S3 (connections, debug, and a
    once-per-second heartbeat). Printed in this terminal and shown in the plot title.

DEBUG OUTPUT
    The terminal gets a debug line every second (bytes received, frames, junk bytes,
    checksum errors, samples per module). Every debug block is marked "# DEBUG" so you
    can delete it later.

Setup (once):
    python3 -m pip install pyserial matplotlib scipy numpy

Use:
    python3 emg_app.py                      # plot live and record
    python3 emg_app.py --filter             # same, but plot the filtered signal
    python3 emg_app.py --open recordings/rec_20261206_190000.csv            # reopen a recording
    python3 emg_app.py --open recordings/rec_20261206_190000.csv --filter   # raw vs filtered

Close the plot window to stop. Every recording is a .csv (the samples) plus a .json
(the settings), saved in a "recordings" folder next to where you run it.
The CSV always holds the raw values. Filtering only changes what is plotted.
"""

# ---------------------------------------------------------------------------
# Imports
# ---------------------------------------------------------------------------
import argparse       # command-line options (--filter, --open, ...)
import collections    # deque: a list that drops its oldest items when full (the plot window)
import csv            # writing / reading the recording files
import json           # the settings file saved next to each recording
import os             # making the "recordings" folder, checking files exist
import struct         # unpacking binary numbers from the frames
import threading      # reading the port in the background while the plot redraws
import time           # timestamps and sleeping

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from scipy import signal

# ---------------------------------------------------------------------------
# Settings
# ---------------------------------------------------------------------------
PORT = "/dev/cu.usbmodem5C834082531"   # the S3's serial port (hardcoded)
BAUD = 921600                          # MUST MATCH SERIAL_BAUD in S3_BLE_Binary_Client.ino
                                       # (ignored by the S3's built-in USB, but keep them equal)
SAMPLE_RATE = 2000                     # samples/s per module. MUST MATCH SAMPLE_RATE_HZ on the XIAOs.
                                       # Every packet carries its real rate; the app warns if they differ.
BATCH_SIZE = 20                        # samples per packet the XIAOs are expected to send.
                                       # The app reads any count; it only warns if this differs.
VALUE_BITS = 24                        # resolution the XIAOs are expected to send (ADS1291 = 24-bit)
MODULES = [1, 2]                       # module numbers to expect (XIAO 1 and XIAO 2)
SOURCE = "ESP32-S3 hub, binary frames, 24-bit values, 2,000 samples/s, batches of 20"
WINDOW = SAMPLE_RATE * 5               # plot the last 5 seconds of each module
PLOT_POINTS = 2000                     # most dots drawn per plot (more only slows the redraw)
DISCONNECT_S = 0.2                     # no data from a module for this long = "disconnected"
                                       # (stretched automatically for modules that send slowly)

# Frame constants (must match the S3 sketch)
SYNC = b"\xA5\x5A"                     # the two bytes that start every frame
FRAME_SAMPLES = 1                      # frame type: samples
FRAME_TEXT = 2                         # frame type: text message
# Samples payload header: module(B=uint8), first_counter(I=uint32), t0_us(Q=uint64),
# period_us(H=uint16), count(B=uint8).  "<" = little-endian, no padding.  16 bytes.
SAMPLES_HEADER = struct.Struct("<BIQHB")

# Digital filter settings (team decision: keep the 20 to 500 Hz EMG band)
HIGHPASS_HZ = 20           # removes slow drift and motion artifacts
LOWPASS_HZ = 500           # removes noise above the EMG band
NOTCH_HZ = 60              # power-line hum: 60 Hz in the US, 50 Hz in Europe and Asia
NOTCH_Q = 30               # notch sharpness: higher = narrower notch
HARMONICS = 1              # how many hum frequencies to notch: 1 = just 60, 3 = 60, 120, 180
# NOTE: a 5 Hz test sine wave is BELOW the 20 Hz high-pass, so with --filter it is
# (correctly) removed and the filtered plot looks nearly flat. Use the raw view to test.


# ---------------------------------------------------------------------------
# Filtering
# ---------------------------------------------------------------------------
def make_filter(fs, mains=None, harmonics=None):
    """Build the filter chain for sample rate fs, as one list of second-order sections.

    mains: hum frequency to notch (default NOTCH_HZ). harmonics: how many multiples of it.
    Second-order sections ("sos") are the numerically safe way to chain IIR filters.
    """
    mains = NOTCH_HZ if mains is None else mains
    harmonics = HARMONICS if harmonics is None else harmonics
    if LOWPASS_HZ < fs / 2:
        # Normal case: band-pass that keeps HIGHPASS_HZ..LOWPASS_HZ (needs fs above 1,000)
        band = signal.butter(4, [HIGHPASS_HZ, LOWPASS_HZ], btype="bandpass", fs=fs, output="sos")
    else:
        # A low-pass must sit below half the sample rate (the Nyquist frequency).
        # At 1000 samples/s, Nyquist is 500 Hz, so a 500 Hz low-pass has no room: high-pass only.
        print(f"Note: {fs} samples/s is too slow for a {LOWPASS_HZ} Hz low-pass; using high-pass only.")
        band = signal.butter(4, HIGHPASS_HZ, btype="highpass", fs=fs, output="sos")
    stages = [band]
    for k in range(1, harmonics + 1):
        f0 = mains * k                     # 60, 120, 180, ...
        if f0 >= fs / 2:                   # can't notch above Nyquist
            print(f"Note: {fs} samples/s is too slow for a {f0} Hz notch; skipping it.")
            break
        b, a = signal.iirnotch(f0, NOTCH_Q, fs=fs)
        stages.append(signal.tf2sos(b, a))  # convert to second-order-section form
    return np.vstack(stages)               # one combined filter


def filter_label(mains=None, harmonics=None):
    """Human-readable description of the filter, for plot titles and the settings file."""
    mains = NOTCH_HZ if mains is None else mains
    harmonics = HARMONICS if harmonics is None else harmonics
    notches = ", ".join(str(mains * k) for k in range(1, harmonics + 1))
    return f"filtered: {HIGHPASS_HZ}-{LOWPASS_HZ} Hz band-pass + notch at {notches} Hz"


class LiveFilter:
    """Filters a stream in chunks, remembering where it left off between chunks.

    A filter has internal memory ("state"). Keeping it between chunks makes the
    chunked result identical to filtering the whole stream at once.
    """

    def __init__(self, sos):
        self.sos = sos
        self.state = None          # no memory yet

    def reset(self):
        self.state = None          # forget the past (used after a module restarts)

    def process(self, values):
        x = np.asarray(values, dtype=float)
        if self.state is None:
            # Start the filter as if the signal had always been at the first value,
            # which avoids a big jump at the start.
            self.state = signal.sosfilt_zi(self.sos) * x[0]
        y, self.state = signal.sosfilt(self.sos, x, zi=self.state)
        return y


# ---------------------------------------------------------------------------
# Binary frame parser
# ---------------------------------------------------------------------------
class FrameParser:
    """Turns the raw byte stream from the serial port into complete, checked frames.

    Bytes arrive in arbitrary pieces (a read can end in the middle of a frame), so
    unfinished bytes are kept in self.buf until the rest arrives.
    Anything that isn't a valid frame (for example the S3's boot messages, which it
    prints at a different baud rate when it resets) is skipped and counted as junk.
    """

    def __init__(self):
        self.buf = bytearray()      # bytes received but not yet turned into frames
        self.junk_bytes = 0         # bytes skipped because they weren't part of a frame
        self.checksum_errors = 0    # frames rejected because their checksum was wrong

    def feed(self, data):
        """Add newly received bytes; return a list of (type, payload) for every complete frame."""
        self.buf += data
        frames = []
        while True:
            # 1. Find the start of the next frame.
            start = self.buf.find(SYNC)
            if start < 0:
                # No frame start anywhere. Throw everything away, except a last 0xA5 that
                # might be the first half of a sync pair whose second half hasn't arrived yet.
                keep = 1 if self.buf[-1:] == SYNC[:1] else 0
                self.junk_bytes += len(self.buf) - keep
                del self.buf[: len(self.buf) - keep]
                break
            if start > 0:
                self.junk_bytes += start           # bytes before the frame start are junk
                del self.buf[:start]

            # 2. Need the 4-byte header (sync, sync, type, length) before going on.
            if len(self.buf) < 4:
                break
            ftype = self.buf[2]
            length = self.buf[3]
            total = 4 + length + 1                 # header + payload + checksum
            if len(self.buf) < total:
                break                              # rest of the frame hasn't arrived yet

            # 3. Check the checksum.
            payload = bytes(self.buf[4 : 4 + length])
            checksum = (ftype + length + sum(payload)) & 0xFF
            if checksum != self.buf[4 + length]:
                # Damaged, or 0xA5 0x5A just happened to appear in junk. Skip one byte
                # and search again, so a real frame right after isn't lost.
                self.checksum_errors += 1
                del self.buf[:1]
                continue

            # 4. Good frame.
            frames.append((ftype, payload))
            del self.buf[:total]
        return frames


def decode_int24(data, count):
    """count signed 24-bit little-endian values (3 bytes each) -> list of Python ints.

    Each value is byte0 + byte1*256 + byte2*65536. If the top bit is set (value at or
    above 0x800000), it is negative in two's complement, so 2**24 is subtracted:
    0xFFFFFF -> -1, 0x800000 -> -8,388,608, 0x7FFFFF -> +8,388,607.
    """
    b = np.frombuffer(data, dtype=np.uint8, count=3 * count).reshape(count, 3).astype(np.int32)
    v = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
    v = np.where(v & 0x800000, v - 0x1000000, v)
    return v.tolist()


def unpack_samples(payload):
    """Decode a samples payload.

    Returns (module, first_counter, t0_us, period_us, values, bits), or None if the
    payload length doesn't fit its own count field. The value size comes from the
    length: 3 bytes per value = 24-bit signed (current format), 2 bytes = 16-bit
    unsigned (the old 12-bit test format).
    """
    if len(payload) < SAMPLES_HEADER.size:
        return None
    module, first, t0, period, count = SAMPLES_HEADER.unpack_from(payload, 0)
    value_bytes = len(payload) - SAMPLES_HEADER.size
    if count == 0:
        return None
    if value_bytes == 3 * count:
        values = decode_int24(payload[SAMPLES_HEADER.size:], count)
        bits = 24
    elif value_bytes == 2 * count:
        values = list(struct.unpack_from(f"<{count}H", payload, SAMPLES_HEADER.size))   # count x uint16
        bits = 16
    else:
        return None
    return module, first, t0, period, values, bits


# ---------------------------------------------------------------------------
# Live mode: read, check, record and plot
# ---------------------------------------------------------------------------
def live(use_filter=False, port=None):
    import serial   # imported here so --open works without pyserial installed
    global PORT
    PORT = port or PORT                  # --port overrides the hardcoded one

    # ----- Open the port -----
    print(f"[DEBUG] opening {PORT} at {BAUD} baud ...")                         # DEBUG
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.05)
    except serial.SerialException as e:
        raise SystemExit(f"Could not open {PORT}: {e}\n"
                         "Is the S3 plugged in? Is the Arduino Serial Monitor (or screen/miniterm) "
                         "still open? Only one program can use the port at a time.")
    time.sleep(2)                    # opening the port can reset the S3; let it boot
    print(f"[DEBUG] port open. {ser.in_waiting} bytes arrived during the 2 s startup wait "
          f"(these are discarded).")                                              # DEBUG
    ser.reset_input_buffer()         # start clean: drop boot messages and half frames

    # ----- Recording files -----
    os.makedirs("recordings", exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = f"recordings/rec_{stamp}.csv"
    meta = {
        "source": SOURCE,
        "sample_rate_hz": SAMPLE_RATE,
        "batch_size": BATCH_SIZE,
        "value_bits": VALUE_BITS,
        "modules": MODULES,
        "units": f"raw {VALUE_BITS}-bit signed counts as sent by the XIAOs",
        "port": PORT,
        "baud": BAUD,
        "started": stamp,
        "csv_values": "raw (unfiltered)",
        "wire_format": "binary frames: A5 5A type len payload checksum",
        "display": filter_label() if use_filter else "raw",
    }
    with open(path.replace(".csv", ".json"), "w") as f:
        json.dump(meta, f, indent=2)
    out = open(path, "w", newline="")
    writer = csv.writer(out)
    # One row per sample. arrival_time_s = seconds since this program started (Mac clock);
    # board_time_us = when the XIAO took the sample (XIAO clock).
    writer.writerow(["arrival_time_s", "module", "counter", "value", "board_time_us", "flag"])

    # ----- Shared state between the reader thread and the plot -----
    buf = {m: collections.deque(maxlen=WINDOW) for m in MODULES}   # (counter, value) points to plot
    stats = {m: dict(last=None,          # last counter seen
                     received=0,         # samples received
                     missing=0,          # samples skipped by the counter (lost somewhere)
                     repeats=0,          # same counter twice
                     restarts=0,         # counter went backwards (XIAO rebooted)
                     disconnects=0,      # times the module went silent
                     connected=None,     # None = never heard from, True/False after
                     last_seen=None,     # Mac time of the last sample
                     gap=None,           # typical time between this module's frames
                     rate_start=None,    # (counter, board time) at the start of rate measurement
                     rate_end=None,      # (counter, board time) most recently
                     rate_warned=False,  # DEBUG: already warned about a rate mismatch?
                     format_warned=False)  # DEBUG: already warned about batch size / bits?
             for m in MODULES}
    state = {"board_report": "",         # latest text message from the S3 (shown in the title)
             "status_lines": [],         # first 200 text messages, saved to the log file
             "bad_frames": 0,            # frames with a valid checksum but nonsense content
             "unknown_modules": 0}       # samples for a module not in MODULES
    lock = threading.Lock()              # stops the reader and the plot touching buf/stats at once
    stop = threading.Event()             # set when the window closes; tells the reader to finish
    filters = {m: LiveFilter(make_filter(SAMPLE_RATE)) for m in MODULES} if use_filter else None
    parser = FrameParser()
    t0 = time.time()                     # program start, for arrival_time_s

    def classify(m, c):
        """Compare counter c with the last one from module m; return a flag for the CSV."""
        s = stats[m]
        last, flag = s["last"], "ok"
        if last is not None:
            if c == last:
                s["repeats"] += 1
                flag = "repeat"
            elif c > last + 1:
                s["missing"] += c - last - 1
                flag = f"gap_{c - last - 1}"      # this many samples never arrived
            elif c < last:
                if c >= BATCH_SIZE and last - c < 10 * BATCH_SIZE:
                    # A small step back: an old sample arriving again (e.g. a frame sent twice),
                    # not a reboot. Count it as a repeat and keep the stream as it is.
                    s["repeats"] += 1
                    s["received"] += 1
                    return "repeat"
                s["restarts"] += 1                # back to (near) 0: the XIAO rebooted
                flag = "restart"
                buf[m].clear()                    # old points don't belong to the new stream
                s["rate_start"] = None            # measure the rate fresh
                if filters:
                    filters[m].reset()            # a new stream starts the filter fresh
        s["last"] = c
        s["received"] += 1
        return flag

    # ----- Job 1 (background thread): read, check and save every sample -----
    def reader():
        dbg_last = time.time()                                      # DEBUG
        dbg = dict(bytes=0, samples_frames=0, text_frames=0,       # DEBUG
                   per_module={m: 0 for m in MODULES})              # DEBUG
        while not stop.is_set():
            data = ser.read(ser.in_waiting or 1)   # everything waiting, or wait briefly for 1 byte
            dbg["bytes"] += len(data)                                # DEBUG
            batch = {m: [] for m in MODULES}       # this read's new points, filtered together below

            for ftype, payload in parser.feed(data):
                now = time.time()

                # --- Text message from the S3 ---
                if ftype == FRAME_TEXT:
                    msg = payload.decode("ascii", errors="replace")
                    print(f"[S3] {msg}")
                    dbg["text_frames"] += 1                          # DEBUG
                    state["board_report"] = msg
                    if len(state["status_lines"]) < 200:
                        state["status_lines"].append(msg)
                    continue

                # --- Anything other than samples: unknown frame type ---
                if ftype != FRAME_SAMPLES:
                    state["bad_frames"] += 1
                    continue

                # --- Samples ---
                decoded = unpack_samples(payload)
                if decoded is None:
                    state["bad_frames"] += 1
                    continue
                m, first, t_first, period, values, bits = decoded
                if m not in stats:
                    state["unknown_modules"] += len(values)
                    continue
                dbg["samples_frames"] += 1                           # DEBUG
                dbg["per_module"][m] += len(values)                  # DEBUG

                with lock:
                    s = stats[m]
                    # DEBUG: check the XIAO's real rate against SAMPLE_RATE (warn once per module)
                    if period and not s["rate_warned"] and round(1e6 / period) != SAMPLE_RATE:   # DEBUG
                        print(f"[DEBUG] WARNING: module {m} sends {1e6 / period:.0f} samples/s "
                              f"but SAMPLE_RATE = {SAMPLE_RATE}. Make them match.")             # DEBUG
                        s["rate_warned"] = True                                                 # DEBUG
                    # DEBUG: check batch size and value size against the settings (warn once)
                    if not s["format_warned"] and (len(values) != BATCH_SIZE or bits != VALUE_BITS):  # DEBUG
                        print(f"[DEBUG] NOTE: module {m} sends {len(values)} values per packet "
                              f"at {bits} bits; settings expect {BATCH_SIZE} at {VALUE_BITS}. "
                              f"Data is still read correctly.")                                 # DEBUG
                        s["format_warned"] = True                                               # DEBUG

                    # Connection tracking: how far apart this module's frames arrive
                    if s["connected"]:
                        gap = now - s["last_seen"]
                        s["gap"] = gap if s["gap"] is None else 0.9 * s["gap"] + 0.1 * gap
                    if s["connected"] is False:          # data again after a silence
                        writer.writerow([f"{now - t0:.4f}", m, "", "", "", "reconnect"])
                    s["connected"], s["last_seen"] = True, now

                    # One CSV row and one plot point per sample in the frame
                    for i, v in enumerate(values):
                        c = first + i                    # this sample's counter
                        tb = t_first + i * period        # this sample's XIAO time
                        flag = classify(m, c)
                        if flag != "repeat":
                            # Real sample rate from the XIAO's own clock
                            if s["rate_start"] is None:
                                s["rate_start"] = (c, tb)
                            s["rate_end"] = (c, tb)
                        if flag == "restart":
                            batch[m].clear()             # points from before the restart are gone
                        if flag != "repeat":
                            batch[m].append((c, v))
                        writer.writerow([f"{now - t0:.4f}", m, c, v, tb, flag])   # always raw

            # --- Silence check: did a module stop sending? ---
            now = time.time()
            with lock:
                for m in MODULES:
                    s = stats[m]
                    # Allow 3x the module's usual gap, but at least DISCONNECT_S
                    limit = DISCONNECT_S if s["gap"] is None else max(DISCONNECT_S, 3 * s["gap"])
                    if s["connected"] and s["gap"] is not None and now - s["last_seen"] > limit:
                        s["connected"] = False
                        s["disconnects"] += 1
                        writer.writerow([f"{now - t0:.4f}", m, "", "", "", "disconnect"])
                # --- Hand this read's points to the plot (filtered if asked) ---
                for m, pts in batch.items():
                    if not pts:
                        continue
                    counters = [c for c, _ in pts]
                    vals = filters[m].process([v for _, v in pts]) if filters else [v for _, v in pts]
                    buf[m].extend(zip(counters, vals))

            # DEBUG: one summary line per second in the terminal
            if now - dbg_last >= 1.0:                                                          # DEBUG
                secs = now - dbg_last                                                          # DEBUG
                per_mod = ", ".join(f"module {m}: {n / secs:.0f} samples/s"
                                    for m, n in dbg["per_module"].items())                     # DEBUG
                print(f"[DEBUG] {dbg['bytes'] / secs:.0f} bytes/s | "
                      f"{dbg['samples_frames'] / secs:.0f} sample frames/s, "
                      f"{dbg['text_frames']} text frames | {per_mod} | "
                      f"junk bytes {parser.junk_bytes}, checksum errors {parser.checksum_errors}, "
                      f"bad frames {state['bad_frames']}")                                      # DEBUG
                if dbg["bytes"] == 0:                                                          # DEBUG
                    print("[DEBUG] NOTHING received from the port in the last second. "
                          "Check the S3 is running S3_BLE_Binary_Client.ino and BAUD matches.") # DEBUG
                dbg_last = now                                                                 # DEBUG
                dbg.update(bytes=0, samples_frames=0, text_frames=0,
                           per_module={m: 0 for m in MODULES})                                 # DEBUG

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    # ----- Job 2 (main thread): the plot. It never reads the port, so a slow
    # redraw can't hold up the data. -----
    fig, axes = plt.subplots(len(MODULES), 1, sharex=False, figsize=(10, 6))
    lines = {}
    for ax, m in zip(axes, MODULES):
        (lines[m],) = ax.plot([], [], linewidth=0.8)
        ax.set_ylabel(f"Module {m}\n{'filtered' if use_filter else 'raw'} value (counts)")
    axes[-1].set_xlabel("sample number")

    def update(_):
        """Called ~10 times per second by matplotlib to redraw."""
        for ax, m in zip(axes, MODULES):
            with lock:
                points = list(buf[m])     # copy, so the reader can keep adding meanwhile
                s = dict(stats[m])
            if points:
                step = max(1, len(points) // PLOT_POINTS)   # thin out to at most PLOT_POINTS dots
                xs, ys = zip(*points[::step])
                lines[m].set_data(xs, ys)
                ax.relim()
                ax.autoscale_view()
            status = {None: "waiting", True: "connected", False: "DISCONNECTED"}[s["connected"]]
            rate = ""
            if s["rate_start"] and s["rate_end"] and s["rate_end"][1] > s["rate_start"][1]:
                made = s["rate_end"][0] - s["rate_start"][0]           # samples made
                secs = (s["rate_end"][1] - s["rate_start"][1]) / 1e6   # XIAO time passed
                rate = f", board rate {made / secs:.1f}/s"
            ax.set_title(
                f"Module {m} {status}: received {s['received']}, missing {s['missing']}, "
                f"repeated {s['repeats']}, restarts {s['restarts']}, "
                f"disconnects {s['disconnects']}{rate}",
                fontsize=9,
            )
        fig.suptitle(
            f"Recording to {path}    checksum errors: {parser.checksum_errors}    "
            f"{filter_label() if use_filter else 'raw'}\n{state['board_report']}",
            fontsize=8,
        )
        return []

    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841 (must stay referenced)
    try:
        plt.show()                    # blocks until the window is closed
    finally:
        # ----- Shut down and summarise -----
        stop.set()
        thread.join(timeout=1)
        out.close()
        ser.close()
        print(f"Saved {path}")
        for m in MODULES:
            print(f"Module {m}:", {k: stats[m][k] for k in
                                   ("received", "missing", "repeats", "restarts", "disconnects")})
        print(f"Junk bytes: {parser.junk_bytes}, checksum errors: {parser.checksum_errors}, "
              f"bad frames: {state['bad_frames']}, unknown-module samples: {state['unknown_modules']}")
        if state["status_lines"]:
            log = path.replace(".csv", "_log.txt")
            with open(log, "w") as f:
                f.write("Text messages from the S3 (first 200):\n")
                f.writelines(line + "\n" for line in state["status_lines"])
            print(f"S3 messages saved to {log}")
        if not any(stats[m]["received"] for m in MODULES):
            if state["status_lines"]:
                print("The S3 talked (see the messages above) but no samples arrived. "
                      "Are the XIAOs powered and running XIAO_BLE_Sine_Server.ino?")
            else:
                print("Nothing arrived from the S3 at all. Is it running S3_BLE_Binary_Client.ino, "
                      f"at {BAUD} baud, on {PORT}?")


# ---------------------------------------------------------------------------
# Reopen mode: plot a saved recording
# ---------------------------------------------------------------------------
def average_psd(pieces, fs, nper):
    """Frequency content (Welch method) of each long-enough piece, averaged by length."""
    pieces = [p for p in pieces if len(p) >= nper]
    if not pieces:
        return None, None
    total, freqs = 0, None
    for piece in pieces:
        freqs, psd = signal.welch(piece, fs=fs, nperseg=nper)
        total = total + psd * len(piece)
    return freqs, total / sum(len(p) for p in pieces)


def reopen(path, use_filter=False):
    # Settings saved with the recording (sample rate etc.)
    meta = {}
    meta_path = path.replace(".csv", ".json")
    if os.path.exists(meta_path):
        with open(meta_path) as f:
            meta = json.load(f)
        print(json.dumps(meta, indent=2))
    fs = meta.get("sample_rate_hz", SAMPLE_RATE)
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not any(r.get("value") for r in rows):
        print("This recording has no samples in it, so there is nothing to plot.")
        return

    # Real sample rate per module, from the XIAO clocks (older recordings have no board time)
    for m in sorted({int(r["module"]) for r in rows}):
        pts = []
        for r in rows:
            if int(r["module"]) != m or not r.get("board_time_us"):
                continue
            if r["flag"] == "restart":
                pts = []                          # measure only since the last reboot
            if r["flag"] in ("ok", "restart") or r["flag"].startswith("gap_"):
                pts.append((int(r["counter"]), int(r["board_time_us"])))
        if len(pts) > 1 and pts[-1][1] > pts[0][1]:
            rate = (pts[-1][0] - pts[0][0]) / ((pts[-1][1] - pts[0][1]) / 1e6)
            print(f"Module {m}: board clock says {rate:.1f} samples/s (setting: {fs})")

    modules = sorted({int(r["module"]) for r in rows if r.get("value")})
    cols = 3 if use_filter else 1        # raw | filtered | frequency content
    fig, axes = plt.subplots(len(modules), cols, figsize=(14 if use_filter else 10, 3 * len(modules)),
                             squeeze=False)
    sos = make_filter(fs) if use_filter else None
    for row, m in enumerate(modules):
        events = [r for r in rows if int(r["module"]) == m and r["flag"] in ("disconnect", "reconnect")]
        mine = [r for r in rows if int(r["module"]) == m and r["flag"] not in ("disconnect", "reconnect")]
        good = [r for r in mine if r["flag"] != "repeat"]
        problems = [r for r in mine if r["flag"] != "ok"]

        # Split the recording at restarts: each piece is its own continuous stream.
        segments, current = [], []
        for r in good:
            if r["flag"] == "restart" and current:
                segments.append(current)
                current = []
            current.append(r)
        if current:
            segments.append(current)

        raw_all, flt_all = [], []
        for seg in segments:
            x = np.array([int(r["counter"]) for r in seg])
            raw = np.array([float(r["value"]) for r in seg])
            axes[row, 0].plot(x, raw, linewidth=0.6, color="tab:blue")
            raw_all.append(raw)
            if use_filter and len(raw) > 50:
                # Zero-phase filtering (forward, then backward) for a saved recording: no time shift.
                filtered = signal.sosfiltfilt(sos, raw)
                axes[row, 1].plot(x, filtered, linewidth=0.6, color="tab:green")
                flt_all.append(filtered)

        ax = axes[row, 0]
        for r in problems:
            ax.axvline(int(r["counter"]), color="red", alpha=0.3, linewidth=0.8)   # mark gaps etc.
        ax.set_ylabel(f"Module {m}\nraw value (counts)")
        ax.set_title(f"Module {m} raw: {len(mine)} samples, {len(problems)} flagged (red lines), "
                     f"{sum(r['flag'] == 'disconnect' for r in events)} disconnects", fontsize=9)

        if use_filter:
            axes[row, 1].set_title(f"Module {m} {filter_label()}", fontsize=9)
            axes[row, 1].set_ylabel("filtered value (counts)")
            ax = axes[row, 2]
            # Frequency content per piece, then averaged, so a restart's jump doesn't smear it.
            nper = min(1024, max(len(r) for r in raw_all))
            f_raw, p_raw = average_psd([r - r.mean() for r in raw_all], fs, nper)
            if f_raw is not None:
                ax.semilogy(f_raw, p_raw, linewidth=0.8, label="raw")
                if flt_all:
                    f_flt, p_flt = average_psd(flt_all, fs, nper)
                    if f_flt is not None:
                        ax.semilogy(f_flt, p_flt, linewidth=0.8, color="tab:green", label="filtered")
                positive = p_raw[p_raw > 0]
                if positive.size:
                    ax.set_ylim(bottom=positive.min() / 100)   # don't zoom into the filter's deep cut
                ax.legend(fontsize=8)
            ax.set_xlim(0, fs / 2)
            ax.set_title(f"Module {m} frequency content", fontsize=9)
            ax.set_ylabel("power (counts² per Hz)")
    for c in range(cols):
        axes[-1, c].set_xlabel("frequency (Hz)" if c == 2 else "sample number")
    fig.suptitle(f"{path}    source: {meta.get('source', 'unknown')}", fontsize=9)
    fig.tight_layout()
    plt.show()


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--open", dest="open_path", help="reopen a saved .csv recording")
    p.add_argument("--port", help=f"serial port (default {PORT})")
    p.add_argument("--filter", action="store_true", help="show the filtered signal (the CSV stays raw)")
    p.add_argument("--mains", type=int, default=NOTCH_HZ, help="power-line hum to notch: 60 (US) or 50")
    p.add_argument("--harmonics", type=int, default=HARMONICS, help="how many multiples of the hum to notch")
    args = p.parse_args()
    NOTCH_HZ, HARMONICS = args.mains, args.harmonics   # used by make_filter and filter_label
    if args.open_path:
        reopen(args.open_path, args.filter)
    else:
        live(args.filter, args.port)
