#!/usr/bin/env python3
# Pulse_triple.py
# Author: Victoria Virgen
# Three-window version (one window per projector): window 1 shows pulse 1 only,
# window 2 shows pulse 2 only, window 3 shows both together.
# Reads lines like "ir1,ir2" (raw 18-bit IR values from two
# MAX30102 sensors) from the Arduino, cleans each signal up independently, and
# draws both pulses as an artistic visualization.
#
#   python Pulse_triple.py --port /dev/cu.usbserial-XXXX
#   python Pulse_triple.py --sim                   (fake data, no hardware)
#   python Pulse_triple.py --port ... --layout stacked
#
# Keys:  L = switch overlay/stacked   I = flip waveform   S = signal panels
#        H = text info                F = fullscreen (every window, on its own display)
#        Esc = quit
import argparse
import colorsys
import collections
import math
import random
import threading
import time
import numpy as np
import pygame
from pygame._sdl2.video import Window, Renderer, Texture

# ----------------------------------------------------------------- settings
WINDOW_S = 6.0          # seconds of signal history kept
VIEW_S = 4.0            # seconds of history spread across the screen width
N_LINES = 12            # ribbons PER SENSOR (two sensors -> 24 total)
N_POINTS = 110          # points per ribbon

# MAX30102 specific
FINGER_MIN = 20000      # IR below this = no finger -> ignored quietly (--finger-min)
SAT_MAX = 262000        # IR at/above this = ADC saturated -> counted as a spike
DETREND_S = 1.5         # trailing average length that removes DC level / drift
MIN_RANGE = 30          # detrended peak-to-peak (counts) below this = no usable pulse

BEAT_THRESHOLD = 0.65
BEAT_REFRACTORY_S = 0.35

# look
SUPPORT_BRIGHTNESS = 0.35
SINE_AMOUNT = 0.02
HERO_SMOOTH = 7
HERO_WIDTH = 3

# smoothing of finger on/off transitions
SETTLE_S = 0.6          # ignore this long after a finger lands (touch-down transient)
FADE_IN = 3.0           # how fast the pulse fades in (bigger = faster)
FADE_OUT = 2.0          # how fast it fades out when the finger lifts

# colors: both sensors use the original pink -> purple -> blue -> cyan -> green gradient.
# True = sensor 2's runs backwards (green -> pink) so the two lines stay distinguishable.
MIRROR_SECOND_PALETTE = True


# --------------------------------------------------------- sample collection
class SampleBuffer:
    """Thread-safe rolling buffer of (time, value)."""

    def __init__(self, finger_min=FINGER_MIN):
        self.finger_min = finger_min
        self.lock = threading.Lock()
        self.t = collections.deque()
        self.v = collections.deque()
        self.rejected = 0
        self.reject_times = collections.deque(maxlen=400)
        self.fresh_t = 0.0   # when the current finger contact began

    def push(self, value, t=None):
        t = time.monotonic() if t is None else t
        if value < self.finger_min:
            return  # no finger: ignore quietly, this is not a "spike"
        if value >= SAT_MAX:
            with self.lock:
                self.rejected += 1  # saturated: counts as a spike
                self.reject_times.append(t)
            return
        with self.lock:
            if self.t and t - self.t[-1] > 0.5:
                self.t.clear()      # finger was off for a while: start fresh
                self.v.clear()
            if not self.t:
                self.fresh_t = t    # a new contact starts here
            self.t.append(t)
            self.v.append(value)
            cutoff = t - WINDOW_S
            while self.t and self.t[0] < cutoff:
                self.t.popleft()
                self.v.popleft()

    def reject_snapshot(self):
        with self.lock:
            return list(self.reject_times)

    def snapshot(self):
        cutoff = time.monotonic() - WINDOW_S
        with self.lock:
            while self.t and self.t[0] < cutoff:   # age out even if nothing new arrives
                self.t.popleft()
                self.v.popleft()
            ts = np.array(self.t)
            vs = np.array(self.v, dtype=float)
        if len(ts):
            keep = ts >= self.fresh_t + SETTLE_S   # skip the messy moment the finger lands
            ts, vs = ts[keep], vs[keep]
        return ts, vs


def serial_worker(port, baud, bufs, stop):
    import serial
    ser = serial.Serial(port, baud, timeout=1)
    time.sleep(2)  # Nano resets when the port opens
    ser.reset_input_buffer()
    while not stop.is_set():
        line = ser.readline()
        try:
            vals = [int(p) for p in line.decode(errors="ignore").strip().split(",")]
        except ValueError:
            continue  # partial/garbled/text line, ignore
        t = time.monotonic()
        for buf, v in zip(bufs, vals):   # "ir1,ir2" -> sensor 1, sensor 2
            buf.push(v, t)
    ser.close()


def sim_worker(bufs, stop, bpms=(74, 68)):
    """Fake MAX30102 IR for each sensor: big DC level + small pulse + noise + dropouts."""
    rate = 100
    n = len(bufs)
    phase = [i * 0.37 for i in range(n)]
    last = time.monotonic()
    next_spike = [last + 12 + 4 * i for i in range(n)]
    spike_until = [0.0] * n
    while not stop.is_set():
        now = time.monotonic()
        dt = now - last
        last = now
        for i, buf in enumerate(bufs):
            phase[i] = (phase[i] + (bpms[i] / 60.0) * dt * (1 + 0.05 * math.sin(now * 0.3 + i))) % 1.0
            p = phase[i]
            s = math.exp(-((p - 0.15) / 0.06) ** 2) + 0.35 * math.exp(-((p - 0.42) / 0.08) ** 2)
            value = 120000 + 1200 * s + random.gauss(0, 40) + 1500 * math.sin(now * 0.3 + i)
            if now > next_spike[i]:
                spike_until[i] = now + 0.3
                next_spike[i] = now + random.uniform(10, 20)
            if now < spike_until[i]:
                value = random.choice([3000, 262143])
            buf.push(int(value), now)
        time.sleep(1.0 / rate)


# ----------------------------------------------------------------- analysis
class Analyzer:
    """High-passes the signal, auto-ranges it to 0..1 and detects beats."""

    def __init__(self, invert=False):
        self.invert = invert
        self.lo = None
        self.hi = None
        self.last_beat = -1e9
        self.intervals = collections.deque(maxlen=6)
        self.bpm = 0.0
        self.beat_times = collections.deque(maxlen=30)
        self.energy = 0.0   # jumps to 1 on each beat, decays after
        self.has_signal = False

    def _lost(self):
        """No usable signal: forget range, beats and BPM so the next finger re-locks."""
        self.lo = self.hi = None
        self.bpm = 0.0
        self.intervals.clear()
        self.last_beat = -1e9

    def update(self, ts, vs, now, dt):
        self.energy *= math.exp(-dt / 0.35)
        self.has_signal = False
        if len(vs) < 100 or ts[-1] - ts[0] < 1.5 or now - ts[-1] > 0.5:
            self._lost()
            return None

        fs = (len(ts) - 1) / (ts[-1] - ts[0])      # actual samples per second

        # 1) remove the big, slowly drifting DC level with a trailing average
        w = max(3, int(DETREND_S * fs))
        c = np.concatenate(([0.0], np.cumsum(vs)))
        n = np.arange(1, len(vs) + 1)
        start = np.maximum(0, n - w)
        trailing = (c[n] - c[start]) / (n - start)
        ac = vs - trailing
        if self.invert:
            ac = -ac

        # 2) light smoothing (~60 ms), kernel size scales with the real sample rate
        k = 2 * max(1, int(round(0.03 * fs))) + 1   # always odd
        padded = np.pad(ac, (k // 2, k // 2), mode="edge")
        sm = np.convolve(padded, np.ones(k) / k, mode="valid")

        # 3) auto-range to 0..1
        lo, hi = np.percentile(sm, [2, 99.5])
        if hi - lo < MIN_RANGE:   # basically flat: finger is off the sensor
            self._lost()
            return None
        if self.lo is None:
            self.lo, self.hi = lo, hi
        else:                     # slow tracking so the range doesn't jitter
            self.lo += (lo - self.lo) * 0.05
            self.hi += (hi - self.hi) * 0.05
        norm = np.clip((sm - self.lo) / (self.hi - self.lo), 0, 1.1)
        self.has_signal = True

        # 4) beat detection: upward crossings of the threshold
        idx = np.where((norm[:-1] < BEAT_THRESHOLD) & (norm[1:] >= BEAT_THRESHOLD))[0]
        for i in idx:
            tb = ts[i + 1]
            if tb - self.last_beat > BEAT_REFRACTORY_S:
                if self.last_beat > 0:
                    self.intervals.append(tb - self.last_beat)
                self.last_beat = tb
                self.beat_times.append(tb)
                if now - tb < 0.25:
                    self.energy = 1.0
        if len(self.intervals) >= 3:
            med = float(np.median(self.intervals))
            if 0.3 < med < 2.0:
                self.bpm = 60.0 / med
        return ts, norm


# ------------------------------------------------------------------ channel
def make_palette(n, reverse=False):
    """pink -> purple -> blue -> cyan -> green, left to right (backwards if reverse)."""
    cols = []
    for j in range(n):
        x = j / (n - 1)
        if reverse:
            x = 1 - x
        h = 0.92 - 0.54 * x
        cols.append(colorsys.hsv_to_rgb(h, 0.75, 1.0))
    return np.array(cols) * 255


class Channel:
    """Everything for one sensor: its buffer, analyzer, colors and latest data."""

    def __init__(self, name, reverse, finger_min, invert, variant):
        self.name = name
        self.variant = variant
        self.buf = SampleBuffer(finger_min)
        self.analyzer = Analyzer(invert)
        self.palette = make_palette(N_POINTS, reverse)
        self.ts = np.array([])
        self.vs = np.array([])
        self.analysis = None   # live result, None when there is no usable signal
        self.shown = None      # last good result, kept so the line can fade out smoothly
        self.presence = 0.0    # 0..1, eases toward 1 with a finger and toward 0 without


# ---------------------------------------------------------------- rendering
def draw_channel(canvas, t_now, ch, cy, bh):
    """Draw one sensor's ribbons + hero line, centered at cy with vertical scale bh."""
    w, _ = canvas.get_size()
    xs = np.linspace(0, 1, N_POINTS)
    px = xs * w
    env = np.sin(np.pi * xs) ** 0.4          # taper toward the edges
    analysis, palette, energy = ch.shown, ch.palette, ch.analyzer.energy

    def signal_at(delay_s, k):
        """This sensor's pulse (-0.5..0.5) across the screen, delayed and smoothed.
        Scaled by ch.presence so it fades in/out instead of snapping."""
        if analysis is None or ch.presence < 0.003:
            return np.zeros(N_POINTS)
        ts, norm = analysis
        # once samples stop arriving, let the held edge value drift back to the middle
        age = max(0.0, t_now - ts[-1])
        right = 0.5 + (norm[-1] - 0.5) * math.exp(-age / 0.4)
        times = t_now - VIEW_S + xs * VIEW_S - delay_s
        sig = np.interp(times, ts, norm, left=0.5, right=right) - 0.5
        sig = np.pad(sig, (k, k), mode="edge")
        return np.convolve(sig, np.ones(k) / k, mode="same")[k:-k] * ch.presence

    # --- supporting ribbons: dim, delayed, smoothed echoes + decorative sines
    for i in range(N_LINES):
        u = i / (N_LINES - 1)
        mid = 1 - abs(2 * u - 1)             # 0 at outer lines, 1 in the middle
        sig = signal_at(u * 1.2, 7 + int(u * 22))

        freq = 0.7 + 1.3 * ((i * 0.618 + ch.variant * 0.31) % 1.0)
        phase = i * 0.9 + ch.variant * 1.7
        speed = 0.25 + 0.35 * ((i * 0.37) % 1.0)
        sine = np.sin(2 * np.pi * freq * xs + phase + t_now * speed)
        sine *= bh * SINE_AMOUNT * (0.6 + 0.9 * energy)

        y = cy - env * (sig * bh * 0.55 * (0.35 + 0.65 * mid) + sine + (u - 0.5) * bh * 0.14)

        b = min(1.0, SUPPORT_BRIGHTNESS * (0.3 + 0.7 * mid) * (0.8 + 0.4 * energy))
        cols = (palette * b).astype(int).tolist()
        for j in range(N_POINTS - 1):
            pygame.draw.line(canvas, cols[j], (px[j], y[j]), (px[j + 1], y[j + 1]), 1)

    # --- hero line: live pulse, barely smoothed, no delay, thick and bright
    sig = signal_at(0.0, HERO_SMOOTH)
    wobble = np.sin(2 * np.pi * 1.1 * xs + t_now * 0.4 + ch.variant) * bh * 0.015
    hero_env = 0.35 + 0.65 * env
    y = cy - hero_env * (sig * bh * 0.55 + wobble)
    cols = np.minimum(255, palette * (0.9 + 0.1 * energy) + 110 * energy).astype(int).tolist()
    for j in range(N_POINTS - 1):
        pygame.draw.line(canvas, cols[j], (px[j], y[j]), (px[j + 1], y[j + 1]), HERO_WIDTH)


def render(canvas, t_now, channels, layout):
    w, h = canvas.get_size()
    canvas.fill((0, 0, 0))
    for idx, ch in enumerate(channels):
        if layout == "stacked" and len(channels) > 1:
            cy, bh = h * (0.27 + 0.35 * idx), h * 0.45   # each sensor gets its own band
        else:
            cy, bh = h * 0.5, h                          # both share the whole screen
        draw_channel(canvas, t_now, ch, cy, bh)


def draw_signal_panel(screen, font, ch, now, x0, pw):
    """Bottom strip for one sensor showing what the code actually sees."""
    w, h = screen.get_size()
    ph = int(h * 0.27)
    half = ph // 2
    panel = pygame.Surface((pw, ph))
    panel.fill((12, 12, 18))
    ts, vs, analysis, analyzer, buf = ch.ts, ch.vs, ch.analysis, ch.analyzer, ch.buf

    def tx(t):
        return (t - (now - WINDOW_S)) / WINDOW_S * (pw - 1)

    pygame.draw.line(panel, (40, 40, 55), (0, half), (pw, half), 1)

    # row 1: raw IR values
    if len(vs) > 2:
        lo, hi = vs.min(), vs.max()
        span = max(hi - lo, 1.0)
        pts = [(tx(t), half - 8 - (v - lo) / span * (half - 24)) for t, v in zip(ts, vs)]
        pygame.draw.lines(panel, (150, 150, 165), False, pts, 1)
        label = f"{ch.name} raw IR   min {lo:.0f}  max {hi:.0f}"
    else:
        label = f"{ch.name} raw IR: no finger / no data"
    panel.blit(font.render(label, True, (120, 120, 140)), (8, 3))
    for t in buf.reject_snapshot():            # red ticks where spikes were dropped
        x = tx(t)
        if 0 <= x < pw:
            pygame.draw.line(panel, (230, 60, 60), (x, 2), (x, 8), 1)

    # row 2: normalized signal, threshold, beats
    top2, bot2 = half + 18, ph - 6
    thr_y = bot2 - BEAT_THRESHOLD * (bot2 - top2)
    pygame.draw.line(panel, (70, 70, 40), (0, thr_y), (pw, thr_y), 1)
    if analysis is not None:
        nts, norm = analysis
        pts = [(tx(t), bot2 - min(v, 1.0) * (bot2 - top2)) for t, v in zip(nts, norm)]
        pygame.draw.lines(panel, (90, 220, 230), False, pts, 2)
    for tb in analyzer.beat_times:
        x = tx(tb)
        if 0 <= x < pw:
            pygame.draw.line(panel, (255, 90, 190), (x, half + 14), (x, ph), 2)
    panel.blit(font.render(f"{ch.name} normalized (cyan)  beats (pink)", True, (120, 120, 140)),
               (8, half + 3))
    screen.blit(panel, (x0, h - ph))
    pygame.draw.line(screen, (60, 60, 80), (x0, h - ph), (x0, h), 1)   # divider


def apply_glow(screen, canvas):
    w, h = canvas.get_size()
    screen.blit(canvas, (0, 0))
    for div, repeat in ((4, 1), (12, 2)):
        small = pygame.transform.smoothscale(canvas, (max(1, w // div), max(1, h // div)))
        glow = pygame.transform.smoothscale(small, (w, h))
        for _ in range(repeat):
            screen.blit(glow, (0, 0), special_flags=pygame.BLEND_ADD)


def bpm_text(a):
    if not a.has_signal:
        return "--"
    return f"{a.bpm:.0f}" if a.bpm else "..."


# --------------------------------------------------------------------- views
class View:
    """One window (one projector) showing some of the sensors."""

    def __init__(self, title, channels, position, size):
        self.channels = channels
        self.win = Window(title, size=size, position=position, resizable=True)
        self.ren = Renderer(self.win)
        self.resize(size)

    def resize(self, size):
        w, h = size
        self.canvas = pygame.Surface((w, h))
        self.screen = pygame.Surface((w, h))
        self.font = pygame.font.SysFont(None, max(14, w // 53))


# --------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port of the Arduino")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim", action="store_true", help="use simulated pulses")
    ap.add_argument("--invert", action="store_true",
                    help="flip the waveforms (reflective PPG is often upside down)")
    ap.add_argument("--finger-min", type=int, default=FINGER_MIN,
                    help="IR readings below this are treated as 'no finger'")
    ap.add_argument("--layout", choices=["overlay", "stacked"], default="overlay",
                    help="how the third (combined) window arranges the two pulses")
    ap.add_argument("--max-seconds", type=float, default=0, help=argparse.SUPPRESS)
    ap.add_argument("--snapshot", help=argparse.SUPPRESS)
    args = ap.parse_args()
    if not args.sim and not args.port:
        ap.error("give --port <serial port> or use --sim")

    channels = [Channel(f"S{i + 1}", MIRROR_SECOND_PALETTE and i == 1,
                        args.finger_min, args.invert, i)
                for i in range(2)]
    bufs = [c.buf for c in channels]
    stop = threading.Event()
    target = sim_worker if args.sim else serial_worker
    wargs = (bufs, stop) if args.sim else (args.port, args.baud, bufs, stop)
    threading.Thread(target=target, args=wargs, daemon=True).start()

    pygame.init()
    dw, dh = pygame.display.get_desktop_sizes()[0]
    ww = max(320, dw // 3 - 20)          # three windows side by side to start with
    wh = ww * 9 // 16
    specs = [("Pulse 1", [channels[0]]),
             ("Pulse 2", [channels[1]]),
             ("Pulse 1 + 2", channels)]
    views = [View(title, chs, (10 + i * (ww + 10), 80), (ww, wh))
             for i, (title, chs) in enumerate(specs)]

    clock = pygame.time.Clock()
    layout = args.layout
    show_info = True
    show_signal = True
    fullscreen = False
    started = time.monotonic()
    running = True

    while running:
        dt = clock.tick(60) / 1000.0
        for e in pygame.event.get():
            if e.type in (pygame.QUIT, pygame.WINDOWCLOSE):
                running = False
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_ESCAPE:
                    running = False
                elif e.key == pygame.K_h:
                    show_info = not show_info
                elif e.key == pygame.K_s:
                    show_signal = not show_signal
                elif e.key == pygame.K_l:
                    layout = "stacked" if layout == "overlay" else "overlay"
                elif e.key == pygame.K_i:
                    for ch in channels:
                        ch.analyzer.invert = not ch.analyzer.invert
                elif e.key == pygame.K_f:
                    fullscreen = not fullscreen
                    for v in views:
                        if fullscreen:
                            v.win.set_fullscreen(desktop=True)   # on whichever display it is on
                        else:
                            v.win.set_windowed()

        now = time.monotonic()
        for ch in channels:                      # analyze each sensor once per frame
            ch.ts, ch.vs = ch.buf.snapshot()
            ch.analysis = ch.analyzer.update(ch.ts, ch.vs, now, dt)
            if ch.analysis is not None:
                ch.shown = ch.analysis
            tgt = 1.0 if ch.analysis is not None else 0.0
            rate = FADE_IN if tgt > ch.presence else FADE_OUT
            ch.presence += (tgt - ch.presence) * (1 - math.exp(-dt * rate))

        for v in views:                          # draw every window
            if tuple(v.win.size) != v.screen.get_size():
                v.resize(tuple(v.win.size))
            render(v.canvas, now, v.channels, layout)
            v.screen.fill((0, 0, 0))
            apply_glow(v.screen, v.canvas)

            w, h = v.screen.get_size()
            if show_signal:
                pw = w // len(v.channels)
                for i, ch in enumerate(v.channels):
                    x0 = i * pw
                    draw_signal_panel(v.screen, v.font, ch, now, x0,
                                      pw if i < len(v.channels) - 1 else w - x0)
            if show_info:
                bpms = "   ".join(f"{ch.name} {bpm_text(ch.analyzer)} bpm" for ch in v.channels)
                spikes = "/".join(str(ch.buf.rejected) for ch in v.channels)
                txt = f"{bpms}   spikes: {spikes}   fps: {clock.get_fps():.0f}"
                v.screen.blit(v.font.render(txt, True, (150, 150, 170)), (14, 12))

            v.ren.clear()
            Texture.from_surface(v.ren, v.screen).draw()
            v.ren.present()

        if args.max_seconds and now - started > args.max_seconds:
            if args.snapshot:
                pygame.image.save(views[-1].screen, args.snapshot)
            running = False

    stop.set()
    pygame.quit()


if __name__ == "__main__":
    main()