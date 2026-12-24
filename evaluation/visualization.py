# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Optional live preview and per-episode video from the same simulation frames."""

import shutil
import subprocess
import textwrap
import time

from PIL import Image, ImageDraw, ImageFont, ImageOps

SIZE = (960, 640)
WHITE, MUTED, ACCENT = "#f5f7fa", "#afbec8", "#51dfc1"
STATUS = {"success": ACCENT, "failure": "#ff8989", "timeout": "#ffcc71"}


def font(size, bold=False):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default(size=size)


class Window:
    def __init__(self):
        import tkinter as tk
        from PIL import ImageTk

        self.photo = ImageTk.PhotoImage
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            raise RuntimeError("No desktop for --render; use --record alone for headless video") from exc
        # LIBERO may spend several seconds constructing the first scene.
        self.root.withdraw()
        self.root.title("Robot policy evaluation")
        self.root.geometry(f"{SIZE[0]}x{SIZE[1]}")
        self.label = tk.Label(self.root, bg="#101619", borderwidth=0)
        self.label.pack(fill="both", expand=True)
        self.closed = False
        self.root.protocol("WM_DELETE_WINDOW", self.stop)
        self.root.bind("<Escape>", self.stop)
        self.last = 0

    def stop(self, event=None):
        self.closed = True
        self.root.quit()

    def show(self, image, period):
        size = (self.label.winfo_width(), self.label.winfo_height())
        if size != image.size and min(size) > 1:
            image = ImageOps.contain(image, size, Image.Resampling.BILINEAR)
        # Limit preview speed without adding a full frame delay after inference.
        delay = period - (time.monotonic() - self.last)
        if delay > 0:
            self.root.after(round(delay * 1000), self.root.quit)
            self.root.mainloop()
        self.label.image = self.photo(image)
        self.label.configure(image=self.label.image)
        if not self.last:
            self.root.deiconify()
        self.root.update()
        self.last = time.monotonic()
        if self.closed:
            raise KeyboardInterrupt("Preview closed")

    def hold_result(self):
        self.root.after(1000, self.root.quit)
        self.root.mainloop()

    def close(self):
        self.root.destroy()


class Viewer:
    def __init__(self, output, render, record, fps):
        self.output = output
        self.fps = fps
        self.record = record
        self.encoder = None
        if record:
            if not shutil.which("ffmpeg"):
                raise RuntimeError("--record requires ffmpeg with libx264 on PATH")
            (output / "videos").mkdir()
        self.small = font(16)
        self.bold = font(17, bold=True)
        self.window = Window() if render else None

    def begin(self, case, report):
        self.completed = report["completed"]
        self.successes = report["successes"]
        self.max_steps = case.get("max_steps") or report["environment"]["max_steps"]
        self.base = Image.new("RGB", SIZE, "#101619")
        draw = ImageDraw.Draw(self.base)
        suite = report["environment"]["suite"].replace("_", " ").upper()
        title = f'{suite}    /    Task {case["task"]}    /    Initial {case["initial_state"]}'
        draw.text((24, 12), title, ACCENT, font=self.bold)
        progress = f'{report["policy"].get("backend", "")}     Episode {self.completed + 1} / {report["planned"]}'
        draw.text((936, 12), progress, MUTED, font=self.small, anchor="ra")
        instruction = case.get("instruction") or case["name"]
        for size in range(21, 11, -1):
            face = font(size)
            text = instruction if size >= 19 else textwrap.fill(instruction, width=int(1600 / size))
            _, _, width, height = draw.multiline_textbbox((0, 0), text, font=face)
            if width <= 912 and height <= 50:
                break
        draw.text((24, 35), text, WHITE, font=face)
        if self.record:
            self.pending = self.output / "videos" / f"{self.completed + 1:04d}-partial.mp4"
            self.encoder = subprocess.Popen([
                "ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-f", "rawvideo", "-pix_fmt", "rgb24",
                "-s", f"{SIZE[0]}x{SIZE[1]}", "-r", str(self.fps), "-i", "pipe:0", "-an",
                "-c:v", "libx264", "-preset", "veryfast", "-threads", "2", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", str(self.pending),
            ], stdin=subprocess.PIPE, start_new_session=True)

    def frame(self, views, step, request=None, outcome=None):
        image = self.base.copy()
        draw = ImageDraw.Draw(image)
        width = 912 if len(views) == 1 else 448
        for i, (label, rgb) in enumerate(views.items()):
            view = ImageOps.contain(Image.fromarray(rgb), (width, 448), Image.Resampling.BILINEAR)
            x = 24 + i * (width + 16) + (width - view.width) // 2
            draw.text((x, 89), label, MUTED, font=self.small)
            image.paste(view, (x, 116))

        color = STATUS.get(outcome, ACCENT)
        draw.line((24, 581, 936, 581), "#334047", width=4)
        draw.line((24, 581, 24 + round(912 * step / self.max_steps), 581), color, width=4)
        done = self.completed + int(outcome is not None)
        wins = self.successes + int(outcome == "success")
        score = f"{wins}/{done} ({wins / done:.0%})" if done else "--"
        latency = f'{request["predict_ms"]:.1f} ms' if request and "predict_ms" in request else "--"
        draw.text((24, 599), (outcome or "running").upper(), color, font=self.bold)
        draw.text((200, 599), f"Step  {step} / {self.max_steps}", WHITE, font=self.small)
        draw.text((430, 599), f"Predict  {latency}", WHITE, font=self.small)
        draw.text((936, 599), f"Success  {score}", WHITE, font=self.small, anchor="ra")
        if self.encoder:
            self.encoder.stdin.write(image.tobytes())
        if self.window:
            self.window.show(image, 1 / self.fps)

    def hold_result(self, last_case):
        if self.window:
            self.window.hold_result()
            if self.window.closed and not last_case:
                raise KeyboardInterrupt("Preview closed")

    def finish_video(self, outcome):
        self._stop_encoder()
        video = self.pending.with_name(f"{self.completed + 1:04d}-{outcome}.mp4")
        self.pending.rename(video)
        return str(video.relative_to(self.output))

    def _stop_encoder(self):
        encoder, self.encoder = self.encoder, None
        if encoder:
            try:
                encoder.stdin.close()
            finally:
                encoder.wait()
            if encoder.returncode:
                raise RuntimeError(f"ffmpeg exited with status {encoder.returncode}: {self.pending}")

    def close(self):
        try:
            self._stop_encoder()
        finally:
            if self.window:
                self.window.close()
