"""Run from the Dirt RS project root after building dirt_rs_proof in release mode."""
from fractions import Fraction
from pathlib import Path
import subprocess

import av
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / "target/proof"
EXE = ROOT / "target/release/dirt_rs_proof.exe"
TEMP = WORK / "Kaivuu.mp4"
DESTINATION = ROOT / "docs/Kaivuu.mp4"
WIDTH, HEIGHT, FPS = 1920, 1080, 30
DURATION, RATE = 30, 48_000
FRAME_SIZE = WIDTH * HEIGHT * 4


def video_frames(container, stream):
    with subprocess.Popen(
        [str(EXE)], cwd=ROOT, stdout=subprocess.PIPE,
        creationflags=subprocess.CREATE_NO_WINDOW,
    ) as process:
        try:
            for index in range(DURATION * FPS):
                raw = process.stdout.read(FRAME_SIZE)
                if len(raw) != FRAME_SIZE:
                    raise RuntimeError(f"Truncated GL frame {index}: {len(raw)} bytes")
                rgba = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH, 4)
                frame = av.VideoFrame.from_ndarray(rgba[::-1].copy(), format="rgba")
                frame.pts = index
                frame.time_base = Fraction(1, FPS)
                for packet in stream.encode(frame):
                    container.mux(packet)
                if index % 90 == 0:
                    print(f"Frame {index}/{DURATION * FPS}", flush=True)
            if process.stdout.read(1):
                raise RuntimeError("Unexpected extra bytes after the final frame")
            if process.wait():
                raise RuntimeError(f"Capture exited with code {process.returncode}")
        except BaseException:
            if process.poll() is None:
                process.terminate()
            raise
    for packet in stream.encode():
        container.mux(packet)


def audio_frames(container, stream):
    pcm = np.fromfile(WORK / "kaivuu.pcm", dtype="<i2").reshape(-1, 2)
    if len(pcm) != DURATION * RATE or not np.any(pcm):
        raise RuntimeError(f"Invalid offline mixer output, {len(pcm)} samples")
    for start in range(0, len(pcm), 1024):
        samples = pcm[start:start + 1024].reshape(1, -1)
        frame = av.AudioFrame.from_ndarray(samples, format="s16", layout="stereo")
        frame.sample_rate = RATE
        frame.time_base = Fraction(1, RATE)
        frame.pts = start
        for packet in stream.encode(frame):
            container.mux(packet)
    for packet in stream.encode():
        container.mux(packet)


def main():
    WORK.mkdir(exist_ok=True, parents=True)
    if not EXE.is_file():
        raise FileNotFoundError(f"Build the Dirt RS proof binary first: {EXE}")
    with av.open(str(TEMP), "w", options={"movflags": "+faststart"}) as container:
        video = container.add_stream("libx264", rate=FPS)
        video.width, video.height, video.pix_fmt = WIDTH, HEIGHT, "yuv420p"
        video.options = {"crf": "17", "preset": "veryfast", "threads": "4"}
        audio = container.add_stream("aac", rate=RATE)
        audio.layout = "stereo"
        audio.bit_rate = 168_000
        video_frames(container, video)
        audio_frames(container, audio)
    with av.open(str(TEMP)) as result:
        for stream in (result.streams.video[0], result.streams.audio[0]):
            if stream.duration * stream.time_base != DURATION:
                raise RuntimeError(f"Incorrect {stream.type} duration")
        if sum(1 for _ in result.decode(video=0)) != DURATION * FPS:
            raise RuntimeError("Final video frame count mismatch")
    DESTINATION.parent.mkdir(exist_ok=True)
    TEMP.replace(DESTINATION)
    print(f"{DESTINATION}  {DESTINATION.stat().st_size} bytes, {DURATION * FPS} frames, stereo")


if __name__ == "__main__":
    main()
