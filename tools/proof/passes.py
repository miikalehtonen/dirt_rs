"""Record the actual simulation from a copy of a dozer save, without saving."""
import argparse
import subprocess
from fractions import Fraction
from pathlib import Path

import av
import numpy as np


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    angles=parser.add_mutually_exclusive_group()
    angles.add_argument("--blade", action="store_true", help="Follow the blade on the hill")
    angles.add_argument("--site", action="store_true", help="Follow the blade at the last parked position")
    args = parser.parse_args()
    if args.site:
        folder, name = "paikka", "Ajoura.mp4"
    elif args.blade:
        folder, name = "live", "Tera.mp4"
    else:
        folder, name = "korjattu", "Puskukoe.mp4"
    working = root / "target/ajokoe" / folder
    binary = working / "ajokoe.exe"
    recording = working / "Puskukoe.mp4"
    width, height, fps = 1920, 1080, 30
    frame_size = width * height * 4
    with av.open(str(recording), "w", options={"movflags": "+faststart"}) as result:
        stream = result.add_stream("libx264", rate=fps)
        stream.width, stream.height, stream.pix_fmt = width, height, "yuv420p"
        stream.options = {"crf": "18", "preset": "veryfast", "threads": "4"}
        count = 0
        command = [str(binary), "--record"]
        if args.blade or args.site:
            command.append("--blade")
        with subprocess.Popen(command, cwd=working, stdout=subprocess.PIPE,
                              creationflags=subprocess.CREATE_NO_WINDOW) as test:
            try:
                while data := test.stdout.read(frame_size):
                    if len(data) != frame_size:
                        raise ValueError(f"Incomplete frame {count}")
                    pixels = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 4)
                    sample = av.VideoFrame.from_ndarray(pixels[::-1].copy(), format="rgba")
                    sample.pts = count
                    sample.time_base = Fraction(1, fps)
                    for packet in stream.encode(sample):
                        result.mux(packet)
                    count += 1
                if test.wait():
                    raise RuntimeError(f"Trial exited with {test.returncode}")
            finally:
                if test.poll() is None:
                    test.terminate()
        for packet in stream.encode():
            result.mux(packet)
    if len((working / "summary.txt").read_text().splitlines()) != 6:
        raise RuntimeError("Not all six passes completed")
    with av.open(str(recording)) as check:
        assert sum(1 for frame in check.decode(video=0)) == count > 0
    destination = root / "docs" / name
    destination.parent.mkdir(exist_ok=True)
    recording.replace(destination)
    print(f"{count} frames, {count / fps:.2f} seconds, {destination.stat().st_size} bytes")


if __name__ == "__main__":
    main()
