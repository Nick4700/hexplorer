import argparse
import asyncio
import json
from math import isfinite
from pathlib import Path
import sys
from threading import Event, Thread
from time import monotonic

from .adapters import iter_mujoco_csv, normalize_telemetry, normalize_tof_m, parse_tof_token
from .config import load_config
from .pipeline import PerceptionPipeline, unknown_packet
from .terrain import Terrain


def _parse_camera_source(source):
    if isinstance(source, int):
        return source
    text = str(source).strip()
    if text.isdigit():
        return int(text)
    return text


class CameraFeed:
    def __init__(self, source, config, *, allow_resize=False):
        from .vision import GoalMarker

        self.source = _parse_camera_source(source)
        self.detector = GoalMarker(config, allow_resize=allow_resize)
        self.latest = (0.0, None)
        self.stop = Event()

    def _open_capture(self, cv2):
        if isinstance(self.source, int):
            return cv2.VideoCapture(self.source)
        return cv2.VideoCapture(
            self.source,
            cv2.CAP_FFMPEG,
            [
                cv2.CAP_PROP_OPEN_TIMEOUT_MSEC,
                2000,
                cv2.CAP_PROP_READ_TIMEOUT_MSEC,
                1000,
            ],
        )

    def run(self):
        import cv2

        while not self.stop.is_set():
            capture = self._open_capture(cv2)
            try:
                while not self.stop.is_set():
                    ok, frame = capture.read()
                    if not ok:
                        break
                    try:
                        self.latest = (monotonic(), self.detector.detect(frame))
                    except ValueError as exc:
                        print(exc, file=sys.stderr)
                        break
            finally:
                capture.release()
                self.latest = (0.0, None)
            self.stop.wait(1.0)

    def current(self):
        timestamp, result = self.latest
        return result if monotonic() - timestamp <= 1.0 else None


def perception(terrain, telemetry, marker):
    roll = telemetry["roll_rad"]
    pitch = telemetry["pitch_rad"]
    inverted = telemetry["upside_down"]
    if not isinstance(inverted, bool) or not all(
        isinstance(angle, (int, float)) and not isinstance(angle, bool)
        and isfinite(angle) for angle in (roll, pitch)
    ):
        raise ValueError("Invalid orientation telemetry")
    result = terrain.update(telemetry["tof_m"], roll, pitch, inverted)
    result["orientation"] = {"roll_rad": roll, "pitch_rad": pitch, "upside_down": inverted}
    result["marker"] = marker
    return {"topic": "perception", "data": result}


async def bridge_loop(terrain, bridge_url, camera):
    from websockets.asyncio.client import connect
    from websockets.exceptions import ConnectionClosed

    async for bridge in connect(bridge_url):
        terrain.reset()
        deadline = monotonic() + 1.0
        try:
            while True:
                # Treat loss of telemetry as unknown and discard filter history.
                try:
                    remaining = max(0.0, deadline - monotonic())
                    packet = json.loads(await asyncio.wait_for(bridge.recv(), timeout=remaining))
                    if packet.get("topic") != "telemetry":
                        continue
                    # The robot sends protocol.h telemetry (tof_mm, roll, pitch, 0/1); perception() wants M3's names.
                    frame = normalize_telemetry(packet, max_range_m=terrain.max_range_m)
                    if frame is None or frame["attitude"] is None:
                        raise ValueError("telemetry without ToF or attitude")
                    output = perception(terrain, {"tof_m": frame["tof_m"], **frame["attitude"]}, camera.current())
                except (TimeoutError, ValueError, TypeError, KeyError, AttributeError):
                    terrain.reset()
                    output = {
                        "topic": "perception",
                        "data": {
                            "ahead": {"kind": "unknown"},
                            "walls": {"left": None, "right": None},
                            "orientation": None,
                            "marker": camera.current(),
                        },
                    }
                deadline = monotonic() + 1.0
                await bridge.send(json.dumps(output, allow_nan=False))
        except ConnectionClosed:
            continue


def _open_output(output_path):
    if output_path is None:
        return sys.stdout, False
    return Path(output_path).open("w", encoding="utf-8"), True


def _emit_json(stream, payload):
    stream.write(json.dumps(payload, allow_nan=False) + "\n")
    stream.flush()


def _parse_imu_arg(raw_imu):
    parts = [part.strip() for part in raw_imu.split(",")]
    if len(parts) != 7:
        raise ValueError("Expected 7 comma-separated values for --imu: ax,ay,az,gx,gy,gz,dt")
    ax, ay, az, gx, gy, gz, dt = [float(p) for p in parts]
    return {"accel": (ax, ay, az), "gyro": (gx, gy, gz), "dt": dt}


def _parse_tof_arg(raw_tof, *, max_range_m):
    tokens = [part.strip() for part in raw_tof.split(",")]
    if len(tokens) != 7:
        raise ValueError("Expected 7 comma-separated ToF values for --tof")
    return normalize_tof_m(
        [parse_tof_token(tok, max_range_m=max_range_m, negative_is_out_of_range=True) for tok in tokens],
        max_range_m=max_range_m,
    )


def _run_once(pipeline, args, out):
    if args.tof is None and args.image is None and args.imu is None:
        raise ValueError("--once requires at least one of --tof, --imu, or --image")
    tof_m = _parse_tof_arg(args.tof, max_range_m=pipeline.terrain.max_range_m) if args.tof else None
    imu = _parse_imu_arg(args.imu) if args.imu else None
    attitude = None
    if imu is None and tof_m is not None:
        attitude = {
            "roll_rad": float(args.roll),
            "pitch_rad": float(args.pitch),
            "upside_down": bool(args.upside_down),
        }
    output = pipeline.step(
        tof_m,
        attitude=attitude,
        imu=imu,
        image_path=args.image,
        stateless=True,          # one sample: there is no history to filter
    )
    _emit_json(out, output)


def _run_stdin(pipeline, args, out):
    for line_no, raw_line in enumerate(sys.stdin, start=1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.lower() == "reset":
            pipeline.reset()
            continue
        try:
            packet = json.loads(line)
            output = pipeline.process_packet(packet, stateless=args.stateless)
        except (ValueError, TypeError, KeyError, AttributeError, FileNotFoundError) as exc:
            print(f"stdin line {line_no}: {exc}", file=sys.stderr)
            pipeline.terrain.reset()
            output = unknown_packet()
        if output is not None:
            _emit_json(out, output)


def _iter_video_frames(video_path):
    import cv2

    source = _parse_camera_source(video_path)
    capture = cv2.VideoCapture(source)
    if not capture.isOpened():
        raise ValueError(f"Failed to open video source: {video_path}")
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            yield frame
    finally:
        capture.release()


def _run_replay(pipeline, args, out):
    replay_path = Path(args.replay)
    fmt = args.format
    if fmt == "auto":
        fmt = "mujoco-csv" if replay_path.suffix.lower() == ".csv" else "jsonl"

    frame_paths = None
    if args.frames_dir:
        exts = {".png", ".jpg", ".jpeg", ".bmp"}
        frame_paths = sorted(
            p for p in Path(args.frames_dir).iterdir() if p.is_file() and p.suffix.lower() in exts
        )

    video_iter = _iter_video_frames(args.video) if args.video else None

    def next_visual_kwargs(index):
        if video_iter is not None:
            frame = next(video_iter, None)
            return {"frame": frame} if frame is not None else {}
        if frame_paths is not None and index < len(frame_paths):
            return {"image_path": frame_paths[index]}
        if args.image:
            return {"image_path": args.image}
        return {}

    if fmt == "mujoco-csv":
        for idx, item in enumerate(iter_mujoco_csv(replay_path, max_range_m=pipeline.terrain.max_range_m)):
            visual = next_visual_kwargs(idx)
            output = pipeline.step(
                item["tof_m"],
                attitude=item["attitude"],
                imu=item["imu"],
                stateless=args.stateless,
                **visual,
            )
            _emit_json(out, output)
        return

    sample_idx = 0
    with replay_path.open(encoding="utf-8") as recording:
        for line_no, raw_line in enumerate(recording, start=1):
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            try:
                packet = json.loads(line)
                visual = next_visual_kwargs(sample_idx)
                output = pipeline.process_packet(
                    packet,
                    frame=visual.get("frame"),
                    marker=None,
                    stateless=args.stateless,
                )
                if output is not None and "image_path" in visual and output["data"]["marker"] is None:
                    output["data"]["marker"] = pipeline.detect_marker(image_path=visual["image_path"])
            except (ValueError, TypeError, KeyError, AttributeError, FileNotFoundError) as exc:
                print(f"replay line {line_no}: {exc}", file=sys.stderr)
                pipeline.terrain.reset()
                output = unknown_packet()
            if output is not None:
                _emit_json(out, output)
                sample_idx += 1


def _run_vision_only(pipeline, args, out):
    if args.image:
        marker = pipeline.detect_marker(image_path=args.image)
        _emit_json(out, {"topic": "perception", "data": {"marker": marker}})
        return

    source = args.video if args.video is not None else args.camera
    count = 0
    for frame_idx, frame in enumerate(_iter_video_frames(source)):
        marker = pipeline.detect_marker(frame=frame)
        _emit_json(
            out,
            {"topic": "perception", "frame": frame_idx, "data": {"marker": marker}},
        )
        count += 1
        if args.max_frames is not None and count >= args.max_frames:
            break


def main():
    parser = argparse.ArgumentParser(description="Hexplorer M3 (Perception) runner")
    parser.add_argument("--geometry", required=True, help="Geometry YAML (M3, M1 CAD v1, or interfaces)")
    parser.add_argument("--m3-config", help="Optional M3 overrides YAML (camera, tolerance, limits)")
    strict_group = parser.add_mutually_exclusive_group()
    strict_group.add_argument("--strict-front-low", dest="strict_front_low", action="store_true", default=None)
    strict_group.add_argument("--no-strict-front-low", dest="strict_front_low", action="store_false")
    parser.add_argument("--allow-resize", action="store_true", help="Resize frames to calibration size")
    parser.add_argument("--stateless", action="store_true", help="Reset ToF median history before each sample")
    parser.add_argument("--output", help="Write JSON output lines to a file instead of stdout")

    sources = parser.add_mutually_exclusive_group()
    sources.add_argument("--replay", help="Recorded telemetry in JSONL or MuJoCo CSV")
    sources.add_argument("--once", action="store_true", help="Run a single sample from CLI flags")
    sources.add_argument("--stdin", action="store_true", help="Read telemetry/IMU JSONL from stdin")
    sources.add_argument("--vision-only", action="store_true", help="Run ArUco marker estimation only")
    sources.add_argument("--bridge", default="ws://localhost:8765")

    parser.add_argument("--format", choices=("auto", "jsonl", "mujoco-csv"), default="auto")
    parser.add_argument("--camera", default="http://hexcam.local:81/stream")
    parser.add_argument("--image", help="Image file path for --once, --replay, or --vision-only")
    parser.add_argument("--video", help="Video file or camera index for --replay or --vision-only")
    parser.add_argument("--frames-dir", help="Directory of sorted frame images paired with --replay")
    parser.add_argument("--max-frames", type=int, help="Maximum frames to read in --vision-only video mode")
    parser.add_argument("--tof", help="7 comma-separated ToF readings in metres or out_of_range/null")
    parser.add_argument("--roll", type=float, default=0.0, help="Roll angle in rad for --once")
    parser.add_argument("--pitch", type=float, default=0.0, help="Pitch angle in rad for --once")
    parser.add_argument("--upside-down", action="store_true", help="Upside-down flag for --once")
    parser.add_argument("--imu", help="IMU sample for --once: ax,ay,az,gx,gy,gz,dt")
    args = parser.parse_args()

    config = load_config(
        args.geometry,
        m3_config_path=args.m3_config,
        strict_front_low=args.strict_front_low,
    )

    if args.once or args.stdin or args.replay or args.vision_only:
        pipeline = PerceptionPipeline(
            config,
            enable_vision=bool(args.vision_only or args.image or args.video or args.frames_dir),
            allow_resize=args.allow_resize,
        )
        out_stream, should_close = _open_output(args.output)
        try:
            if args.once:
                _run_once(pipeline, args, out_stream)
            elif args.stdin:
                _run_stdin(pipeline, args, out_stream)
            elif args.replay:
                _run_replay(pipeline, args, out_stream)
            elif args.vision_only:
                _run_vision_only(pipeline, args, out_stream)
        finally:
            if should_close:
                out_stream.close()
        return

    terrain = Terrain(config)
    camera = CameraFeed(args.camera, config["goal_marker"], allow_resize=args.allow_resize)
    worker = Thread(target=camera.run, daemon=True)
    worker.start()
    try:
        asyncio.run(bridge_loop(terrain, args.bridge, camera))
    except KeyboardInterrupt:
        pass
    finally:
        camera.stop.set()
        worker.join(timeout=4)


if __name__ == "__main__":
    main()