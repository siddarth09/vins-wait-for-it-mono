#!/usr/bin/env python3
"""Run one unchanged cam2 VINS baseline in a fresh, isolated output directory."""

import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import random
import re
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone


class RunFailure(RuntimeError):
    pass


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def positive_seconds(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("duration must be finite and positive")
    return value


def reserve_domain():
    # Local runner instances cooperate through flock; never touch another run's nodes.
    domains = list(range(10, 201))
    random.SystemRandom().shuffle(domains)
    inherited = os.environ.get("ROS_DOMAIN_ID")
    for domain in domains:
        if str(domain) == inherited:
            continue
        lock = open(f"/tmp/vins-experiment-{os.getuid()}-domain-{domain}.lock", "a")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            lock.close()
            continue
        return domain, lock
    raise RunFailure("no free experiment ROS domain lock")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--duration", type=positive_seconds)
    args = parser.parse_args()
    bag = args.bag.resolve()
    out = args.out.resolve()
    # Refuse even an empty existing directory: VINS truncates its CSVs at startup.
    out.mkdir(parents=True, exist_ok=False)
    logs = out / "logs"
    logs.mkdir()
    started = time.monotonic()
    manifest = {
        "started_utc": utc_now(), "bag": str(bag), "out": str(out),
        "requested_duration_s": args.duration, "playback_rate": 1.0,
        "playback_state": "not_started", "processes": {}, "events": [],
        "tracking_failure": False, "shutdown_anomalies": [],
    }
    children = {}
    streams = []
    domain_lock = None
    node = None
    context = None
    executor = None
    rclpy = None
    interrupted = None
    exit_code = 1

    def save():
        (out / "run.json").write_text(json.dumps(manifest, indent=2) + "\n")

    def event(kind, **fields):
        entry = {"event": kind, "utc": utc_now(),
                 "elapsed_s": time.monotonic() - started, **fields}
        manifest["events"].append(entry)
        with (out / "events.jsonl").open("a") as stream:
            stream.write(json.dumps(entry) + "\n")
        save()

    def on_signal(signum, frame):
        nonlocal interrupted
        interrupted = signum

    previous_handlers = {sig: signal.signal(sig, on_signal)
                         for sig in (signal.SIGINT, signal.SIGTERM)}

    def check_interrupt():
        if interrupted is not None:
            raise RunFailure(f"runner interrupted by {signal.Signals(interrupted).name}")

    def spawn(name, command):
        stream = (logs / f"{name}.log").open("wb")
        streams.append(stream)
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True,
                                   cwd=out, env=os.environ.copy())
        children[name] = process
        manifest["processes"][name] = {
            "command": command, "pid": process.pid, "pgid": process.pid,
            "started_utc": utc_now(), "started_elapsed_s": time.monotonic() - started,
            "returncode": None, "shutdown_signals": [],
        }
        event("process_started", name=name, pid=process.pid)
        return process

    def note_exit(name, phase):
        process = children[name]
        record = manifest["processes"][name]
        code = process.poll()
        if code is not None and record["returncode"] is None:
            record.update(returncode=code, exit_observed_utc=utc_now(), exit_phase=phase)
            record["wall_s"] = time.monotonic() - started - record["started_elapsed_s"]
            if code < 0:
                record["termination_signal"] = signal.Signals(-code).name
            event("process_exited", name=name, returncode=code, phase=phase)
        return code

    def check_nodes(phase):
        check_interrupt()
        for name in ("feature_tracker", "vins_estimator", "pose_graph"):
            if name in children and note_exit(name, phase) is not None:
                manifest["tracking_failure"] = phase in ("playback", "drain")
                raise RunFailure(f"{name} exited unexpectedly during {phase}")

    def stop_children():
        nonlocal exit_code
        # All groups were created by this runner. No pkill, ROS daemon stop, or global kill.
        for name in children:
            code = note_exit(name, "before_shutdown")
            if name != "bag_play" and code is not None and exit_code == 0:
                manifest["tracking_failure"] = True
                manifest["failure"] = {"type": "UnexpectedNodeExit",
                                       "message": f"{name} exited before intentional shutdown"}
                exit_code = 1
        for sig, grace in ((signal.SIGINT, 8.0), (signal.SIGTERM, 3.0),
                           (signal.SIGKILL, 2.0)):
            living = [(name, proc) for name, proc in children.items() if proc.poll() is None]
            if not living:
                break
            for name, proc in living:
                manifest["processes"][name]["shutdown_signals"].append(signal.Signals(sig).name)
                event("intentional_shutdown_signal", name=name, signal=signal.Signals(sig).name)
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                if all(proc.poll() is not None for _, proc in living):
                    break
                time.sleep(0.05)
        for name, proc in children.items():
            code = note_exit(name, "intentional_shutdown")
            record = manifest["processes"][name]
            if record["shutdown_signals"] and (code not in (0, -signal.SIGINT) or
                                               len(record["shutdown_signals"]) > 1):
                manifest["shutdown_anomalies"].append({
                    "name": name, "returncode": code,
                    "signals_sent": record["shutdown_signals"],
                    "note": "After intentional stop; not evidence of a playback tracking failure.",
                })
            if code is None:
                manifest["shutdown_anomalies"].append({"name": name, "returncode": None,
                                                       "note": "Did not exit within bounded teardown."})

    try:
        import yaml
        import rclpy as ros_client
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_check_compatible, QoSCompatibility
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        from rosbag2_interfaces.srv import Resume
        rclpy = ros_client

        metadata_path = bag / "metadata.yaml"
        metadata = yaml.safe_load(metadata_path.read_text())["rosbag2_bagfile_information"]
        bag_duration = metadata["duration"]["nanoseconds"] / 1e9
        manifest["bag_metadata"] = {
            "duration_s": bag_duration, "message_count": metadata["message_count"],
            "starting_time_ns": metadata["starting_time"]["nanoseconds_since_epoch"],
            "note": "Bag storage timestamps, not necessarily sensor header timestamps.",
        }
        shutil.copyfile(metadata_path, out / "bag_metadata.yaml")
        share = Path(get_package_share_directory("config_pkg"))
        baseline_path = share / "config/cam2_imu/cam2_imu_config.yaml"
        baseline = baseline_path.read_text()
        effective = baseline
        for key, value in (("output_path", str(out)), ("pose_graph_save_path", str(out) + "/")):
            effective, count = re.subn(rf"^{key}:.*$", f"{key}: {json.dumps(value)}",
                                       effective, flags=re.MULTILINE)
            if count != 1:
                raise RunFailure(f"expected exactly one {key} in baseline config")
        config = out / "effective_config.yaml"
        config.write_text(effective)
        manifest["config"] = {
            "baseline_path": str(baseline_path),
            "baseline_sha256": hashlib.sha256(baseline.encode()).hexdigest(),
            "effective_path": str(config),
            "effective_sha256": hashlib.sha256(effective.encode()).hexdigest(),
            "changed_parameters": ["output_path", "pose_graph_save_path"],
        }
        domain, domain_lock = reserve_domain()
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        os.environ["ROS_LOG_DIR"] = str(logs / "ros")
        os.environ["RCUTILS_COLORIZED_OUTPUT"] = "0"
        os.environ["RCUTILS_LOGGING_BUFFERED_STREAM"] = "0"
        manifest["environment"] = {key: os.environ.get(key) for key in (
            "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS_AUTOMATIC_DISCOVERY_RANGE",
            "RMW_IMPLEMENTATION", "AMENT_PREFIX_PATH", "ROS_LOG_DIR")}
        context = Context()
        rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("vins_experiment_observer", context=context,
                                 enable_rosout=False, start_parameter_services=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        save()

        stdbuf = shutil.which("stdbuf")
        if stdbuf is None:
            raise RunFailure("GNU coreutils stdbuf is required for crash-safe line-buffered logs")
        for name in ("feature_tracker", "vins_estimator", "pose_graph"):
            executable = Path(get_package_prefix(name)) / "lib" / name / name
            params = {"config_file": str(config)}
            if name == "pose_graph":
                params.update(support_file=str(share / "support_files"),
                              visualization_shift_x=0, visualization_shift_y=0,
                              skip_cnt=0, skip_dis=0.0)
            else:
                params["vins_folder"] = str(share) + "/config/../"
            command = [stdbuf, "-oL", "-eL", str(executable), "--ros-args",
                       "-r", f"__node:={name}", "-r", f"__ns:=/{name}"]
            for key, value in params.items():
                command += ["-p", f"{key}:={json.dumps(value)}"]
            spawn(name, command)

        command = ["ros2", "bag", "play", str(bag), "--rate", "1.0",
                   "--start-paused", "--disable-keyboard-controls", "--wait-for-all-acked", "5000"]
        if args.duration is not None:
            command += ["--playback-duration", str(args.duration)]
        player = spawn("bag_play", command)
        manifest["playback_state"] = "waiting_for_endpoints"

        # Paused publishers must be discovered and QoS-compatible with the real
        # subscribers before Resume. Discovery is polled, not replaced by a startup sleep.
        required = [
            ("/camera_array/cam2/image_raw", "image", ("feature_tracker", "feature_tracker")),
            ("/camera_array/cam2/image_raw", "image", ("pose_graph", "pose_graph")),
            ("/imu/imu_compensated", "imu", ("vins_estimator", "vins_estimator")),
            ("/feature_tracker/feature", "feature", ("vins_estimator", "vins_estimator")),
            ("/feature_tracker/restart", "restart", ("vins_estimator", "vins_estimator")),
            ("/vins_estimator/odometry", "odometry", ("pose_graph", "pose_graph")),
            ("/vins_estimator/keyframe_pose", "keyframe_pose", ("pose_graph", "pose_graph")),
            ("/vins_estimator/keyframe_point", "keyframe_point", ("pose_graph", "pose_graph")),
            ("/vins_estimator/extrinsic", "extrinsic", ("pose_graph", "pose_graph")),
        ]
        expected_types = {"image": "sensor_msgs/msg/Image", "imu": "sensor_msgs/msg/Imu",
                          "feature": "sensor_msgs/msg/PointCloud", "restart": "std_msgs/msg/Bool",
                          "odometry": "nav_msgs/msg/Odometry", "keyframe_pose": "nav_msgs/msg/Odometry",
                          "keyframe_point": "sensor_msgs/msg/PointCloud", "extrinsic": "nav_msgs/msg/Odometry"}
        deadline = time.monotonic() + 90.0
        resume = None
        missing = []
        while time.monotonic() < deadline:
            check_nodes("startup")
            if note_exit("bag_play", "startup") is not None:
                raise RunFailure("bag player exited before playback was resumed")
            allowed_nodes = {
                ("feature_tracker", "/feature_tracker"),
                ("vins_estimator", "/vins_estimator"), ("pose_graph", "/pose_graph"),
                ("rosbag2_player", "/"), ("vins_experiment_observer", "/"),
            }
            unexpected = set(node.get_node_names_and_namespaces()) - allowed_nodes
            if unexpected:
                raise RunFailure(f"unrelated nodes discovered in isolated domain: {sorted(unexpected)}")
            missing = []
            endpoints = []
            for topic, kind, (name, namespace) in required:
                pubs = node.get_publishers_info_by_topic(topic)
                subs = [ep for ep in node.get_subscriptions_info_by_topic(topic)
                        if ep.node_name == name and ep.node_namespace == "/" + namespace
                        and ep.topic_type == expected_types[kind]]
                pairs = [(pub, sub) for pub in pubs for sub in subs
                         if pub.topic_type == sub.topic_type and
                         qos_check_compatible(pub.qos_profile, sub.qos_profile)[0]
                         == QoSCompatibility.OK]
                if not pairs:
                    missing.append(f"{topic} -> /{namespace}/{name}")
                else:
                    pub, sub = pairs[0]
                    endpoints.append({"topic": topic, "publisher": pub.node_namespace + "/" + pub.node_name,
                                      "subscriber": sub.node_namespace + "/" + sub.node_name,
                                      "type": pub.topic_type})
            services = [(name, types) for name, types in node.get_service_names_and_types()
                        if "rosbag2_interfaces/srv/Resume" in types]
            if not missing and len(services) == 1:
                resume = node.create_client(Resume, services[0][0])
                if resume.service_is_ready():
                    manifest["ready_endpoints"] = endpoints
                    manifest["resume_service"] = services[0][0]
                    break
                node.destroy_client(resume)
                resume = None
            executor.spin_once(timeout_sec=0.1)
        if resume is None:
            raise RunFailure("endpoint readiness timed out: " + "; ".join(missing))
        event("endpoints_ready")
        future = resume.call_async(Resume.Request())
        deadline = time.monotonic() + 10.0
        while not future.done() and time.monotonic() < deadline:
            check_nodes("startup")
            executor.spin_once(timeout_sec=0.1)
        if not future.done():
            raise RunFailure("bag Resume service timed out")
        future.result()  # Propagate a service error; never claim playback on a failed Resume.
        manifest["playback_state"] = "playing"
        playback_started = time.monotonic()
        event("playback_resumed")
        expected_duration = min(bag_duration, args.duration) if args.duration is not None else bag_duration
        deadline = playback_started + expected_duration + 120.0
        while player.poll() is None:
            check_nodes("playback")
            if time.monotonic() > deadline:
                raise RunFailure("bag playback exceeded bounded wall-time watchdog")
            executor.spin_once(timeout_sec=0.1)
        code = note_exit("bag_play", "playback")
        check_nodes("playback")
        manifest["playback_wall_s"] = time.monotonic() - playback_started
        if code != 0:
            raise RunFailure(f"bag playback exited with return code {code}")
        manifest["playback_state"] = "completed_requested_duration" if args.duration is not None else "completed_full_bag"
        event("playback_completed", returncode=code)

        # CSV writers close each append. Quiescence is a bounded drain heuristic,
        # not proof that every internal queue was empty or every input was processed.
        drain_started = time.monotonic()
        last_change = drain_started
        previous = None
        while time.monotonic() - drain_started < 30.0:
            check_nodes("drain")
            signature = tuple((path.name, path.stat().st_size, path.stat().st_mtime_ns)
                              for path in sorted(out.glob("vins_result_*.csv")))
            if signature != previous:
                previous = signature
                last_change = time.monotonic()
            if time.monotonic() - last_change >= 5.0:
                break
            executor.spin_once(timeout_sec=0.1)
        manifest["drain"] = {
            "wall_s": time.monotonic() - drain_started,
            "csv_quiet_s": time.monotonic() - last_change,
            "reason": "csv_quiescence" if time.monotonic() - last_change >= 5.0 else "30s_limit",
            "queues_proven_empty": False,
        }
        event("drain_finished", **manifest["drain"])
        exit_code = 0
    except (RuntimeError, OSError, ValueError, KeyError, ImportError) as error:
        manifest["failure"] = {"type": type(error).__name__, "message": str(error)}
        if manifest["playback_state"] in ("playing", "waiting_for_endpoints"):
            manifest["playback_state"] = "failed_or_interrupted"
        event("run_failed", **manifest["failure"])
        print(f"Run failed: {error}", file=sys.stderr)
    finally:
        stop_children()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context is not None and context.ok():
            context.shutdown()
        if domain_lock is not None:
            domain_lock.close()
        for stream in streams:
            stream.close()
        manifest["finished_utc"] = utc_now()
        manifest["experiment_wall_s"] = time.monotonic() - started
        manifest["execution_exit_code"] = exit_code
        manifest["status"] = ("failed" if exit_code else "completed_with_shutdown_anomalies"
                              if manifest["shutdown_anomalies"] else "completed")
        save()
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)

    # Analyze failed/empty runs too, preserving all evidence. No ROS nodes remain.
    analysis_command = [sys.executable, str(Path(__file__).with_name("analyze_run.py")), "--run", str(out)]
    try:
        with (logs / "analysis.log").open("wb") as stream:
            analysis = subprocess.run(analysis_command, stdout=stream, stderr=subprocess.STDOUT,
                                      stdin=subprocess.DEVNULL, timeout=60, start_new_session=True)
        analysis_code = analysis.returncode
    except subprocess.TimeoutExpired:
        analysis_code = 124
        manifest["analysis_failure"] = "Analysis exceeded its 60-second wall-time limit."
    manifest["analysis"] = {"command": analysis_command, "returncode": analysis_code}
    manifest["total_wall_s"] = time.monotonic() - started
    manifest["returncode"] = exit_code or analysis_code
    save()
    print(json.dumps({"out": str(out), "status": manifest["status"],
                      "playback_state": manifest["playback_state"],
                      "returncode": manifest["returncode"]}))
    return manifest["returncode"]


if __name__ == "__main__":
    sys.exit(main())
