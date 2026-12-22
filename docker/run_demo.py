#!/usr/bin/env python3
"""RaSpectLoc demo: runs the particle filter on a SeDAR sequence and compares the ATE with Table IV.

For each sequence the "materials" bag is rebuilt (see raspect_tools/src/make_raman_bag.cpp), then upstream's
cvssp_amcl.launch is run once per method and seed. The pass criterion (sequence 0, median of the seeds, default
settings) is: spectra only <= 0.175 m, combined <= 0.225 m (paper values + 25 %), and spectra only better than
range only.
"""
import argparse
import glob
import json
import os
import statistics
import subprocess
import sys
import tempfile
import time

from evaluate import evaluate

GT_DIR = "/opt/raspectloc/Groundtruths"
LIMITS = {"spectra": 0.175, "combined": 0.225}
# name: (weight_depth, weight_labels, weight_spectra, use_depth, paper ATE RMSE in Table IV)
METHODS = {
    "range": (1.0, 0.0, 0.0, True, 0.24),        # AMCL
    "labels": (0.5, 0.5, 0.0, True, 0.19),       # SeDAR, with material labels
    "combined": (0.5, 0.0, 0.5, True, 0.18),     # RaSpectLoc (combined)
    "spectra": (0.0, 0.0, 1.0, False, 0.14),     # RaSpectLoc (materials only)
    "none": (0.0, 0.0, 0.0, True, None),         # no correction: odometry through the motion model
}


def stop(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def ros_env(workspace, seed=None):
    """Environment of a catkin workspace (devel/env.sh prints it through env)."""
    out = subprocess.run([workspace + "/devel/env.sh", "env", "-0"], check=True, stdout=subprocess.PIPE).stdout
    env = dict(item.split("=", 1) for item in out.decode().split("\0") if "=" in item)
    if seed is not None:
        env["RASPECT_SEED"] = str(seed)
    return env


def initial_pose(gt_file):
    """x, y, yaw of the first ground-truth pose, as in the launch file's comments."""
    import numpy as np
    with open(gt_file) as f:
        v = [float(x) for x in f.readline().split()]
    return v[1], v[2], float(2 * np.arctan2(v[6], v[7]))


def make_bag(sedar_bag, gt_file, out_bag, map_yaml, log):
    env = ros_env("/ws")
    server = subprocess.Popen(["rosrun", "cvssp_tools", "map_server", map_yaml], env=env, stdout=log, stderr=log)
    try:
        subprocess.run(["rosrun", "raspect_tools", "make_raman_bag", sedar_bag, gt_file, out_bag], env=env, check=True)
    finally:
        stop(server)


def run_filter(args, method, seed, bag, pose, prefix):
    wz, wl, ws, use_depth, _ = METHODS[method]
    env = ros_env(args.workspace, seed)
    traj = prefix + ".txt"
    recorder = subprocess.Popen([sys.executable, os.path.join(os.path.dirname(__file__), "record_path.py"), traj],
                                env=env)
    cmd = ["roslaunch", "--wait", "cvssp_amcl", "cvssp_amcl.launch", "argument2:=" + bag,
           "weight_depth:=%g" % wz, "weight_labels:=%g" % wl, "weight_spectra:=%g" % ws,
           "use_depth:=" + str(use_depth).lower(), "similarity_func:=" + args.similarity,
           "initial_pose_x:=%f" % pose[0], "initial_pose_y:=%f" % pose[1], "initial_pose_a:=%f" % pose[2],
           "initial_cov_xx:=%g" % args.cov_xy, "initial_cov_yy:=%g" % args.cov_xy, "initial_cov_aa:=%g" % args.cov_yaw,
           "max_particles:=%d" % args.max_particles, "min_particles:=%d" % args.min_particles]
    start = time.time()
    with open(prefix + ".log", "w") as log:
        launch = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            # map_server keeps roslaunch alive: wait for the filter's own end-of-bag message
            while launch.poll() is None and time.time() - start < args.timeout:
                time.sleep(1)
                with open(prefix + ".log", errors="replace") as f:
                    text = f.read()
                if "Bag complete" in text or "cvssp_amcl-3] process has" in text:
                    time.sleep(1)
                    break
        finally:
            stop(launch)
            stop(recorder)
    with open(prefix + ".log", errors="replace") as f:
        if "Bag complete" not in f.read():
            print("[demo] %s: the filter did not reach the end of the bag" % os.path.basename(prefix))
            return None
    return traj, time.time() - start


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sequences", type=int, nargs="+", default=[0])
    parser.add_argument("--methods", nargs="+", default=["range", "combined", "spectra"], choices=sorted(METHODS))
    parser.add_argument("--seeds", type=int, nargs="+", default=[100, 200, 300])
    parser.add_argument("--similarity", default="mod", choices=["mod", "SAM", "kl-div", "wasserstein", "SLK"])
    parser.add_argument("--cov-xy", type=float, default=4.0, help="initial variance in x and y (paper: 2.0 m std)")
    parser.add_argument("--cov-yaw", type=float, default=4.0, help="initial variance in yaw (paper: 2.0 rad std)")
    parser.add_argument("--max-particles", type=int, default=1000)
    parser.add_argument("--min-particles", type=int, default=250)
    parser.add_argument("--map", default="/ws/src/cvssp_tools/map/BA00_6.yaml")
    parser.add_argument("--workspace", default="/ws", help="/ws (spectral term restored) or /ws_upstream (as published)")
    parser.add_argument("--timeout", type=float, default=3600, help="seconds per run")
    args = parser.parse_args()

    data = os.environ.get("RASPECT_DATA", "/data")
    out = os.environ.get("RASPECT_OUT") or tempfile.mkdtemp(prefix="raspectloc_")
    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    results = []
    try:
        time.sleep(3)
        for seq in args.sequences:
            gt = "%s/TurtlebotTourCVSSP_%d_map6.txt" % (GT_DIR, seq)
            bags = sorted(glob.glob("%s/seq%d/**/*.bag" % (data, seq), recursive=True))
            if not bags:
                print("[demo] no bag in %s/seq%d: run docker/fetch_data.sh" % (data, seq))
                return 2
            bag = "%s/materials_%d.bag" % (out, seq)
            with open("%s/map_server_%d.log" % (out, seq), "w") as log:
                make_bag(bags[0], gt, bag, args.map, log)
            for method in args.methods:
                for seed in args.seeds:
                    name = "seq%d_%s_%s_%d" % (seq, method, args.similarity, seed)
                    done = run_filter(args, method, seed, bag, initial_pose(gt), os.path.join(out, name))
                    if done is None:
                        results.append(dict(seq=seq, method=method, seed=seed, failed=True))
                        continue
                    ev = evaluate(done[0], gt)
                    results.append(dict(seq=seq, method=method, seed=seed, seconds=done[1], **ev))
                    print("[demo] seq %d %-8s seed %d: ATE rmse %.3f mean %.3f median %.3f sd %.3f max %.3f m | map-frame "
                          "rmse %.3f m | RPE rmse %.3f m %.2f deg | %d poses, %.0f s"
                          % (seq, method, seed, *[ev["ate"][k] for k in ("rmse", "mean", "median", "sd", "max")],
                             ev["map_frame"]["rmse"], ev["rpe_m"]["rmse"], ev["rpe_deg"]["rmse"], ev["poses"], done[1]))
    finally:
        stop(core)
        with open(os.path.join(out, "results_%s.json" % args.similarity), "w") as f:
            json.dump({"args": vars(args), "results": results}, f, indent=1)

    med = {}
    print("[demo] median ATE RMSE over the seeds (similarity: %s)" % args.similarity)
    for seq in args.sequences:
        for method in args.methods:
            runs = [r for r in results if r["seq"] == seq and r["method"] == method]
            if any(r.get("failed") for r in runs):
                print("[demo]   seq %d %-8s FAILED RUN" % (seq, method))
                continue
            med[seq, method] = statistics.median(r["ate"]["rmse"] for r in runs)
            paper = METHODS[method][4]
            print("[demo]   seq %d %-8s %.3f m   paper (Table IV): %s"
                  % (seq, method, med[seq, method], "-" if paper is None else "%.2f m" % paper))
    need = [(0, m) for m in ("range", "combined", "spectra")]
    if any(k not in med for k in need):
        incomplete = any(r.get("failed") for r in results)
        print("[demo] RESULT: %s" % ("FAIL (failed run)" if incomplete else "no verdict (needs sequence 0 with range, "
                                     "combined and spectra)"))
        return 1 if incomplete else 0
    checks = {"spectra <= %.3f m" % LIMITS["spectra"]: med[0, "spectra"] <= LIMITS["spectra"],
              "combined <= %.3f m" % LIMITS["combined"]: med[0, "combined"] <= LIMITS["combined"],
              "spectra better than range": med[0, "spectra"] < med[0, "range"]}
    for text, ok in checks.items():
        print("[demo] check: %s: %s" % (text, "yes" if ok else "no"))
    print("[demo] RESULT: %s" % ("PASS" if all(checks.values()) else "FAIL"))
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
