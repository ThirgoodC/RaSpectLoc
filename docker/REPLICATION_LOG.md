---
venue: IROS
year: 2023
repo: ThirgoodC__RaSpectLoc
url: https://github.com/ThirgoodC/RaSpectLoc
commit: df4d825
paper: "RaSpectLoc: RAman SPECTroscopy-dependent robot LOCalisation"
languages: C++, C, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/ (run_demo.sh, run_demo.py, evaluate.py, record_path.py, fetch_data.sh, spectral_term.patch, raspect_tools/)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded SeDAR sequence 0 (2.1 GB, the authors' earlier public dataset); Raman scans rebuilt from it with the authors' own procedure because their bags are offline (404); map, spectra and ground truth bundled"
demo: "particle filter on the paper's 5 min 55 s recording with range only, range + spectra and spectra only, 3 seeds each; ATE compared with Table IV"
run_command: "docker build -t osrr/thirgoodc__raspectloc:demo . && docker/fetch_data.sh <data> 0 && docker run --rm -v <data>:/data:ro osrr/thirgoodc__raspectloc:demo"
result: partial
result_detail: "SeDAR sequence 0 (the 5 min 55 s recording), paper settings, median ATE RMSE of 3 seeds: spectra only 0.172 m (paper 0.14), range + spectra 0.110 m (paper 0.18), range only 2.4 m (lost; paper 0.24; 0.188 m with the launch file start); demo PASS, spectra only by 3 mm; Raman scans rebuilt because the authors bags are offline, and the spectral term, set to 0 in the published code, restored by a patch"
fixes: "authors' rosbags 404 -> rebuilt from the public SeDAR bag with upstream's raycaster, map and ground truth; spectral likelihood hard-coded to 0 in the published code -> commented-out switch restored by a patch in the image (also an uninitialised sum and a skipped update when only spectra are used); hard-coded /home/ct00659 paths -> created in the image; fixed random seed -> optional RASPECT_SEED; trajectory output commented out -> /SeDAR/path recorded; snapshots.ros.org 403 -> packages.ros.org"
image_size: 4.25 GB
build_minutes: 4
work_minutes: 85
date: "2026-12-22"
---

## Summary

RaSpectLoc localises a robot in a floorplan whose walls, doors and furniture carry a material, by comparing Raman
spectra with a particle filter derived from AMCL and SeDAR. The localiser was built on ROS Noetic and run on the
recording the paper times (5 min 55 s). With the paper's settings, **spectra only gives a median ATE RMSE of
0.172 m (3 seeds; paper 0.14 m) and range + spectra 0.110 m (paper 0.18 m)**, and both beat range only. The demo
passes the criterion written before the first run.

It is `partial`, not `success`, because:

- the authors' bags are offline, so the simulated Raman scans were rebuilt (with their procedure, not their files);
- the published code has the spectral term switched off, and it had to be restored from commented-out lines;
- the ranking differs: here range + spectra is better than spectra only, the paper reports the reverse;
- range only (AMCL) gets lost from the paper's stated 2 m / 2 rad start (2.4 m, paper 0.24 m); it reaches a
  comparable 0.188 m only with the launch file's tighter start;
- PoseNet, ORB-SLAM3 and GMapping (Table IV), the weight study (Table III) and the Gazebo plugin were not run.

## Repository

- `src/src/cvssp_tools` (messages, semantic map server), `src/src/cvssp_amcl` (the localiser),
  `src/src/cvssp_rviz_plugins` (not built), `Raman_gazebo_plugin` (not built).
- Bundled: material floorplan `BA00_6.png`, spectra (`raman_spectra`), ground truth of six sequences.
- No issues; two merged pull requests. The other branch, `master` (no common history, about 2 GB), has the same
  localiser code with the same disabled spectral term, plus more Gazebo models and variants of the ground truth.
- No neural networks. CPU only.

## Steps

1. **Data.** The README's https://cvssp.org/data/raspectloc and spelling variants return 404, and the
   web archive has no copy. The code's paths (`Downloads/SeDAR/fullbags/
   materials/TurtlebotTourCVSSP_0_...`) point to the authors' earlier SeDAR dataset, which is public
   (https://cvssp.org/data/sedar, academic use). Its sequence 0 lasts 5:55, as the bag of the paper's Fig. 5, and has
   10674 scans, as many as lines in the bundled ground truth.
2. **How the authors made the Raman scans.** The writer is still in `amcl_node.cpp:882-1080`, commented out: at each
   ground-truth pose, 361 beams are cast in the material map (`map_calc_range`, 12 m) and the ranges and material
   labels are appended to the SeDAR bag as `/raman/semantic/scan`. `docker/raspect_tools` does the same, linked to
   upstream's raycaster. So the scans are simulated and noise-free, in the paper's procedure too as far as the code
   shows; the odometry is real.
3. **Criterion, written before the first run** (sequence 0, paper settings: initial std 2.0 m / 2.0 rad, at most 1000
   particles, Mod. L2, weights 0.5/0.5 for combined, no range for spectra only; the rest as in `cvssp_amcl.launch`;
   median of 3 seeds, ATE RMSE after rigid alignment). PASS if spectra only <= 0.175 m (0.14 + 25 %), combined
   <= 0.225 m (0.18 + 25 %), and spectra only better than range only. It was not changed.
4. **The spectral term is off in the published code**, in the likelihood-field model that the launch file uses and
   the paper evaluates (the beam model still has it). `amcl_semantic.cpp:930` sets `s = 0.00`; the switch over the
   similarity functions is commented out above it (lines 905-929). In addition, line 768 skips the whole update when
   the range and label weights are 0 (spectra only), and `ps` (line 756) is summed without being initialised.
   `docker/spectral_term.patch` restores the switch and fixes these two, in the image only. The Wasserstein case uses
   the clean spectrum (the commented line used `noise_spectra`, which is never filled).
5. **Build.** The localiser and map server compile unchanged on Noetic; `-O2` added to the forced Debug build.
   Runs were limited to 3 CPU cores.
6. **Seeds.** Upstream always starts from the same random seed; an environment variable was added to vary it.
7. **Follow-up runs** after the PASS (they do not change the verdict): tighter start, more seeds, labels, unpatched
   code, other similarity functions.

## Result

Default demo:

```
[demo] seq 0 range    seed 100: ATE rmse 2.425 mean 1.535 median 1.034 sd 1.877 max 10.269 m | ... | 434 poses, 177 s
[demo] seq 0 range    seed 200: ATE rmse 0.650 mean 0.302 median 0.215 sd 0.576 max 6.696 m | ... | 434 poses, 150 s
[demo] seq 0 range    seed 300: ATE rmse 6.315 mean 3.124 median 1.435 sd 5.489 max 29.372 m | ... | 434 poses, 170 s
[demo] seq 0 combined seed 100: ATE rmse 0.097 mean 0.089 median 0.086 sd 0.038 max 0.220 m | ... | 434 poses, 122 s
[demo] seq 0 combined seed 200: ATE rmse 0.111 mean 0.087 median 0.082 sd 0.068 max 0.511 m | ... | 434 poses, 128 s
[demo] seq 0 combined seed 300: ATE rmse 0.110 mean 0.089 median 0.086 sd 0.065 max 0.628 m | ... | 434 poses, 131 s
[demo] seq 0 spectra  seed 100: ATE rmse 0.144 mean 0.118 median 0.105 sd 0.083 max 0.541 m | ... | 434 poses, 139 s
[demo] seq 0 spectra  seed 200: ATE rmse 0.172 mean 0.124 median 0.116 sd 0.120 max 0.982 m | ... | 438 poses, 128 s
[demo] seq 0 spectra  seed 300: ATE rmse 0.273 mean 0.158 median 0.120 sd 0.222 max 1.789 m | ... | 434 poses, 133 s
[demo] check: spectra <= 0.175 m: yes
[demo] check: combined <= 0.225 m: yes
[demo] check: spectra better than range: yes
[demo] RESULT: PASS
```

ATE RMSE in metres, median over the seeds (all seeds in brackets), sequence 0:

| Method | Paper, Table IV | Paper's start (2 m, 2 rad) | Launch file's start (0.32 m, 0.32 rad; 800 particles) |
| --- | --- | --- | --- |
| Range only (AMCL) | 0.24 | 2.425 (2.425, 0.650, 6.315) | 0.188 (0.188, 0.117, 0.215) |
| Range + material labels (SeDAR-like) | 0.19 | 0.184 (0.184, 0.154, 0.249) | not run |
| Range + spectra (combined) | 0.18 | 0.110 (0.097, 0.111, 0.110) | 0.088 (0.093, 0.087, 0.088) |
| Spectra only | 0.14 | 0.172 (0.144, 0.172, 0.273) | 0.127 (0.113, 0.127, 0.131) |

- Two more seeds from the paper's start: combined 0.089, 0.092; spectra only 0.128, 0.151. Medians over the five
  seeds: 0.097 and 0.151 m. The verdict uses the three planned seeds, where spectra only passes by 3 mm.
- RPE RMSE (between consecutive filter updates; medians over five seeds): combined 0.027 m / 2.68 deg (paper,
  Table V: 0.06 / 2.31), spectra only 0.045 m / 2.79 deg (paper: 0.05 / 2.03).
- Code as published (`/ws_upstream`, one seed, paper's start): "combined" 2.816 m, "spectra only" 3.880 m: the filter
  gets lost, because the spectra have no effect.
- Similarity functions, spectra only, one seed (100), paper's start; paper values from Table I:

| Function | Paper | Ours |
| --- | --- | --- |
| Mod. L2 | 0.14 | 0.144 |
| KL divergence | 0.15 | 0.142 |
| SAM | 0.18 | 0.137 |
| Wasserstein | 0.17 | 0.130 |
| SLK | 0.18 | 3.374 (lost) |

One seed cannot rank the first functions: the spread between seeds (0.13-0.27 m) is larger than their differences.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ThirgoodC__RaSpectLoc.git
cd ThirgoodC__RaSpectLoc
docker build -t osrr/thirgoodc__raspectloc:demo .
docker/fetch_data.sh <data> 0          # SeDAR sequence 0, 2.1 GB, academic use only (terms in the script)
docker run --rm -v <data>:/data:ro osrr/thirgoodc__raspectloc:demo
```

About 25 minutes. Follow-ups: append `/opt/raspectloc/docker/run_demo.sh` with `--cov-xy 0.1 --cov-yaw 0.1
--max-particles 800` (launch file's start), `--methods labels`, `--similarity kl-div|SAM|wasserstein|SLK`, or
`--workspace /ws_upstream` (unpatched). `-v <out>:/out -e RASPECT_OUT=/out` keeps trajectories and logs.

## Limitations / notes

- The materials bag was rebuilt, not downloaded. That the paper's bags hold the same content is inferred from the
  commented-out writer and the file names; it could not be checked against the originals.
- Scans are cast from the ground-truth pose in the same map the filter uses, so absolute errors are optimistic for a
  real probe. The base-to-camera offset (about 9 cm) is ignored by the writer but applied by the filter, as upstream.
- With the spectra the code loads (`spectra_sum_norm_256_blrm.txt`, `amcl_semantic.cpp:49`), Mod. L2, KL and SAM are
  close to an exact label match: about 1 for the same material and at most 0.07 for different ones.
  `add_shot_noise` has no effect on them: it draws integers within +-sqrt(x) and every value is below 1
  (`raman_lut.cpp:235`). SLK accumulates in `long long int` (`raman_lut.cpp:388`) and returns 0 for all pairs, so the filter gets no correction and is lost. Did the
  authors use other spectra files for Table I? Not known.
- In the likelihood loop each beam uses the previous beam's bearing (`amcl_semantic.cpp:811` before `:824`), a shift of
  1 degree; left as it is.
- Does the paper's "2.0 m / 2.0 rad" start describe Table IV? Its AMCL value is close to ours only with the launch
  file's start. Not confirmed.
- The SeDAR row uses material labels from the same scans, not the CNN labels of the original SeDAR.
- Only sequence 0 was run. The computer was shared, so run times are only indicative.
- Runs with the same seed are close but not identical (combined, seed 100: 0.097 and, with the final image, 0.092 m).
  Is it the order in which the OpenMP threads add the weights? Not confirmed.

## Reviewer note (2026-12-22)

- Every ATE value of the tables was compared with the log of its run: all agree. In the source, the spectral term is `s = 0.00` (`amcl_semantic.cpp:930`) with the switch commented out above it, as described.
- The result stays `partial`: the scans are rebuilt, the main term of the method had to be restored from commented-out code, and only one of the sequences and part of Table IV were run. The pass for spectra only is narrow (0.172 m against 0.175 m), with seeds from 0.144 to 0.273 m.
- The authors' bags are not in the web archive either (checked on 2026-12-22: no copy of cvssp.org/data/raspectloc).
- SeDAR may be used for academic purposes if these papers are cited: O. Mendez, S. Hadfield, N. Pugeault, R. Bowden, "SeDAR: Reading Floorplans Like a Human", IJCV 2019, and "SeDAR - Semantic Detection and Ranging: Humans can localise without LiDAR, can robots?", ICRA 2018. No data from it is published here.
