# RaSpectLoc (Thirgood, Mendez, Ling, Storey, Hadfield, "RaSpectLoc: RAman SPECTroscopy-dependent robot
# LOCalisation", IROS 2023) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:   docker build -t osrr/thirgoodc__raspectloc:demo .
#
# Data:    the authors' rosbags (https://cvssp.org/data/raspectloc) are offline (404). As far as the code
#          shows, they were made from the authors' public SeDAR dataset (https://cvssp.org/data/sedar) by casting
#          beams from the ground-truth poses into the material map; docker/raspect_tools repeats that procedure.
#          SeDAR is for academic use only and must be cited: see docker/fetch_data.sh. The image holds no SeDAR data.
#          docker/fetch_data.sh <data> [sequence ...]   downloads the SeDAR sequences (default 0; 2.1 GB)
#
# Demo:    docker run --rm -v <data>:/data:ro osrr/thirgoodc__raspectloc:demo
#          Runs the particle filter on sequence 0 with range only (AMCL), range + spectra and spectra only,
#          three seeds each, and compares the ATE with Table IV. Ends with "[demo] RESULT: PASS|FAIL".
#          See docker/run_demo.py --help for other sequences, similarity functions and settings;
#          add -v <out>:/out -e RASPECT_OUT=/out (<out> writable for uid 1000) to keep trajectories and logs.
#
# Changes to upstream code (docker/spectral_term.patch, applied in the image only): the spectral term, which is
# hard-coded to 0 in the published likelihood-field model, is restored from the commented-out code next to it.
# A second workspace, /ws_upstream, holds the unpatched code.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403 Forbidden: use packages.ros.org with the current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        libsdl1.2-dev libsdl-image1.2-dev libyaml-cpp-dev liboctomap-dev lsb-release patch python3-numpy \
        ros-noetic-cmake-modules ros-noetic-camera-calibration-parsers ros-noetic-dynamic-reconfigure \
        ros-noetic-eigen-conversions ros-noetic-laser-geometry ros-noetic-octomap ros-noetic-rostest \
        ros-noetic-tf-conversions ros-noetic-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY src/src/cvssp_tools /ws/src/cvssp_tools
COPY src/src/cvssp_amcl /ws/src/cvssp_amcl
COPY docker/raspect_tools /ws/src/raspect_tools
COPY docker/spectral_term.patch /tmp/spectral_term.patch

# CMakeLists.txt forces CMAKE_BUILD_TYPE=Debug; -O2 is added through the debug flags (asserts stay on).
RUN . /opt/ros/noetic/setup.sh \
    && mkdir -p /ws_upstream/src && cp -r /ws/src/cvssp_tools /ws/src/cvssp_amcl /ws_upstream/src/ \
    && patch -d /ws/src/cvssp_amcl -p1 < /tmp/spectral_term.patch \
    && for w in /ws_upstream /ws; do \
         cd "$w" && catkin_make -j3 "-DCMAKE_CXX_FLAGS_DEBUG=-g -O2" "-DCMAKE_C_FLAGS_DEBUG=-g -O2" || exit 1; \
       done

# The code reads the spectra from, and writes a label file to, the author's home directory.
RUN useradd -m -u 1000 raspect
COPY --chown=raspect:raspect raman_spectra /home/ct00659/Downloads/raman_alt_1
COPY Groundtruths /opt/raspectloc/Groundtruths
COPY docker/*.py docker/*.sh /opt/raspectloc/docker/
RUN chmod -R a+rX /opt/raspectloc /home/ct00659 && chmod +x /opt/raspectloc/docker/*

ENV PYTHONUNBUFFERED=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
USER raspect
CMD ["/opt/raspectloc/docker/run_demo.sh"]
