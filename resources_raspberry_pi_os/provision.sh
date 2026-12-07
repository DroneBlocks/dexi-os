#!/bin/bash
# DEXI-OS unified provision script.
#
# Behavior switches on the TARGET env var (cm5 / ark_cm4 / pi5), set by
# raspberry_pi_os.pkr.hcl via:
#   environment_vars = ["TARGET=${var.target}", "BRINGUP_REF=${var.bringup_ref}"]
#
# BRINGUP_REF selects the dexi_bringup ref to clone (default "main"). Pass a
# branch here for release-candidate builds instead of editing the clone line,
# so a feature branch can never be left baked into a release build by accident.

# Stop on build error. The only command that returns non-zero in a healthy
# build is `apt-get upgrade` below (apt exit 100 under the emulated chroot),
# which is explicitly tolerated; verified by a full local build 2026-09-08.
set -e

# Keep stderr. It used to go to /dev/null, which meant a failing step left no
# evidence at all: the code-server extension install failed silently for a
# whole release that way. Errors now land in a log kept in the image.
exec 2> >(tee -a /var/log/dexi-provision.log >&2)

quiet_run() { "$@" >/dev/null 2>&1; }
log() { echo "[$(date '+%Y-%m-%d %H:%M:%S')] $1"; }

if [ -z "$TARGET" ]; then
    log "ERROR: TARGET env var not set (expected cm5 / ark_cm4 / pi5)"
    exit 1
fi
case "$TARGET" in
    cm5|ark_cm4|ark_cm5|pi5) ;;
    *) log "ERROR: unsupported TARGET=$TARGET"; exit 1 ;;
esac

# PROFILE: full (default), or lite = camera via MediaMTX, LED, GCS and ROS 2 only.
# Lite still builds every ROS package (the launch files look some up at parse
# time); it turns YOLO and AprilTag off in the config and skips Node-RED and
# code-server.
PROFILE="${PROFILE:-full}"
case "$PROFILE" in
    full|lite) ;;
    *) log "ERROR: unsupported PROFILE=$PROFILE"; exit 1 ;;
esac
export PROFILE

log "Provisioning DEXI-OS for target: $TARGET (profile: $PROFILE)"

# Source shared apt packages
source /tmp/resources/apt_packages.sh

############################## set up the build process ##############################
# Give apt a DNS resolver that answers from any build host. In the base image
# /etc/resolv.conf is a plain file, not a link to the systemd stub, and it holds
# the ISP resolvers of the network the base was made on (209.18.47.x). Those
# time out from a Hetzner builder, and every apt download hung. NetworkManager
# rewrites the file on the board's first boot.
mkdir -p /run/systemd/resolve
echo 'nameserver 1.1.1.1' > /run/systemd/resolve/stub-resolv.conf
rm -f /etc/resolv.conf
printf 'nameserver 1.1.1.1\nnameserver 8.8.8.8\n' > /etc/resolv.conf
#######################################################################################

#################################### update the OS ####################################
log "Updating system packages..."
apt-get update -y >/dev/null 2>&1
# apt returns 100 in the emulated chroot even when the upgrade is fine, so this
# one command is exempt from set -e. The status is logged rather than discarded.
apt-get upgrade -y >/dev/null 2>&1 || log "WARN: apt-get upgrade returned $?, continuing"

install_common_packages

# CM4 uses pigpio for direct-PWM servo control via DMA daemon (no I2C servo HAT).
if [ "$TARGET" = "ark_cm4" ]; then
    install_pigpio_packages
    systemctl enable pigpiod
fi

log "System packages updated successfully"
#######################################################################################

#################################### ROS workspace ####################################
rm -rf /home/dexi/dexi_ws/*
mkdir -p /home/dexi/dexi_ws/src

cd /home/dexi/dexi_ws
log "Cloning dexi_bringup at ref: ${BRINGUP_REF:-main}"
git clone -b "${BRINGUP_REF:-main}" https://github.com/droneblocks/dexi_bringup /home/dexi/dexi_ws/src/dexi_bringup
# stderr is silenced and `set -e` is off, so a bad ref would otherwise clone
# nothing and let the build finish "successfully" with an empty workspace.
if [ ! -d /home/dexi/dexi_ws/src/dexi_bringup/.git ]; then
    log "ERROR: dexi_bringup clone failed for ref ${BRINGUP_REF:-main}"
    exit 1
fi
log "dexi_bringup at $(git -C /home/dexi/dexi_ws/src/dexi_bringup rev-parse --short HEAD)"
vcs import --input /home/dexi/dexi_ws/src/dexi_bringup/dexi.repos /home/dexi/dexi_ws/src/
source /home/dexi/ros2_jazzy/install/setup.bash

# dexi.repos states intent ("main"); this records what actually got built.
# vcs export walks the directory, so dexi_bringup and dexi_yolo are caught too.
log "Writing source manifest to /etc/dexi-manifest.lock"
vcs export --exact /home/dexi/dexi_ws/src > /etc/dexi-manifest.lock
log "Manifest: $(grep -c 'type: git' /etc/dexi-manifest.lock) packages"

#################################### boot config ####################################
# dexi_bringup config dir uses "cm4" rather than the build target name "ark_cm4"
case "$TARGET" in
    ark_cm4) BOOT_CONFIG_DIR="cm4" ;;
    *)       BOOT_CONFIG_DIR="$TARGET" ;;
esac
log "Writing $BOOT_CONFIG_DIR boot config to /boot/config.txt and /boot/cmdline.txt..."
cat /home/dexi/dexi_ws/src/dexi_bringup/config/$BOOT_CONFIG_DIR/config.txt > /boot/config.txt
cat /home/dexi/dexi_ws/src/dexi_bringup/config/$BOOT_CONFIG_DIR/cmdline.txt > /boot/cmdline.txt

########################### enable i2c module #########################################
echo "i2c-dev" >> /etc/modules
#######################################################################################

#################################### build ROS packages ####################################
# Rosbridge
colcon build --packages-select rosbridge_test_msgs
colcon build --packages-select rosbridge_library
colcon build --packages-select rosapi_msgs
colcon build --packages-select rosapi
colcon build --packages-select rosbridge_msgs
colcon build --packages-select rosbridge_server

# Micro ROS agent
colcon build --packages-select micro_ros_msgs
colcon build --packages-select micro_ros_agent

# DEXI interfaces
colcon build --packages-select dexi_interfaces

# DEXI LED — Python deps differ per platform LED hardware
case "$TARGET" in
    ark_cm4)
        # CM4 uses Adafruit Blinka stack for ripple/loading effects
        pip install --break-system-packages rpi-ws281x
        pip install --break-system-packages adafruit-blinka
        pip install --break-system-packages adafruit-circuitpython-neopixel
        pip install --break-system-packages adafruit-circuitpython-led-animation
        ;;
    cm5|pi5)
        pip install --break-system-packages pi5neo
        ;;
    ark_cm5)
        # ARK wires the strip to GPIO 12, which SPI1 MOSI (GPIO 20) cannot
        # reach, so drive it over the RP1 PIO. pi5neo is kept so the same
        # image can still use the spi backend if the strip is rewired.
        pip install --break-system-packages pi5neo
        pip install --break-system-packages adafruit-blinka
        pip install --break-system-packages adafruit-circuitpython-neopixel
        pip install --break-system-packages Adafruit-Blinka-Raspberry-Pi5-Neopixel
        ;;
esac
colcon build --packages-select dexi_led

# CM4 has its own GPIO package (uses pigpio); CM5/Pi5 use dexi_cpp's TCA9555 driver
if [ "$TARGET" = "ark_cm4" ]; then
    colcon build --packages-select dexi_gpio
fi

# lg library (abyz.me.uk) is a runtime dependency of dexi_cpp's I2C/GPIO code.
# Build it for every target so dexi_cpp links cleanly.
cd /home/dexi
wget http://abyz.me.uk/lg/lg.zip
unzip lg.zip
cd lg
make
make install
cd ..
rm -rf lg.zip lg
cd /home/dexi/dexi_ws

# DEXI CPP / Offboard
colcon build --packages-select px4_msgs
colcon build --packages-select dexi_cpp
colcon build --packages-select dexi_offboard

# AprilTag stack
colcon build --packages-select image_geometry
colcon build --packages-select cv_bridge
colcon build --packages-select apriltag
colcon build --packages-select apriltag_msgs
colcon build --packages-select topic_tools_interfaces
colcon build --packages-select topic_tools
colcon build --packages-select compressed_image_transport
colcon build --packages-select compressed_depth_image_transport
colcon build --packages-select theora_image_transport
colcon build --packages-select zstd_image_transport
colcon build --packages-select image_transport_plugins

# Strip the camera_ros exec_depend from apriltag_ros so it builds before
# camera_ros does. Idempotent — does nothing if camera_ros isn't referenced.
sed -i '/<exec_depend>camera_ros<\/exec_depend>/d' /home/dexi/dexi_ws/src/apriltag_ros/package.xml
colcon build --packages-select apriltag_ros

# Camera packages — all targets get camera_ros (libcamera, CSI). Pi 5 picks
# between camera_ros and dexi_camera at launch based on what is attached.
install_camera_packages
colcon build --packages-select camera_ros
# All targets build dexi_camera (provides camera calibration files; Pi 5 also uses it as the camera node)
colcon build --packages-select dexi_camera

# DEXI yolo
pip install --break-system-packages onnxruntime
colcon build --packages-select dexi_yolo

# DEXI vision: color detection and the bar counter (all targets)
colcon build --packages-select dexi_vision

# DEXI bringup (the launch package and start.bash)
colcon build --packages-select dexi_bringup

# DEXI AprilTag corridor / precision-landing nodes (apriltag_odometry, tag_hop, precision_landing)
colcon build --packages-select dexi_apriltag

# Install DEXI service
cd /home/dexi/dexi_ws/src/dexi_bringup/scripts
./install.bash

#################################### lite profile: MediaMTX camera ####################################
# MediaMTX owns the CSI camera(s): H.264 for browsers (WebRTC :8889) and QGC
# (RTSP :8554), and a 10 fps MJPEG stream that dexi_camera's mediamtx_bridge
# republishes on /cam0 for ROS. mediamtx.service writes its config from the
# probed cameras at every start (dexi_camera mediamtx_config.py).
if [ "$PROFILE" = "lite" ]; then
    MEDIAMTX_VERSION=v1.22.1
    MEDIAMTX_SHA256=8e87db9faa4f875a1edbae708cfc817ded30ea24a0a249a7f30ae46015d53bf7
    curl -fsSL -o /tmp/mediamtx.tar.gz         "https://github.com/bluenviron/mediamtx/releases/download/${MEDIAMTX_VERSION}/mediamtx_${MEDIAMTX_VERSION}_linux_arm64.tar.gz"
    echo "${MEDIAMTX_SHA256}  /tmp/mediamtx.tar.gz" | sha256sum -c -
    tar -xzf /tmp/mediamtx.tar.gz -C /usr/local/bin mediamtx
    rm -f /tmp/mediamtx.tar.gz
    install -m 0644 /home/dexi/dexi_ws/src/dexi_camera/config/mediamtx.service /etc/systemd/system/mediamtx.service
    systemctl enable mediamtx.service

    # Match the camera overlays in config.txt to the sensors plugged in, before
    # mediamtx starts (dexi_camera camera_detect.py; reboots once on a change).
    install -m 0644 /home/dexi/dexi_ws/src/dexi_camera/config/camera-detect.service /etc/systemd/system/camera-detect.service
    systemctl enable camera-detect.service

    # Per-drone config: the camera comes from MediaMTX; AprilTag off (YOLO and
    # the bar counter are already off in the base file).
    CFG=/home/dexi/.dexi-config.yaml
    sed -i '/^  camera:/a\    backend: mediamtx' "$CFG"
    sed -i '/^  apriltag:/,/^  [a-z_]*:$/ s/^    enabled: true/    enabled: false/' "$CFG"
    grep -q '^    backend: mediamtx' "$CFG" || { log "ERROR: camera backend not set in $CFG"; exit 1; }
    log "Lite profile: MediaMTX ${MEDIAMTX_VERSION} installed, camera.backend=mediamtx, apriltag off"
fi

#################################### MAVLink router ####################################
cd /home/dexi
git clone https://github.com/mavlink-router/mavlink-router
cd mavlink-router
git submodule update --init --recursive
meson setup build .
ninja -C build
ninja -C build install
cd /home/dexi
rm -rf mavlink-router

mkdir -p /etc/mavlink-router
case "$TARGET" in
    ark_cm4) MAVLINK_ROUTER_CONF="ark_cm4_main.conf" ;;
    # Same ARK FMU over USB, so the same endpoint config.
    ark_cm5) MAVLINK_ROUTER_CONF="ark_cm4_main.conf" ;;
    *)       MAVLINK_ROUTER_CONF="main.conf" ;;
esac
cp /home/dexi/dexi_ws/src/dexi_bringup/config/mavlink-router/$MAVLINK_ROUTER_CONF /etc/mavlink-router/main.conf
systemctl enable mavlink-router.service

mkdir -p /etc/systemd/system/mavlink-router.service.d
cat > /etc/systemd/system/mavlink-router.service.d/override.conf << 'EOF'
[Service]
ExecStart=
ExecStart=/usr/bin/mavlink-routerd --syslog
Restart=on-failure
RestartSec=5
EOF
########################################################################################

#################################### mavlink2rest ####################################
# Build mavlink2rest (REST/WebSocket bridge for MAVLink) from source in the
# chroot. Upstream ships no prebuilt binaries, so source build is the only
# option. Pinned to SHA 237c8899c29f84d28af02d928263558a31017f3e (tag 1.0.2)
# for parity with the dexi-sim-ftw sim build.
#
# Resulting binary lives at /usr/local/bin/mavlink2rest. The toolchain
# (rustup + cargo + ~/target) is removed at the end of this section to keep
# the flashed image small — without cleanup the chroot would balloon ~1.5 GB.
log "Building mavlink2rest from source (Rust)..."
MAVLINK2REST_SHA=237c8899c29f84d28af02d928263558a31017f3e

# Install rustup non-interactively into /opt so we can wipe it cleanly later.
# Debian Bookworm's stock rustc (1.63) is too old for current mavlink2rest crates.
quiet_run curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs -o /tmp/rustup-init.sh
chmod +x /tmp/rustup-init.sh
RUSTUP_HOME=/opt/rustup CARGO_HOME=/opt/cargo /tmp/rustup-init.sh \
    -y --default-toolchain stable --profile minimal --no-modify-path >/dev/null 2>&1

export PATH="/opt/cargo/bin:$PATH"
export RUSTUP_HOME=/opt/rustup
export CARGO_HOME=/opt/cargo

cd /tmp
git clone https://github.com/mavlink/mavlink2rest.git mavlink2rest
cd mavlink2rest
git checkout "$MAVLINK2REST_SHA"
cargo build --release
strip target/release/mavlink2rest
install -m 0755 target/release/mavlink2rest /usr/local/bin/mavlink2rest

# Tear down toolchain + source — saves ~1.5 GB of chroot bloat.
cd /home/dexi
rm -rf /tmp/mavlink2rest /tmp/rustup-init.sh /opt/rustup /opt/cargo /root/.cargo /root/.rustup
unset CARGO_HOME RUSTUP_HOME

# Systemd unit. Runs as root (matches mavlink-router today). Connects via
# udpout to 127.0.0.1:14770 — the dedicated loopback endpoint added in the
# companion dexi_bringup PR. REST + WS surface is 0.0.0.0:8088 (no auth on
# v0.20; relies on WPA on the dexi_<MAC> hotspot). After=mavlink-router so
# the router endpoint is reachable when we come up.
cat > /etc/systemd/system/mavlink2rest.service << 'EOF'
[Unit]
Description=mavlink2rest - REST/WebSocket bridge for MAVLink, exposes drone telemetry to browser GCS over LAN/Wi-Fi/AP
Documentation=https://github.com/mavlink/mavlink2rest
After=mavlink-router.service network-online.target
Wants=network-online.target

[Service]
Type=simple
User=root
ExecStart=/usr/local/bin/mavlink2rest --connect=udpout:127.0.0.1:14770 --server=0.0.0.0:8088
Restart=on-failure
RestartSec=2
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

systemctl enable mavlink2rest.service
log "mavlink2rest installed at /usr/local/bin/mavlink2rest (SHA $MAVLINK2REST_SHA), service enabled"
########################################################################################

#################################### ARK companion + PX4 firmware ####################################
# Pi 5 has no flight controller attached, skip both
if [ "$TARGET" = "cm5" ] || [ "$TARGET" = "ark_cm4" ] || [ "$TARGET" = "ark_cm5" ]; then
    cd /home/dexi
    git clone https://github.com/DroneBlocks/ark_companion_scripts.git /home/dexi/ark_companion_scripts
    cd /home/dexi/ark_companion_scripts
    log "Installing ark_companion scripts to /usr/bin"
    for file in "pi/scripts/"*; do
        cp $file /usr/bin
    done

    case "$TARGET" in
        cm5)     PX4_FIRMWARE="ark_pi6x_default_v1.16.1.px4" ;;
        ark_cm5) PX4_FIRMWARE="ark_pi6x_default_v1.16.1.px4" ;;
        # v1.16.2 merged the optical-flow fix upstream, so ark_cm4 no longer
        # needs the separate -flow-fix variant.
        ark_cm4) PX4_FIRMWARE="ark_pi6x_default_v1.16.2.px4" ;;
    esac
    cp /tmp/resources/$PX4_FIRMWARE /home/dexi/
    log "Staged PX4 firmware: $PX4_FIRMWARE"
fi
######################################################################################################

#################################### DEXI networking ####################################
log "Setting up DEXI networking..."
cd /tmp
git clone https://github.com/DroneBlocks/dexi-networking.git
cd dexi-networking
./install.sh

cat > /etc/systemd/system/dexi-hotspot-setup.service << 'EOF'
[Unit]
Description=DEXI Hotspot Setup
After=network.target
Wants=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/bin/dexi-hotspot-setup.sh
Restart=no

[Install]
WantedBy=multi-user.target
EOF

cat > /usr/local/bin/dexi-hotspot-setup.sh << 'EOF'
#!/bin/bash
sleep 10
PARTIAL_MAC=$(cat /sys/class/net/wlan0/address | awk -F: '{print $(NF-1)$NF}')
DEXI_SSID="dexi-$PARTIAL_MAC"
/usr/local/bin/dexi/create_hotspot.sh "$DEXI_SSID" "droneblocks"
systemctl disable dexi-hotspot-setup.service
EOF

chmod +x /usr/local/bin/dexi-hotspot-setup.sh
systemctl enable dexi-hotspot-setup.service

log "DEXI networking installed - hotspot will be created on first boot"

# The base image carries a Wi-Fi profile left by Raspberry Pi Imager
# ("preconfigured", a private network and its password). Ship no saved networks:
# the hotspot is created on first boot and nothing else belongs on a new drone.
rm -f /etc/NetworkManager/system-connections/*.nmconnection

cd /
rm -rf /tmp/dexi-networking
##########################################################################################

#################################### Docker containers ####################################
log "Running Docker containers setup script..."
if [ -f "/tmp/resources/setup_docker_containers.sh" ]; then
    chmod +x /tmp/resources/setup_docker_containers.sh
    /tmp/resources/setup_docker_containers.sh
    log "Docker setup script completed"
else
    log "ERROR: Docker setup script not found at /tmp/resources/setup_docker_containers.sh"
fi
###########################################################################################

#################################### code-server ####################################
log "Running code-server setup script..."
if [ "$PROFILE" = "lite" ]; then
    log "Lite profile: code-server skipped"
elif [ -f "/tmp/resources/setup_code_server.sh" ]; then
    chmod +x /tmp/resources/setup_code_server.sh
    /tmp/resources/setup_code_server.sh
    log "Code-server setup script completed"
else
    log "ERROR: Code-server setup script not found at /tmp/resources/setup_code_server.sh"
fi

# The DEXI nodes run as root and scripts in code-server run as dexi. Fast DDS shared
# memory between the two users drops data, so a dexi script never hears back from a
# service or topic. Forcing UDP fixes it without running scripts under sudo.
if ! grep -q FASTDDS_BUILTIN_TRANSPORTS /home/dexi/.bashrc; then
    sed -i '/ros2_jazzy\/install\/setup.bash/i export FASTDDS_BUILTIN_TRANSPORTS=UDPv4' /home/dexi/.bashrc
    grep -q FASTDDS_BUILTIN_TRANSPORTS /home/dexi/.bashrc || echo 'export FASTDDS_BUILTIN_TRANSPORTS=UDPv4' >> /home/dexi/.bashrc
fi
log "dexi shell: Fast DDS over UDP ($(grep -c FASTDDS_BUILTIN_TRANSPORTS /home/dexi/.bashrc) line)"
######################################################################################

# Embed build version for traceability (readable on device via `cat /etc/dexi-version`)
if [ -f /tmp/resources/build_version ]; then
    cp /tmp/resources/build_version /etc/dexi-version
    log "Embedded version: $(cat /etc/dexi-version)"
fi

#################################### image slimming ####################################
# Remove build output that is genuinely unused at runtime, then zero the free
# space so the deletions actually shrink the published image.
log "Slimming image..."

# DO NOT delete /home/dexi/ros2_jazzy/build. It looks like disposable build
# output but the ROS 2 Python packages are installed in setuptools develop
# (editable) mode: their .egg-info metadata lives under build/<pkg>/ and the
# pythonpath_develop.sh hooks put those directories on PYTHONPATH. Removing it
# gives "PackageNotFoundError: No package metadata was found for ros2cli" and
# dexi.service fails to start. Verified on a Pi 5, 2026-09-10.
# Note the absence of symlinks from install/ into build/ does NOT mean build/
# is safe to remove; develop-mode installs depend on it without symlinks.
#
# Only colcon's log output is safe here.
rm -rf /home/dexi/ros2_jazzy/log

# Lite profile: trim ROS 2 itself (measured on a v0.24.2 CM4: 12 GB in ros2_jazzy).
#  1. Compiled leftovers: .o/.a under build/ (~5 GB). Nothing at runtime uses them.
#     build/ itself must stay: install/ links into it ~10,000 times (headers, CMake,
#     Python, env hooks); the only install link to a .a is test_tracetools' own.
#  2. RViz and rqt (~4 GB): desktop GUI tools, nothing on the drone depends on them.
if [ "$PROFILE" = "lite" ]; then
    R=/home/dexi/ros2_jazzy
    BEFORE=$(du -sm "$R" | cut -f1)
    find "$R/build" -type f \( -name '*.o' -o -name '*.a' \) -delete
    rm -rf "$R"/build/rviz* "$R"/install/rviz* "$R"/build/rqt* "$R"/install/rqt*
    log "Lite profile: ros2_jazzy trimmed from ${BEFORE} MB to $(du -sm "$R" | cut -f1) MB"
fi

# dexi_ws/build is deliberately KEPT. Editing and rebuilding DEXI packages
# on-device through code-server is a supported workflow, and removing it would
# force a full rebuild on the Pi.

apt-get clean
rm -rf /var/lib/apt/lists/*
# Truncate build-time logs but keep our own provisioning log, which is the
# only record of what happened during the build.
find /var/log -type f ! -name 'dexi-provision.log' -exec truncate -s 0 {} + 2>/dev/null || true

log "Slimming: $(df -h / | awk 'NR==2{print $3" used, "$4" free"}')"

# No zero-fill here. The image is shrunk to fit after the build instead, which
# achieves the same compression benefit, also shrinks the uncompressed .img,
# and avoids forcing the sparse image file to fully allocate on the build host
# (that cost ~9 GB of host disk per build and repeatedly filled the runner).
log "Slimming complete"
########################################################################################

# Record the build target. start.bash reads this instead of guessing from the
# device-tree model, which cannot tell a CM5 on the ARK carrier from a CM5 on
# the DroneBlocks carrier.
echo "$TARGET" > /etc/dexi-platform
echo "$PROFILE" > /etc/dexi-profile
log "Platform marker: $(cat /etc/dexi-platform)"

# UTC, not the base image's Europe/London. A board in Texas was logging BST.
ln -sf /usr/share/zoneinfo/UTC /etc/localtime
echo "UTC" > /etc/timezone
log "Timezone: $(cat /etc/timezone)"

# No RTC on these boards, so the clock starts at whatever fake-hwclock saved.
# Seed it with the build date: worst case a board is behind by its shelf time,
# instead of behind by however long the base image has existed.
date -u '+%Y-%m-%d %H:%M:%S' > /etc/fake-hwclock.data
log "fake-hwclock seeded: $(cat /etc/fake-hwclock.data)"

chown -R dexi:dexi /home/dexi
log "Provisioning complete for target: $TARGET"
