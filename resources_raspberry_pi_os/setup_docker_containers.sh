#!/bin/bash

# DEXI Docker Containers Setup Script
# This script sets up Docker containers for DEXI builds

# Logging function
log() {
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] $1"
}

log "Setting up DEXI Docker containers..."

# Add dexi user to docker group for container access
usermod -aG docker dexi

################################ NODE-RED SETUP ################################
log "Setting up Node-RED repository..."
if [ "${PROFILE:-full}" = "lite" ]; then
    log "Lite profile: Node-RED skipped"
elif [ ! -d "/home/dexi/node-red-dexi" ]; then
    git clone https://github.com/DroneBlocks/node-red-dexi /home/dexi/node-red-dexi
    chown -R dexi:dexi /home/dexi/node-red-dexi
    log "Node-RED repository cloned successfully"
else
    log "Node-RED repository already exists"
fi
#################################################################################

################################ DOCKER IMAGE ARCHIVES ################################
# Copy Docker image archives to final location for first-boot loading
log "Setting up Docker image archives for first boot..."

# DEXI DroneBlocks image
if [ -f "/tmp/resources/dexi-droneblocks.tar" ]; then
    log "Copying DEXI DroneBlocks image archive to /home/dexi/"
    mkdir -p /home/dexi
    cp /tmp/resources/dexi-droneblocks.tar /home/dexi/dexi-droneblocks.tar
    chown dexi:dexi /home/dexi/dexi-droneblocks.tar
    log "DEXI DroneBlocks image archive copied successfully"
else
    log "WARNING: DEXI DroneBlocks image archive not found at /tmp/resources/dexi-droneblocks.tar"
fi

# DroneBlocks Node-RED image (not in the lite profile)
if [ "${PROFILE:-full}" = "lite" ]; then
    log "Lite profile: Node-RED image not copied"
elif [ -f "/tmp/resources/dexi-node-red.tar" ]; then
    log "Copying DroneBlocks Node-RED image archive to /home/dexi/"
    mkdir -p /home/dexi
    cp /tmp/resources/dexi-node-red.tar /home/dexi/dexi-node-red.tar
    chown dexi:dexi /home/dexi/dexi-node-red.tar
    log "DroneBlocks Node-RED image archive copied successfully"
else
    log "WARNING: DroneBlocks Node-RED image archive not found at /tmp/resources/dexi-node-red.tar"
fi
######################################################################################

################################ IMAGE LOADING SCRIPT ################################
# Create Docker image loading script
cat > /usr/local/bin/load-dexi-images.sh << 'EOF'
#!/bin/bash
echo "Checking for Docker images..."
echo "Current Docker images:"
docker images

# Load DEXI DroneBlocks image (always load from tar if present, replacing any stale base image)
if [ -f /home/dexi/dexi-droneblocks.tar ]; then
    echo "DEXI DroneBlocks archive file found, loading..."
    if docker load -i /home/dexi/dexi-droneblocks.tar; then
        LOADED_TAG=$(docker images droneblocks/dexi-droneblocks --format "{{.Tag}}" | grep -v latest | head -1)
        if [ -n "$LOADED_TAG" ]; then
            docker tag droneblocks/dexi-droneblocks:$LOADED_TAG droneblocks/dexi-droneblocks:latest
            echo "Tagged droneblocks/dexi-droneblocks:$LOADED_TAG as latest"
        fi
        echo "DEXI DroneBlocks image loaded successfully, removing archive"
        rm /home/dexi/dexi-droneblocks.tar
    else
        echo "Failed to load DEXI DroneBlocks image"
        exit 1
    fi
else
    echo "No DEXI DroneBlocks archive file found"
fi

# Load DroneBlocks Node-RED image (always load from tar if present)
if [ -f /home/dexi/dexi-node-red.tar ]; then
    echo "DroneBlocks Node-RED archive file found, loading..."
    if docker load -i /home/dexi/dexi-node-red.tar; then
        LOADED_TAG=$(docker images droneblocks/dexi-node-red --format "{{.Tag}}" | grep -v latest | head -1)
        if [ -n "$LOADED_TAG" ]; then
            docker tag droneblocks/dexi-node-red:$LOADED_TAG droneblocks/dexi-node-red:latest
            echo "Tagged droneblocks/dexi-node-red:$LOADED_TAG as latest"
        fi
        echo "DroneBlocks Node-RED image loaded successfully, removing archive"
        rm /home/dexi/dexi-node-red.tar
    else
        echo "Failed to load DroneBlocks Node-RED image"
        exit 1
    fi
else
    echo "No DroneBlocks Node-RED archive file found"
fi

echo "Updated Docker images:"
docker images
EOF

chmod +x /usr/local/bin/load-dexi-images.sh
#####################################################################################

################################ CONTAINER STARTUP SCRIPT ################################
# Create container startup script
cat > /usr/local/bin/start-dexi-containers.sh << 'EOF'
#!/bin/bash
echo "Starting DEXI containers..."

# Load Docker images first
/usr/local/bin/load-dexi-images.sh

# Check if containers are already running
if docker ps --format "table {{.Names}}" | grep -q "dexi-droneblocks"; then
    echo "DEXI DroneBlocks container already running"
else
    echo "Starting DEXI DroneBlocks container..."
    # The /status page reports host system state, so the container needs to see
    # the host's processes, network, and NetworkManager:
    #   --pid=host        Top Processes panel runs `top`; without it the panel
    #                     sees only the container's ~4 PIDs and shows nothing.
    #                     With it: rosbridge_websocket, micro_ros_agent, etc.
    #   --network host    Network panel reads /sys/class/net + os.networkInterfaces;
    #                     without it, it sees only the docker bridge (172.17.0.x)
    #                     instead of the real wlan0/eth0.
    #   -v .../system_bus_socket  the panel + /api/network/switch shell out to
    #                     nmcli, which needs the host system D-Bus to reach
    #                     NetworkManager (saved connections, wifi mode, switching).
    #   -e PORT=80        under --network host, `-p 80:3000` is ignored, so bind
    #                     the Nuxt server to 80 directly to keep http://<dexi>/ working.
    #   -v /etc/dexi-version, -v /etc/dexi-platform
    #                     the GCS header badge reads these to report which image
    #                     it is running on. They are host files written by the
    #                     image build, so without the mounts the badge has no way
    #                     to know and falls back to "version unknown".
    #
    # Mounted only when present. Bind-mounting a path that does not exist makes
    # Docker create a DIRECTORY there, which leaves a bogus /etc/dexi-version on
    # the host and makes the read fail anyway. /etc/dexi-version is absent on
    # images built before 2026-04-28 and /etc/dexi-platform before v0.21.
    IDENTITY_MOUNTS=""
    for f in /etc/dexi-version /etc/dexi-platform; do
        [ -f "$f" ] && IDENTITY_MOUNTS="$IDENTITY_MOUNTS -v $f:$f:ro"
    done

    docker run -d --restart unless-stopped \
        --pid=host --network host -e PORT=80 \
        -v /run/dbus/system_bus_socket:/run/dbus/system_bus_socket \
        -v /proc/device-tree/model:/etc/device-model:ro \
        $IDENTITY_MOUNTS \
        --name dexi-droneblocks droneblocks/dexi-droneblocks:latest
    echo "DEXI DroneBlocks container started"
fi

if ! docker image inspect droneblocks/dexi-node-red:latest >/dev/null 2>&1; then
    # Lite images ship without Node-RED; never let docker run pull it.
    echo "No Node-RED image on this drone, skipping"
elif docker ps --format "table {{.Names}}" | grep -q "dexi-node-red"; then
    echo "DEXI Node-RED container already running"
else
    echo "Starting DEXI Node-RED container..."
    # --add-host=host.docker.internal:host-gateway lets the bridge-networked
    # node-red reach rosbridge on the host (:9090) by a stable name, so the
    # ROS2 websocket URL (ws://host.docker.internal:9090, baked into the image)
    # keeps working regardless of the drone's LAN IP / AP-vs-network mode.
    docker run -d --restart unless-stopped -p 1880:1880 \
        --add-host=host.docker.internal:host-gateway \
        -v /home/dexi/node-red-dexi/flows:/data \
        --name dexi-node-red droneblocks/dexi-node-red:latest
    echo "DEXI Node-RED container started"
fi

echo "DEXI containers startup complete"
echo "DroneBlocks available at: http://$(hostname -I | awk '{print $1}')/"
echo "Node-RED available at: http://$(hostname -I | awk '{print $1}'):1880"
EOF

chmod +x /usr/local/bin/start-dexi-containers.sh

################################ ONESHOT SYSTEMD SERVICE ################################
# Create oneshot systemd service to start containers on first boot
cat > /etc/systemd/system/dexi-containers-start.service << 'EOF'
[Unit]
Description=Start DEXI Containers (First Boot)
Requires=docker.service
After=docker.service network-online.target
Wants=network-online.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/bin/start-dexi-containers.sh

[Install]
WantedBy=multi-user.target
EOF

# Enable the oneshot service
systemctl enable dexi-containers-start.service

log "DEXI Docker containers oneshot service installed"
log "Containers will start once on first boot and restart automatically via Docker"
log "DroneBlocks container will be available at: http://<pi-ip>/"
log "Node-RED container will be available at: http://<pi-ip>:1880"
#################################################################################