#!/bin/bash
set -e
echo "Starting Step 4: PX4 Autopilot setup..."
export DEBIAN_FRONTEND=noninteractive

# Clone PX4
cd /root
if [ ! -d "PX4-Autopilot" ]; then
    git clone https://github.com/PX4/PX4-Autopilot.git --recursive
fi
cd PX4-Autopilot

# Install dependencies using their script
bash ./Tools/setup/ubuntu.sh

# Build PX4 SITL for Gazebo
make px4_sitl

echo "Step 4 Completed successfully!"
