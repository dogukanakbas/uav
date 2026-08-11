#!/bin/bash
set -e
echo "Starting Step 5: Bridges setup..."
export DEBIAN_FRONTEND=noninteractive

# Install ros-gz-bridge
apt-get update
apt-get install -y -q ros-humble-ros-gz

# Clone and build MicroXRCEAgent
cd /root
if [ ! -d "Micro-XRCE-DDS-Agent" ]; then
    git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
fi
cd Micro-XRCE-DDS-Agent
mkdir -p build
cd build
cmake ..
make -j8
make install
ldconfig /usr/local/lib/

echo "Step 5 Completed successfully!"
