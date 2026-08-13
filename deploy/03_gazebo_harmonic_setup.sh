#!/bin/bash
set -e
echo "Starting Step 3: Gazebo Harmonic setup..."
export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y curl lsb-release gnupg

curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

apt-get update
apt-get install -y -q gz-harmonic

echo "Step 3 Completed successfully!"
