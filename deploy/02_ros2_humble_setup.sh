#!/bin/bash
set -e
echo "Starting Step 2: ROS 2 Humble setup..."
export DEBIAN_FRONTEND=noninteractive

# Set locale
apt-get update && apt-get install -y locales
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS 2 apt repository
apt-get install -y software-properties-common curl gnupg2 lsb-release
add-apt-repository universe -y
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2
apt-get update
apt-get install -y -q ros-humble-desktop

# Install Colcon and dev tools
apt-get install -y -q python3-colcon-common-extensions python3-rosdep python3-vcstool git build-essential

# Init rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    rosdep init
fi
rosdep update

# Add to bashrc if not exists
if ! grep -q "source /opt/ros/humble/setup.bash" ~/.bashrc; then
    echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
fi

echo "Step 2 Completed successfully!"
