#!/bin/bash
set -e
echo "Starting Step 1: GUI and XRDP setup..."
export DEBIAN_FRONTEND=noninteractive

# Update system
apt-get update
apt-get upgrade -y -q

# Install XFCE and XRDP
apt-get install -y -q xfce4 xfce4-goodies xrdp dbus-x11 x11-xserver-utils

# Configure XRDP to use XFCE
echo "xfce4-session" > ~/.xsession
sed -i.bak '/fi/a #xrdp multiple users configuration \n xfce-session \n' /etc/xrdp/startwm.sh
adduser xrdp ssl-cert

# Fix polget issue for remote desktop
cat <<EOF > /etc/polkit-1/localauthority/50-local.d/45-allow-colord.pkla
[Allow Colord all Users]
Identity=unix-user:*
Action=org.freedesktop.color-manager.create-device;org.freedesktop.color-manager.create-profile;org.freedesktop.color-manager.delete-device;org.freedesktop.color-manager.delete-profile;org.freedesktop.color-manager.modify-device;org.freedesktop.color-manager.modify-profile
ResultAny=no
ResultInactive=no
ResultActive=yes
EOF

systemctl restart xrdp
systemctl enable xrdp

echo "Step 1 Completed successfully!"
