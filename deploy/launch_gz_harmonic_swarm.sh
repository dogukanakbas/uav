#!/bin/bash
echo "🚀 Başlatılıyor: Sürü İHA (Swarm) Simülasyonu (Yeni Nesil Gazebo Harmonic)"

# Headless by default: PX4's own init script (px4-rc.gzsim) only starts the Gazebo
# GUI client ("gz sim -g") when $HEADLESS is unset -- and that GUI is a full 3D
# renderer that costs a real CPU core + several hundred MB RAM for a window nobody
# is watching most of the time. Drone camera feed / telemetry / control already come
# through the GCS web dashboard (gcs_server_node.py), not this window.
#
# To see the actual Gazebo 3D view occasionally instead of leaving it running
# permanently:
#   - one-off: `SHOW_GUI=1 ./launch_gz_harmonic_swarm.sh` (needs a display, e.g. XRDP), or
#   - attach to an already-running headless sim without restarting anything:
#     `ssh -X <server>` then run `gz sim -g` (connects over Gazebo Transport).
if [ "${SHOW_GUI:-0}" != "1" ]; then
    export HEADLESS=1
fi

PX4_DIR=~/PX4-Autopilot

if [ ! -d "$PX4_DIR" ]; then
    echo "⚠️ HATA: PX4-Autopilot dizini bulunamadı ($PX4_DIR)."
    exit 1
fi

cd $PX4_DIR

export PX4_GZ_WORLDS=$PX4_DIR/Tools/simulation/gz/worlds
export PX4_GZ_MODELS=$PX4_DIR/Tools/simulation/gz/models
export GZ_SIM_RESOURCE_PATH=$PX4_DIR/Tools/simulation/gz/models:$GZ_SIM_RESOURCE_PATH

echo "Arka plandaki eski Gazebo pencereleri temizleniyor..."
killall -9 gz 2>/dev/null
killall -9 ruby 2>/dev/null
pkill -x px4 2>/dev/null
sleep 2

# Clean old shared parameter files that cause corruption
rm -f parameters.bson parameters_backup.bson dataman

# Uçakları başlat
echo "Uçaklar Gazebo'ya ekleniyor..."

# Drone 1
mkdir -p "$PX4_DIR/build/px4_sitl_default/instance_1"
cp "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" "$PX4_DIR/build/px4_sitl_default/instance_1/default.sdf"
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL=x500_depth PX4_GZ_MODEL_POSE="0,0,0,0,0,0" UXRCE_DDS_NS=px4_1 ./build/px4_sitl_default/bin/px4 -i 1 -d -w "$PX4_DIR/build/px4_sitl_default/instance_1" "$PX4_DIR/build/px4_sitl_default/etc" >out1.log 2>err1.log &
sleep 5

# Drone 2
mkdir -p "$PX4_DIR/build/px4_sitl_default/instance_2"
cp "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" "$PX4_DIR/build/px4_sitl_default/instance_2/default.sdf"
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL=x500_depth PX4_GZ_MODEL_POSE="0,2,0,0,0,0" UXRCE_DDS_NS=px4_2 ./build/px4_sitl_default/bin/px4 -i 2 -d -w "$PX4_DIR/build/px4_sitl_default/instance_2" "$PX4_DIR/build/px4_sitl_default/etc" >out2.log 2>err2.log &

# Drone 3
mkdir -p "$PX4_DIR/build/px4_sitl_default/instance_3"
cp "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" "$PX4_DIR/build/px4_sitl_default/instance_3/default.sdf"
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL=x500_depth PX4_GZ_MODEL_POSE="0,4,0,0,0,0" UXRCE_DDS_NS=px4_3 ./build/px4_sitl_default/bin/px4 -i 3 -d -w "$PX4_DIR/build/px4_sitl_default/instance_3" "$PX4_DIR/build/px4_sitl_default/etc" >out3.log 2>err3.log &

# Drone 4
mkdir -p "$PX4_DIR/build/px4_sitl_default/instance_4"
cp "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" "$PX4_DIR/build/px4_sitl_default/instance_4/default.sdf"
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL=x500_depth PX4_GZ_MODEL_POSE="0,6,0,0,0,0" UXRCE_DDS_NS=px4_4 ./build/px4_sitl_default/bin/px4 -i 4 -d -w "$PX4_DIR/build/px4_sitl_default/instance_4" "$PX4_DIR/build/px4_sitl_default/etc" >out4.log 2>err4.log &

echo "Tüm uçaklar eklendi! Uçuşa hazırız."
wait
