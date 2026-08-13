#!/bin/bash
echo "🚀 Başlatılıyor: Sürü İHA (Swarm) Simülasyonu - 4 Adet GÖKZEKA / KARAGUŞ"

# PX4 dizininin varsayılan yeri
PX4_DIR=~/PX4-Autopilot

if [ ! -d "$PX4_DIR" ]; then
    echo "⚠️ HATA: PX4-Autopilot dizini bulunamadı ($PX4_DIR)."
    echo "Lütfen scriptin içindeki PX4_DIR yolunu kendi PX4 kurulumunuza göre güncelleyin."
    exit 1
fi

cd $PX4_DIR

echo "Gazebo üzerinde 4 adet iris (Derinlik Kameralı) drone ayağa kaldırılıyor..."
./Tools/simulation/gazebo-classic/sitl_multiple_run.sh -m iris_depth_camera -n 4
