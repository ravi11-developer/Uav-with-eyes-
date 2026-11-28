#!/usr/bin/env bash
# A7: one-time setup of the Raspberry Pi 5 (8 GB, Raspberry Pi OS Bookworm 64-bit) for Pushpak Vimaan.
#   - Arducam B0266 stereo kit (2x OV9281 on the CamArray HAT) via the Pivariety libcamera stack
#   - UART0 (GPIO14/15) to the Pixhawk 2.4.8 TELEM2 (ArduCopter SERIAL2) at 921600 baud
#   - UART2 (GPIO4/5) to the MicoAir MTF-01 at 115200 (flow forwarded to ArduPilot by flight/mtf01.py)
#   - repo + Python venv + systemd service (pushpak.service)
# Run as the normal user (sudo is used inside):  bash pi/setup_pi.sh
# Pi 4 fallback: the same steps work on Bookworm; on a Pi 4 the 15-pin cable is used (see docs).
set -euo pipefail

REPO_DIR=${REPO_DIR:-$HOME/pushpak-vimaan-terrain-clearance}
REPO_URL=${REPO_URL:-https://github.com/VaNsH-IIIT/pushpak-vimaan-terrain-clearance.git}
CONFIG=/boot/firmware/config.txt
[ -f "$CONFIG" ] || CONFIG=/boot/config.txt          # older OS images

step() { echo; echo "=== $* ==="; }

step "1/7 OS packages"
sudo apt-get update
sudo apt-get install -y git python3-venv python3-pip python3-numpy python3-opencv \
    python3-yaml python3-scipy python3-picamera2 i2c-tools

step "2/7 Arducam Pivariety libcamera stack (B0266 stereo kit)"
ARDU_DIR=$HOME/arducam
mkdir -p "$ARDU_DIR"
if [ ! -x "$ARDU_DIR/install_pivariety_pkgs.sh" ]; then
  wget -O "$ARDU_DIR/install_pivariety_pkgs.sh" \
    https://github.com/ArduCAM/Arducam-Pivariety-V4L2-Driver/releases/download/install_script/install_pivariety_pkgs.sh
  chmod +x "$ARDU_DIR/install_pivariety_pkgs.sh"
fi
(cd "$ARDU_DIR" && ./install_pivariety_pkgs.sh -p libcamera_dev && ./install_pivariety_pkgs.sh -p libcamera_apps)

step "3/7 config.txt: camera overlay, UARTs for the Pixhawk and the MTF-01, I2C"
add_line() { grep -qxF "$1" "$CONFIG" || echo "$1" | sudo tee -a "$CONFIG" >/dev/null; }
sudo cp -n "$CONFIG" "$CONFIG.pushpak.bak"
sudo sed -i 's/^camera_auto_detect=1/camera_auto_detect=0/' "$CONFIG"
grep -q '^\[all\]' "$CONFIG" || echo '[all]' | sudo tee -a "$CONFIG" >/dev/null
add_line "camera_auto_detect=0"
add_line "dtoverlay=arducam-pivariety"       # HAT ribbon on the Pi 5 CAM1 port (use ,cam0 for CAM0)
add_line "dtparam=uart0=on"                  # /dev/ttyAMA0 on GPIO14 (TX) / GPIO15 (RX): Pixhawk TELEM2
add_line "dtoverlay=uart2-pi5"               # /dev/ttyAMA2 on GPIO4 (TX) / GPIO5 (RX): MTF-01
add_line "dtparam=i2c_arm=on"
# Serial console off, serial hardware on (so ttyAMA0 is free for MAVLink)
sudo raspi-config nonint do_serial_cons 1 || true
sudo raspi-config nonint do_serial_hw 0 || true
sudo usermod -aG dialout,video,i2c "$USER"

step "4/7 repo"
if [ -d "$REPO_DIR/.git" ]; then git -C "$REPO_DIR" pull --ff-only; else git clone "$REPO_URL" "$REPO_DIR"; fi

step "5/7 Python venv (system site packages: picamera2 + opencv from apt)"
python3 -m venv --system-site-packages "$REPO_DIR/.venv"
"$REPO_DIR/.venv/bin/pip" install --upgrade pip
"$REPO_DIR/.venv/bin/pip" install pymavlink pytest

step "6/7 systemd service"
sed -e "s#@USER@#$USER#g" -e "s#@REPO@#$REPO_DIR#g" "$REPO_DIR/pi/pushpak.service" \
  | sudo tee /etc/systemd/system/pushpak.service >/dev/null
sudo systemctl daemon-reload
echo "Service installed but NOT enabled. Enable on the flight day with:"
echo "  sudo systemctl enable --now pushpak.service"

step "7/7 checks to run after the reboot"
cat <<'MSG'
  rpicam-hello --list-cameras          # expect one Arducam Pivariety OV9281 entry (stereo, side by side)
  rpicam-still -t 5000 -n -o test.jpg  # both views in one frame
  ls -l /dev/ttyAMA0 /dev/ttyAMA2      # UARTs for the Pixhawk (TELEM2) and the MTF-01
  cd ~/pushpak-vimaan-terrain-clearance && .venv/bin/python -m pytest
Reboot now:  sudo reboot
MSG
