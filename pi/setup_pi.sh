#!/usr/bin/env bash
# A7: one-time setup of the Raspberry Pi 4 Model B (Raspberry Pi OS Bookworm 64-bit) for Pushpak Vimaan,
# ArUco setup (Debug/Indoor_Autonomy_ArUco.md):
#   - ONE Arducam B0224 OV9281 (110 deg (H) M12 lens) on the Pi 4 CSI port (15-pin ribbon cable),
#     kernel driver: dtoverlay=ov9281,arducam (Arducam's OV9281 page)
#   - UART0 (GPIO14/15, pins 8/10) to the Pixhawk TELEM2 (ArduCopter SERIAL2) at 921600 baud; Bluetooth moved off
#   - UART3 (GPIO4/5, pins 7/29): spare serial port (TF-Luna log on the no-mocap branch)
#   - repo + Python venv + systemd service (pushpak.service)
# Run as the normal user (sudo is used inside):  bash pi/setup_pi.sh
# (The stereo setup on a Pi 5 used dtoverlay=arducam-pivariety + the Pivariety packages: see git history.)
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

step "2/7 camera apps (the OV9281 driver is in the Raspberry Pi kernel)"
sudo apt-get install -y rpicam-apps || sudo apt-get install -y libcamera-apps

step "3/7 config.txt: camera overlay, UART0 for the Pixhawk, UART3 spare, I2C"
add_line() { grep -qxF "$1" "$CONFIG" || echo "$1" | sudo tee -a "$CONFIG" >/dev/null; }
sudo cp -n "$CONFIG" "$CONFIG.pushpak.bak"
sudo sed -i 's/^camera_auto_detect=1/camera_auto_detect=0/' "$CONFIG"
grep -q '^\[all\]' "$CONFIG" || echo '[all]' | sudo tee -a "$CONFIG" >/dev/null
add_line "camera_auto_detect=0"
add_line "dtoverlay=ov9281,arducam"          # one OV9281 on the Pi 4 camera port
add_line "enable_uart=1"
add_line "dtoverlay=disable-bt"              # the good UART (PL011, /dev/ttyAMA0 = /dev/serial0) on pins 8/10: Pixhawk
add_line "dtoverlay=uart3"                   # GPIO4 (TX) / GPIO5 (RX), pins 7/29: /dev/ttyAMA3 (some images: ttyAMA1)
add_line "dtparam=i2c_arm=on"
sudo systemctl disable hciuart || true
# Serial console off, serial hardware on (so ttyAMA0 is free for MAVLink)
sudo raspi-config nonint do_serial_cons 1 || true
sudo raspi-config nonint do_serial_hw 0 || true
sudo usermod -aG dialout,video,i2c "$USER"

step "4/7 repo"
# The repo is private: copying it from a laptop (rsync) is fine, a failed pull/clone then keeps the copied code.
if [ -d "$REPO_DIR/.git" ]; then git -C "$REPO_DIR" pull --ff-only || echo "git pull failed: using the code already in $REPO_DIR"
elif [ -d "$REPO_DIR/pi" ]; then echo "code already copied to $REPO_DIR (no .git): skipping clone"
else git clone "$REPO_URL" "$REPO_DIR"; fi

step "5/7 Python venv (system site packages: picamera2 + opencv from apt)"
python3 -m venv --system-site-packages "$REPO_DIR/.venv"
"$REPO_DIR/.venv/bin/pip" install --upgrade pip
"$REPO_DIR/.venv/bin/pip" install pymavlink pyserial pytest

step "6/7 systemd service"
sed -e "s#@USER@#$USER#g" -e "s#@REPO@#$REPO_DIR#g" "$REPO_DIR/pi/pushpak.service" \
  | sudo tee /etc/systemd/system/pushpak.service >/dev/null
sudo systemctl daemon-reload
echo "Service installed but NOT enabled. Enable on the flight day with:"
echo "  sudo systemctl enable --now pushpak.service"

step "7/7 checks to run after the reboot"
cat <<'MSG'
  rpicam-still --list-cameras          # expect one ov9281 entry (1280x800)
  rpicam-still -t 5000 -n -o test.jpg  # focus the M12 lens at ~30 cm, then lock it
  ls -l /dev/serial0 /dev/ttyAMA*      # serial0 -> ttyAMA0 = Pixhawk; ttyAMA3 (or 1) = UART3
  cd ~/pushpak-vimaan-terrain-clearance && .venv/bin/python -m pytest
Reboot now:  sudo reboot
MSG
