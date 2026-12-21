#!/bin/bash
# Install roz-network (a known network, else Roz's own access point) and roz-wifi on the Pi.
# Run at home, where the Pi has internet for the packages:
#   cd ~/roz-py/network && sudo ./install.sh
# It asks for the access point's password the first time (kept in /etc/roz/ap.conf, not in git).
# Then test with: sudo roz-wifi ap on && sudo roz-wifi reboot   (and roz-wifi ap off after)

set -eu
cd "$(dirname "$0")"
[ "$(id -u)" = 0 ] || { echo "Run it with sudo"; exit 1; }

apt-get install -y hostapd dnsmasq
# Started by roz-network only, on the access point: not as services on every interface.
systemctl disable --now dnsmasq || true
systemctl disable --now hostapd || true

install -m 755 roz-network /usr/local/sbin/roz-network
install -m 755 roz-wifi /usr/local/bin/roz-wifi
install -m 644 roz-network.service /etc/systemd/system/roz-network.service

mkdir -p /etc/roz
if [ ! -e /etc/roz/ap.conf ]; then
    while true; do
        read -r -s -p "Password for Roz's access point (8-63 characters): " pass; echo
        [ ${#pass} -ge 8 ] && [ ${#pass} -le 63 ] && break
        echo "That has ${#pass} characters."
    done
    umask 077
    printf 'SSID=Roz\nPASSPHRASE=%q\nCHANNEL=6\nWAIT_S=45\n' "$pass" > /etc/roz/ap.conf
    umask 022
fi
chmod 600 /etc/roz/ap.conf

systemctl daemon-reload
systemctl enable roz-network
echo
echo "Installed. On the next boot with no known network, Roz is the access point \"Roz\":"
echo "  http://192.168.4.1:8080 (web URC), ssh pi@192.168.4.1, power board heartbeat green or cyan."
command -v tailscale >/dev/null || echo "Not installed yet: Tailscale (curl -fsSL https://tailscale.com/install.sh | sh; sudo tailscale up)"
