#!/bin/bash
# Run once:  sudo bash ~/adam_studio/install_usb_fix.sh
# Lets ADAM Studio switch the USB power off and on by itself. Undo with:
#   sudo rm /usr/local/sbin/adam-usb-power /etc/sudoers.d/adam-usb-power
set -e
[ "$(id -u)" = 0 ] && [ -n "$SUDO_USER" ] && [ "$SUDO_USER" != root ] || { echo "Run it as: sudo bash $0"; exit 1; }
here=$(dirname "$(readlink -f "$0")")
command -v uhubctl >/dev/null || { apt-get update; apt-get install -y uhubctl; }
install -o root -g root -m 755 "$here/adam-usb-power" /usr/local/sbin/adam-usb-power
rule=$(mktemp)
echo "$SUDO_USER ALL=(root) NOPASSWD: /usr/local/sbin/adam-usb-power" > "$rule"
visudo -cf "$rule" >/dev/null
install -o root -g root -m 440 "$rule" /etc/sudoers.d/adam-usb-power
rm -f "$rule"
echo "Installed. $SUDO_USER may now run this one command without a password: /usr/local/sbin/adam-usb-power"
