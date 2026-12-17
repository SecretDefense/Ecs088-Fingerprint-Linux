#!/bin/bash
# Diagnostic du capteur ECS088 : à joindre à toute demande d'aide.
[ "$(id -u)" -eq 0 ] || exec sudo bash "$0" "$@"
s() { printf '\n== %s\n' "$*"; }

s "Système";          . /etc/os-release; echo "$PRETTY_NAME, noyau $(uname -r)"
s "Modèle";           cat /sys/class/dmi/id/sys_vendor /sys/class/dmi/id/product_name 2>/dev/null
s "Capteur ACPI";     ls /sys/bus/acpi/devices/ | grep MAFP || echo "absent"
s "Périphérique SPI"; ls -l /sys/bus/spi/devices/ 2>/dev/null | grep -i mafp || echo "absent"
s "Pilote rattaché";  readlink /sys/bus/spi/devices/spi-MAFP8800:00/driver 2>/dev/null || echo "aucun"
s "spidev";           echo "bufsiz=$(cat /sys/module/spidev/parameters/bufsiz 2>/dev/null || echo 'non chargé')"; ls -l /dev/spidev* 2>/dev/null
s "libfprint utilisée"; ldconfig -p | grep libfprint-2
s "Service spidev";   systemctl --no-pager status mafp8800-spidev.service 2>&1 | head -12
s "fprintd (pilote)"; journalctl -b -u fprintd --no-pager 2>/dev/null | grep -iE 'mafp|ecs088|match|config|chip' | tail -25
s "Réglages";         cat /etc/ecs088.conf 2>/dev/null
