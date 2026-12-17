#!/bin/sh
# Rattache le capteur MAFP8800 (ACPI, bus SPI) au pilote spidev,
# avec une taille de tampon suffisante pour les images de l'ECS088 (13 Ko).
d=spi-MAFP8800:00
p=/sys/bus/spi/devices/$d
[ -e "$p" ] || { echo "$p absent : pas de capteur MAFP8800 sur ce PC"; exit 0; }

modprobe spidev 2>/dev/null
bs=$(cat /sys/module/spidev/parameters/bufsiz 2>/dev/null || echo 0)
if [ "$bs" -lt 16384 ]; then
  echo "spidev chargé avec bufsiz=$bs, rechargement avec bufsiz=65536"
  [ -e "$p/driver" ] && echo "$d" > "$p/driver/unbind"
  if modprobe -r spidev 2>/dev/null; then
    modprobe spidev bufsiz=65536 || exit 1
  else
    echo "ERREUR : spidev est intégré au noyau, ajoute spidev.bufsiz=65536"
    echo "         à la ligne de commande du noyau (GRUB) puis redémarre."
    exit 1
  fi
fi

if [ -e "$p/driver" ]; then
  [ "$(basename "$(readlink "$p/driver")")" = spidev ] && { ls -l /dev/spidev*; exit 0; }
  echo "$d" > "$p/driver/unbind" || exit 1
fi
echo spidev > "$p/driver_override" || exit 1
echo "$d" > /sys/bus/spi/drivers/spidev/bind || exit 1
ls -l /dev/spidev*
