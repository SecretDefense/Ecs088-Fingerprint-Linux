#!/bin/bash
# Retire le pilote ECS088 et revient à la libfprint de la distribution.
set -uo pipefail
[ "$(id -u)" -eq 0 ] || exec sudo bash "$0" "$@"

PREFIX=/usr/local
SHARE=$PREFIX/share/ecs088

echo ">> Arrêt des services"
systemctl disable --now mafp8800-spidev.service 2>/dev/null
rm -f /etc/systemd/system/mafp8800-spidev.service
systemctl daemon-reload

echo ">> Suppression de la libfprint installée dans $PREFIX"
if [ -f "$SHARE/installed-files.txt" ]; then
  while read -r f; do
    case "$f" in $PREFIX/*) rm -f "$f" ;; esac
  done < "$SHARE/installed-files.txt"
fi
rm -rf "$PREFIX/lib/ecs088" "$SHARE"
rm -f /etc/ld.so.conf.d/00-ecs088-libfprint.conf /etc/modprobe.d/spidev-ecs088.conf
ldconfig

echo ">> Les fichiers suivants sont gardés (supprime-les si tu veux) :"
echo "   /etc/ecs088.conf"
echo "   /var/lib/fprint/mafp88_calibration, /var/lib/fprint/mafp88_learn/"
echo "   les empreintes enregistrées : fprintd-delete \$USER"
systemctl restart fprintd.service 2>/dev/null || true
echo ">> Terminé. Pense à retirer l'empreinte de la config PAM si tu l'avais activée."
