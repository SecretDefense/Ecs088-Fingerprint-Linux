#!/bin/bash
# Installe le pilote d'empreintes Microarray ECS088 (ACPI MAFP8800, chip id 0x58)
# pour l'Unowhy Y13 et les PC qui ont le même capteur.
#
# Ce que fait le script :
#   1. installe les outils de compilation et fprintd avec le gestionnaire de
#      paquets de la distribution (apt, dnf, pacman ou zypper) ;
#   2. télécharge libfprint (branche de la merge request !580, qui apporte le
#      support SPI du MAFP8800) et y place le pilote ECS088 de ce dossier ;
#   3. compile et installe cette libfprint dans /usr/local (la libfprint de la
#      distribution n'est pas touchée, elle est simplement masquée) ;
#   4. installe le service qui rattache le capteur à spidev, puis redémarre
#      fprintd.
# Désinstallation : sudo bash uninstall.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PREFIX=/usr/local
LIBDIR=$PREFIX/lib
SHARE=$PREFIX/share/ecs088
LIBFPRINT_GIT=${LIBFPRINT_GIT:-https://gitlab.freedesktop.org/libfprint/libfprint.git}
LIBFPRINT_REF=${LIBFPRINT_REF:-merge-requests/580/head}
BUILD=${BUILD_DIR:-/var/tmp/ecs088-build}

say()  { printf '\n\033[1;34m>> %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m!! %s\033[0m\n' "$*"; }
die()  { printf '\033[1;31mERREUR : %s\033[0m\n' "$*"; exit 1; }

[ "$(id -u)" -eq 0 ] || exec sudo bash "$0" "$@"

FORCE=0
[ "${1:-}" = "--force" ] && FORCE=1

# ---------------------------------------------------------------- matériel
say "Recherche du capteur MAFP8800"
if ls /sys/bus/acpi/devices/ 2>/dev/null | grep -q '^MAFP8800'; then
  echo "capteur MAFP8800 trouvé"
else
  warn "aucun périphérique ACPI MAFP8800 sur ce PC."
  [ $FORCE -eq 1 ] || die "ce pilote ne servirait à rien ici (relance avec --force pour passer outre)"
fi

# ---------------------------------------------------------------- paquets
. /etc/os-release
ids=" ${ID:-} ${ID_LIKE:-} "
say "Installation des dépendances (${PRETTY_NAME:-distribution inconnue})"
case "$ids" in
  *" arch "*|*" manjaro "*|*" endeavouros "*)
    pacman -S --needed --noconfirm git meson ninja gcc pkgconf glib2 glib2-devel libgusb libgudev \
      nss pixman cairo openssl fprintd ;;
  *" debian "*|*" ubuntu "*)
    apt-get update
    DEBIAN_FRONTEND=noninteractive apt-get install -y git meson ninja-build gcc pkg-config \
      libglib2.0-dev libgusb-dev libgudev-1.0-dev libnss3-dev libpixman-1-dev \
      libcairo2-dev libssl-dev libudev-dev fprintd libpam-fprintd ;;
  *" fedora "*|*" rhel "*|*" centos "*)
    dnf install -y git meson ninja-build gcc pkgconf-pkg-config glib2-devel libgusb-devel \
      libgudev-devel nss-devel pixman-devel cairo-devel openssl-devel systemd-devel \
      fprintd fprintd-pam ;;
  *" opensuse"*|*" suse "*|*" sles "*)
    zypper --non-interactive install git meson ninja gcc pkg-config glib2-devel \
      libgusb-devel libgudev-1_0-devel mozilla-nss-devel libpixman-1-0-devel cairo-devel \
      libopenssl-devel systemd-devel fprintd fprintd-pam ;;
  *)
    warn "distribution non reconnue : installe toi-même git, meson, ninja, gcc, les"
    warn "en-têtes de glib2, libgusb, libgudev, nss, pixman, cairo, openssl, et fprintd."
    read -r -p "Continuer ? [o/N] " r; [ "$r" = o ] || exit 1 ;;
esac

# ---------------------------------------------------------------- sources
say "Téléchargement de libfprint ($LIBFPRINT_REF)"
rm -rf "$BUILD"; mkdir -p "$BUILD"
if [ -n "${LIBFPRINT_SRC:-}" ]; then
  cp -a "$LIBFPRINT_SRC" "$BUILD/libfprint"
else
  git clone --quiet "$LIBFPRINT_GIT" "$BUILD/libfprint"
  git -C "$BUILD/libfprint" fetch --quiet origin "$LIBFPRINT_REF:ecs088-base"
  git -C "$BUILD/libfprint" checkout --quiet -f ecs088-base
fi
[ -f "$BUILD/libfprint/libfprint/drivers/mafp8800.c" ] || \
  die "cette version de libfprint n'a pas le pilote mafp8800 (merge request !580 absente ?)"
cp "$HERE/src/mafp8800.c" "$BUILD/libfprint/libfprint/drivers/mafp8800.c"

# ---------------------------------------------------------------- compilation
say "Compilation (quelques minutes)"
opts=(--prefix=$PREFIX --libdir=lib --buildtype=release)
optfile="$BUILD/libfprint/meson_options.txt"
[ -f "$optfile" ] || optfile="$BUILD/libfprint/meson.options"
has() { grep -q "option('$1'" "$optfile"; }
has doc             && opts+=(-Ddoc=false)
has gtk-examples    && opts+=(-Dgtk-examples=false)
has installed-tests && opts+=(-Dinstalled-tests=false)
has introspection   && opts+=(-Dintrospection=false)
has udev_rules      && opts+=(-Dudev_rules=disabled)
has udev_hwdb       && opts+=(-Dudev_hwdb=disabled)
meson setup "$BUILD/build" "$BUILD/libfprint" "${opts[@]}"
meson compile -C "$BUILD/build"

say "Installation dans $PREFIX"
meson install -C "$BUILD/build"
mkdir -p "$SHARE"
grep -v '^#' "$BUILD/build/meson-logs/install-log.txt" > "$SHARE/installed-files.txt" || true

# la libfprint de /usr/local passe avant celle de la distribution
echo "$LIBDIR" > /etc/ld.so.conf.d/00-ecs088-libfprint.conf
ldconfig
first=$(ldconfig -p | awk '/libfprint-2.so.2 /{print $NF; exit}')
echo "libfprint utilisée : $first"
case "$first" in $LIBDIR/*) ;; *) warn "la libfprint de /usr/local n'est pas prioritaire !";; esac

# ---------------------------------------------------------------- système
say "Installation du service spidev et des réglages"
install -Dm755 "$HERE/system/mafp8800-spidev.sh" "$PREFIX/lib/ecs088/mafp8800-spidev.sh"
sed "s#/usr/lib/ecs088/#$PREFIX/lib/ecs088/#" "$HERE/system/mafp8800-spidev.service" \
  > /etc/systemd/system/mafp8800-spidev.service
install -Dm644 "$HERE/system/spidev-ecs088.conf" /etc/modprobe.d/spidev-ecs088.conf
if [ -f /etc/ecs088.conf ]; then
  install -Dm644 "$HERE/system/ecs088.conf" /etc/ecs088.conf.new
  echo "/etc/ecs088.conf existe déjà, la version par défaut est dans /etc/ecs088.conf.new"
else
  install -Dm644 "$HERE/system/ecs088.conf" /etc/ecs088.conf
fi
command -v restorecon >/dev/null && restorecon -R "$LIBDIR" "$PREFIX/lib/ecs088" 2>/dev/null || true

systemctl daemon-reload
systemctl enable mafp8800-spidev.service
systemctl restart mafp8800-spidev.service || warn "le rattachement à spidev a échoué : voir journalctl -u mafp8800-spidev"
systemctl restart fprintd.service 2>/dev/null || true

# ---------------------------------------------------------------- fin
say "Terminé"
cat <<EOF
Étapes suivantes (en tant qu'utilisateur normal, pas root) :

  1. Enregistrer un doigt (15 appuis, décale un peu le doigt à chaque fois) :
       fprintd-enroll
  2. Tester :
       fprintd-verify

  3. Activer l'empreinte pour la connexion / sudo :
       Ubuntu, Debian : sudo pam-auth-update   (cocher "Fingerprint authentication")
       Fedora         : sudo authselect enable-feature with-fingerprint
       Autres         : voir README.md

En cas de souci : sudo bash check.sh
EOF
