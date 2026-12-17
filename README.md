# Lecteur d'empreintes Microarray ECS088 (MAFP8800) sous Linux

Pilote libfprint pour le capteur d'empreintes **Microarray ECS088** (ACPI `MAFP8800`,
chip id `0x58`, surface 88×88 px, bus SPI). On le trouve notamment sur l'**Unowhy Y13 Gen 2**, le PC distribué par la Région
Île-de-France aux lycéens en 2024-2025.
Une fois installé, le capteur fonctionne avec `fprintd` : écran de verrouillage,
connexion et `sudo`.

Le pilote vient d'un travail de rétro-ingénierie du pilote Windows
(`MicroarrayFingerprintSPIDevice.dll` 18.53.16.862). Il n'est ni officiel ni
soutenu par Microarray ou Unowhy.

*English summary at the end.*

## Ce PC est-il concerné ?

```
ls /sys/bus/acpi/devices/ | grep MAFP
```
Si `MAFP8800:00` s'affiche, le PC a un capteur Microarray. Deux puces partagent cet
identifiant ACPI :

| Puce | Chip id | Exemples | Pilote |
|---|---|---|---|
| ECS088, 88×88 | 0x58 | Unowhy Y13 | **ce dépôt** |
| FP36, 36×160 | 0x24 | GPD MicroPC 2 | merge request libfprint !580 |

Avec une FP36, le pilote le signale au démarrage de fprintd (« FP36 chip »).

## Installation (toutes distributions)

```
git clone https://github.com/SecretDefense/Ecs088-Fingerprint-Linux.git
cd Ecs088-Fingerprint-Linux
sudo bash install.sh
```
Sans git : bouton **Code → Download ZIP** sur GitHub, décompresse, puis
`sudo bash install.sh` dans le dossier.
Le script reconnaît Debian, Ubuntu et dérivées (Mint, Pop!_OS…), Fedora, Arch et
dérivées, ainsi qu'openSUSE. Il :
1. installe les outils de compilation et `fprintd` ;
2. télécharge libfprint (branche de la merge request !580) et y place ce pilote ;
3. compile, puis installe dans `/usr/local`. Le paquet libfprint de la distribution
   n'est pas modifié : il est seulement masqué, donc les mises à jour ne cassent rien ;
4. installe le service `mafp8800-spidev`, qui rattache le capteur au pilote noyau
   `spidev` à chaque démarrage.

Il faut une connexion internet et compter quelques minutes de compilation.

**Arch Linux** : tu peux aussi construire un vrai paquet avec le dossier `arch/` :
`cd arch && makepkg -si`.

## Enregistrer un doigt

```
fprintd-enroll
fprintd-verify
```
Il faut 15 appuis. Le capteur ne voit qu'environ 4 mm du doigt : **décale un peu le
doigt à chaque appui** (plus haut, plus bas, de biais). Plus tu couvres de surface,
moins tu auras de refus ensuite. Le pilote ajoute aussi tout seul au gabarit les
captures bien reconnues, ce qui le fait progresser avec l'usage.

## Activer l'empreinte (sudo, connexion)

- **Ubuntu / Debian** : `sudo pam-auth-update`, puis coche *Fingerprint authentication*.
- **Fedora** : `sudo authselect enable-feature with-fingerprint`.
- **Arch et autres** : ouvre `/etc/pam.d/sudo` (`sudo nano /etc/pam.d/sudo`) et ajoute,
  juste sous la première ligne :
  ```
  auth sufficient pam_fprintd.so timeout=10
  ```
  sudo demande alors le doigt, puis le mot de passe si l'empreinte échoue ou si tu
  ne fais rien pendant 10 s. Attends `[sudo] password` avant de taper le mot de
  passe : ce qui est tapé pendant l'attente du doigt est perdu.
- **KDE Plasma 6 et GNOME** : l'écran de verrouillage propose l'empreinte dès qu'un
  doigt est enregistré.

Garde toujours le mot de passe comme solution de secours.

## Réglages

Fichier `/etc/ecs088.conf`, pris en compte au prochain `fprintd-verify` :

| Clé | Défaut | Rôle |
|---|---|---|
| `threshold` | 0.80 | score exigé (0.60–0.97). Plus bas = plus tolérant, mais moins sûr |
| `verify_tries` | 2 | captures essayées avant de répondre « non » |
| `learn` | true | ajoute au gabarit les captures reconnues avec une bonne marge |
| `learn_max` | 10 | nombre de captures apprises gardées par doigt (0–30) |

Le score de chaque essai est écrit dans le journal : `journalctl -u fprintd | grep match`.

## Fiabilité : ce qui a été mesuré

Les mesures viennent d'un seul utilisateur : 33 poses de 4 doigts différents,
gabarit construit avec les autres poses du même doigt.
- **Index** : reconnu 10 fois sur 11, en une seule capture (scores 0,86–0,96).
- **Autres doigts présentés à la place** : 0 accepté sur 102 essais, meilleur score
  0,75 pour un seuil à 0,80.
- Le pouce et l'annulaire sont nettement moins bien reconnus. L'index ou le majeur
  conviennent mieux.

Ce n'est **pas** une certification : 102 essais ne suffisent pas à prouver un taux de
fausse acceptation de 1/50 000 comme Windows Hello. Ça convient pour un écran de
verrouillage. Pour `sudo`, c'est à chacun de juger.

## En cas de problème

```
sudo bash check.sh
```
Ce script affiche l'état du capteur, de spidev, de la libfprint utilisée et les
dernières lignes du pilote. Joins sa sortie à toute demande d'aide.

- **« spidev est intégré au noyau »** : ajoute `spidev.bufsiz=65536` à la ligne de
  commande du noyau, puis redémarre.
- **Capteur mal étalonné** (images rayées, refus systématiques) : lance
  `sudo rm /var/lib/fprint/mafp88_calibration` puis `sudo systemctl restart fprintd`,
  sans doigt sur le capteur.
- **« enrolled with an older driver version »** : refais `fprintd-delete $USER`
  puis `fprintd-enroll`.
- **Fedora / SELinux** : si fprintd n'arrive pas à ouvrir `/dev/spidev*`, regarde
  `sudo ausearch -m avc -ts recent`.
- `tools/mafp88-capture.py` capture une image brute du capteur, sans passer par
  fprintd (`sudo systemctl stop fprintd` avant).

## Désinstallation

```
fprintd-delete $USER
sudo bash uninstall.sh
```

## Contenu

```
install.sh / uninstall.sh / check.sh
src/mafp8800.c          le pilote libfprint (LGPL-2.1+)
system/                 service spidev, option du module, réglages par défaut
arch/                   PKGBUILD pour Arch Linux
tools/mafp88-capture.py capture brute pour le diagnostic
docs/PROTOCOL.md        protocole SPI de l'ECS088 et algorithme de comparaison
```

## Licence

Le pilote (`src/mafp8800.c`) est sous **LGPL-2.1-or-later**, comme libfprint. Il
reprend la structure du pilote FP36 de la merge request !580. Les scripts sont
fournis sans garantie, sous la même licence.

---

## English summary

libfprint driver for the **Microarray ECS088** fingerprint sensor (ACPI `MAFP8800`,
chip id 0x58, 88×88 px, SPI), found in the Unowhy Y13 Gen 2 (Île-de-France region high-school laptop, 2024-2025).
`sudo bash install.sh` works on Debian/Ubuntu, Fedora, Arch and openSUSE. It builds
libfprint (MR !580 branch) with this driver, installs it in `/usr/local` so the
distro package stays untouched, and sets up a service that binds the sensor to
`spidev` (it needs `bufsiz=65536`). Then run `fprintd-enroll`, moving the finger a
little between the 15 touches.

Key findings: the board inverts SPI chip select (`SPI_CS_HIGH`), and calibration
follows the vendor's `forceCalibrate`. Matching uses band-limited phase correlation
over rotations (±45°) followed by ridge NCC on the overlap, and the template is
updated after confident matches. Measured on a single user: 10/11 genuine accepts on
one capture, 0/102 impostor accepts at threshold 0.80. See `docs/PROTOCOL.md`.
