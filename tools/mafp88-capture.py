#!/usr/bin/env python3
"""
Première capture d'empreinte sous Linux pour le Microarray ECS088 (chipid 0x58)
de l'Unowhy Y13 - protocole retrouvé par désassemblage du pilote Windows
MicroarrayFingerprintSPIDevice.dll 18.53.16.862 :

  - SPI mode 0, 4 MHz, chip-select INVERSE (SPI_CS_HIGH) sur ce contrôleur
  - registre : full-duplex [reg, val, FF, FF], réponse = octet 2
  - reset      : 8C 00, puis lire reg 00 jusqu'à 0x41/0x45 (20 x 1 ms)
  - capture    : reset ; 10=F0 ; 14=p[0] ; table 78+p[3..90] ; 20=10 ; 28=3F ;
                 18=p[2] ; 30=00 ; 38=01 ; 34=59 ; 50=00
  - image      : full-duplex de 13312 octets [74, 00...], 89 lignes de 141 octets
                 à partir de l'octet 149, 44 groupes de 3 octets -> 2 pixels 12 bits
                 (a<<4 | c>>4, b<<4 | c&0xF) -> 89 x 88 pixels
  p = étalonnage du pilote Windows (valeur de registre "properties_88").

Etalonnage (refait sous Linux, même algorithme que MafpSensor88::forceCalibrate) :
  1. calc_cali_data   : table de 88 octets, recherche binaire par colonne sur
                        une ligne lue (70 ...), colonne i <- valeur lue en 87-i ;
  2. calc_ref_ctrl    : reg 0x14, recherche binaire jusqu'à saturation de l'image
                        (pixel > 1023 ou plus de 88 pixels < 100) ;
  3. calc_ref_ctrl_tp : reg 0x18, recherche binaire pour que la moyenne d'une
                        ligne égale la moyenne de l'image de fond.

usage : sudo python3 mafp88-capture.py            (étalonne puis capture)
        sudo python3 mafp88-capture.py mafp88.reg (utilise l'étalonnage Windows)
"""
import os, sys, re, fcntl, struct, ctypes, time, glob, subprocess

OUT = os.path.join(os.path.expanduser("~" + os.environ.get("SUDO_USER", "")), "mafp-debug")
os.makedirs(OUT, exist_ok=True)
ROWS, COLS, STRIDE, OFS, RAWLEN = 89, 88, 141, 149, 13312
SPI_CS_HIGH = 0x04

# --- 0. spidev doit accepter des transferts de 13 Ko -------------------------
def spidev_path():
    return (glob.glob("/sys/bus/spi/devices/spi-MAFP8800:00/spidev/spidev*") or [""])[0].split("/")[-1]
bs = int(open("/sys/module/spidev/parameters/bufsiz").read()) if os.path.exists("/sys/module/spidev/parameters/bufsiz") else 0
if bs < RAWLEN:
    print("spidev bufsiz=%d < %d : rechargement de spidev avec bufsiz=65536" % (bs, RAWLEN))
    subprocess.run("systemctl stop fprintd; echo spi-MAFP8800:00 > /sys/bus/spi/drivers/spidev/unbind; "
                   "rmmod spidev; modprobe spidev bufsiz=65536; "
                   "echo spidev > /sys/bus/spi/devices/spi-MAFP8800:00/driver_override; "
                   "echo spi-MAFP8800:00 > /sys/bus/spi/drivers/spidev/bind", shell=True)
    time.sleep(0.5)
DEV = "/dev/" + spidev_path()
print("périphérique :", DEV)

# --- 1. étalonnage Windows ---------------------------------------------------
def load_reg(path):
    raw = open(path, "rb").read()
    txt = raw.decode("utf-16") if raw[:2] in (b"\xff\xfe", b"\xfe\xff") else raw.decode("latin-1")
    txt = txt.replace("\\\r\n", "").replace("\\\n", "")
    m = re.search(r'"properties_88"=hex:([0-9a-fA-F,\s]+)', txt)
    if not m:
        sys.exit("ECHEC: valeur properties_88 absente de " + path)
    return bytes(int(x, 16) for x in re.findall(r"[0-9a-fA-F]{2}", m.group(1)))

prop = load_reg(sys.argv[1]) if len(sys.argv) > 1 else None
if prop:
    print("étalonnage Windows : %d octets, reg14=0x%02x detect=0x%02x reg18=0x%02x magic=0x%x"
          % (len(prop), prop[0], prop[1], prop[2], struct.unpack_from("<I", prop, 0x7acc)[0] if len(prop) >= 0x7ad0 else -1))
    p14, p18, table = prop[0], prop[2], prop[3:3 + 88]
    bg = [struct.unpack_from("<%di" % COLS, prop, 0x68 + r * COLS * 4) for r in range(ROWS)] if len(prop) >= 0x68 + ROWS * COLS * 4 else None
else:
    p14 = p18 = table = bg = None   # étalonnage Linux plus bas

# --- 2. SPI ------------------------------------------------------------------
ioc_w = lambda nr, size: 0x40000000 | (size << 16) | (ord('k') << 8) | nr
fd = os.open(DEV, os.O_RDWR)
fcntl.ioctl(fd, ioc_w(1, 1), struct.pack('B', SPI_CS_HIGH))
fcntl.ioctl(fd, ioc_w(3, 1), struct.pack('B', 8))
fcntl.ioctl(fd, ioc_w(4, 4), struct.pack('I', 4000000))

def fdx(tx):
    n = len(tx); t = ctypes.create_string_buffer(bytes(tx), n); r = ctypes.create_string_buffer(n)
    m = struct.pack('QQIIHBBBBBB', ctypes.addressof(t), ctypes.addressof(r), n, 4000000, 0, 8, 0, 0, 0, 0, 0)
    fcntl.ioctl(fd, ioc_w(0, len(m)), m)
    return r.raw

reg = lambda r, v: fdx([r, v, 0xFF, 0xFF])[2]

def reset():
    reg(0x8C, 0x00)
    for _ in range(20):
        time.sleep(0.001)
        s = reg(0x00, 0x00)
        if s in (0x41, 0x45):
            return s
    raise RuntimeError("reset : pas de réponse (status 0x%02x)" % s)

def capture():
    reset()
    reg(0x10, 0xF0); reg(0x14, p14)
    fdx([0x78] + list(table) + [0xFF])
    reg(0x20, 0x10); reg(0x28, 0x3F); reg(0x18, p18)
    reg(0x30, 0x00); reg(0x38, 0x01); reg(0x34, 0x59); reg(0x50, 0x00)
    return read_image()

def save_pgm16(name, img):
    with open(os.path.join(OUT, name), "wb") as f:
        f.write(b"P5\n%d %d\n4095\n" % (COLS, ROWS))
        f.write(b"".join(struct.pack(">H", max(0, min(4095, v))) for row in img for v in row))

def save_png(name, img, scale=4):
    import zlib
    flat = [v for row in img for v in row]; lo, hi = min(flat), max(flat)
    raw = b""
    for row in img:
        line = b"".join(bytes([int(255 * (v - lo) / ((hi - lo) or 1))]) * scale for v in row)
        raw += (b"\0" + line) * scale
    def ch(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    open(os.path.join(OUT, name), "wb").write(b"\x89PNG\r\n\x1a\n" +
        ch(b"IHDR", struct.pack(">IIBBBBB", COLS * scale, len(img) * scale, 8, 0, 0, 0, 0)) +
        ch(b"IDAT", zlib.compress(raw)) + ch(b"IEND", b""))

def save_diff(name, img, ref):
    d = [[ref[r][c] - img[r][c] for c in range(COLS)] for r in range(ROWS)]
    flat = [v for row in d for v in row]; lo, hi = min(flat), max(flat)
    sc = 255.0 / (hi - lo) if hi > lo else 0
    with open(os.path.join(OUT, name), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (COLS, ROWS))
        f.write(bytes(int((v - lo) * sc) for v in flat))
    return sum(abs(v) for v in flat) / len(flat)

def read_line():
    rx = fdx([0x70] + [0] * 139)
    row = []
    for g in range(44):
        a, b, c = rx[8 + 3 * g], rx[9 + 3 * g], rx[10 + 3 * g]
        row += [(a << 4) | (c >> 4), (b << 4) | (c & 0xF)]
    return row

def read_image():
    rx = fdx([0x74] + [0] * (RAWLEN - 1))
    img = []
    for r in range(ROWS):
        row, o = [], OFS + r * STRIDE
        for g in range(44):
            a, b, c = rx[o + 3 * g], rx[o + 3 * g + 1], rx[o + 3 * g + 2]
            row += [(a << 4) | (c >> 4), (b << 4) | (c & 0xF)]
        img.append(row)
    return img

def write_table(t):
    fdx([0x78] + list(t) + [0xFF])

def saturated(img):          # MafpSensor88 0x1800065d0
    low = 0
    for r in range(1, ROWS):
        for v in img[r]:
            if v < 100: low += 1
            elif v > 0x3FF: return True
    return low > 88

def calibrate():
    print("étalonnage (environ 10 s, ne touche pas le capteur)...")
    # 1. table par colonne
    hi, lo, cur = [0xFF] * 88, [0] * 88, [0x7F] * 88
    reset(); reg(0x10, 0xF0); reg(0x20, 0x14); reg(0x28, 0x3F)
    changed = True
    while changed:
        write_table(cur); reg(0x50, 0x2C)
        read_line(); line = read_line()
        for i in range(87, -1, -1):
            if line[87 - i] == 0: lo[i] = cur[i]
            else: hi[i] = cur[i]
        changed = False
        for i in range(88):
            if hi[i] - lo[i] > 1:
                cur[i] = (hi[i] + lo[i]) // 2; changed = True
    tab = bytes(hi)
    print("  table colonnes :", tab.hex())
    # 2. registre 0x14
    reset(); reg(0x28, 0x3F); write_table(tab)
    reg(0x14, 0); reg(0x30, 0); reg(0x38, 1); reg(0x34, 0x59); reg(0x50, 0)
    if saturated(read_image()):
        raise RuntimeError("étalonnage : image saturée dès reg14=0")
    h, l, c, best = 0xFF, 0, 0x7F, 0
    while h - l > 1:
        reg(0x14, c); reg(0x50, 0)
        if saturated(read_image()): h = c; best = c
        else: l = c
        c = (h + l) // 2
    r14 = best
    print("  reg14 = 0x%02x" % r14)
    # 3. registre 0x18
    reset(); reg(0x10, 0xF0); reg(0x14, r14); reg(0x20, 0x10); reg(0x28, 0x3F)
    write_table(tab); reg(0x30, 0); reg(0x38, 1); reg(0x34, 0x59); reg(0x50, 1)
    im = read_image()
    M = sum(v for row in im[:88] for v in row) // (88 * 88)
    h, l, c = 0xFF, 0, 0x7F
    while h - l > 1:
        reg(0x18, c); reg(0x50, 0)
        read_line(); m = sum(read_line()) // 88
        if m > M: l = c
        elif m < M: h = c
        else: break
        c = (h + l) // 2
    r18 = h if h - l == 1 else c
    print("  reg18 = 0x%02x (moyenne de fond %d)" % (r18, M))
    open(os.path.join(OUT, "mafp88-calib.bin"), "wb").write(bytes([r14, 0, r18]) + tab)
    return r14, r18, tab

# --- 3. test ----------------------------------------------------------------
s = reset(); cid = reg(0x04, 0x00)
print("reset -> status 0x%02x, chipid 0x%02x %s" % (s, cid, "(ECS088, OK)" if cid == 0x58 else "(inattendu)"))
if p14 is None:
    p14, p18, table = calibrate()
empty = capture()
flat = [v for row in empty for v in row]
print("image SANS doigt : min %d, max %d, moyenne %d" % (min(flat), max(flat), sum(flat) // len(flat)))
save_pgm16("mafp88-vide.pgm", empty); save_png("mafp88-vide.png", empty)

input("\n>>> Pose ton doigt sur le capteur, puis appuie sur Entrée (garde-le posé 2 s)...")
best, best_e = None, -1
for i in range(6):
    img = capture()
    e = save_diff("mafp88-doigt-%d.pgm" % i, img, empty)
    print("  capture %d : écart moyen avec l'image vide = %.1f" % (i, e))
    if e > best_e: best, best_e = img, e
    time.sleep(0.25)
save_pgm16("mafp88-doigt-brut.pgm", best)
save_diff("mafp88-doigt.pgm", best, empty)
save_png("mafp88-doigt.png", [[empty[r][c] - best[r][c] for c in range(COLS)] for r in range(ROWS)])
if bg: save_diff("mafp88-doigt-fondwin.pgm", best, bg)
os.close(fd)
subprocess.run(["chown", "-R", os.environ.get("SUDO_USER", "root") + ":", OUT])
print("\nImages enregistrées dans", OUT, ": mafp88-vide.png, mafp88-doigt.png (+ .pgm)")
