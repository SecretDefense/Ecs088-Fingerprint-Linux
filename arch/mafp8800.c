/*
 * Microarray MAFP8800 / ECS088 (chip id 0x58) driver for libfprint
 *
 * Copyright (C) 2026 Mark Shank            (driver skeleton, from MR !580)
 * Copyright (C) 2026 contributors          (ECS088 protocol, Unowhy Y13)
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

/*
 * The ACPI id MAFP8800 is used by Microarray for two different SPI chips:
 *   - chip id 0x24 "FP36"   : 36x160 strip (GPD MicroPC 2), see MR !580
 *   - chip id 0x58 "ECS088" : 88x88 area sensor (Unowhy Y13 and others)
 * This file implements the ECS088. The protocol was recovered from the
 * vendor Windows driver MicroarrayFingerprintSPIDevice.dll 18.53.16.862:
 *
 *   register access : full duplex [reg, val, FF, FF], answer in byte 2
 *   reset           : 8C 00, then poll reg 00 until 0x41 or 0x45
 *   chip id         : reg 04
 *   column table    : 78 + 88 bytes + FF
 *   capture         : reset, 10=F0, 14=ref, table, 20=10, 28=3F, 18=ref_tp,
 *                     30=00, 38=01, 34=59, 50=00, then a 13312 byte full
 *                     duplex read starting with 74 : 89 lines of 141 bytes
 *                     from offset 149, 44 groups of 3 bytes = 2 x 12 bit px
 *   line read       : 140 byte full duplex starting with 70, data at 8
 *
 * On some boards (Unowhy Y13 / Jasper Lake GSPI1) the chip select polarity
 * seen by the sensor is inverted with respect to what the ACPI tables say,
 * so the driver probes both polarities at open time.
 *
 * Frames are 13 KiB: spidev must be loaded with bufsiz >= 16384
 * (options spidev bufsiz=65536).
 */

#define FP_COMPONENT "mafp8800"

#include "drivers_api.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>

/* Geometry */
#define MAFP_ROWS 88
#define MAFP_COLS 88
#define MAFP_PIXELS (MAFP_ROWS * MAFP_COLS)
#define MAFP_ENHANCED_COLS MAFP_COLS
#define MAFP_ENHANCED_PIXELS MAFP_PIXELS

/* Raw frame layout */
#define MAFP_RAW_LEN 13312
#define MAFP_RAW_LINES 89
#define MAFP_RAW_STRIDE 141
#define MAFP_RAW_OFS 149
#define MAFP_LINE_LEN 140
#define MAFP_LINE_OFS 8

/* SPI */
#define MAFP_SPI_SPEED 4000000
#define MAFP_CHIPID_FP36 0x24
#define MAFP_CHIPID_ECS088 0x58

/* Finger detection, mean absolute difference to the background (12 bit
 * pixels). Measured on an Unowhy Y13: empty sensor ~ 10-30, finger ~ 400. */
#define MAFP_FINGER_ON 120
#define MAFP_FINGER_OFF 60
#define MAFP_STABLE_DIFF 40
#define MAFP_STABLE_TRIES 10
#define MAFP_POLL_MS 50
/* a capture must cover at least this % of the sensor */
#define MAFP_MIN_COVERAGE 75
#define MAFP_COVER_DIFF 100

/* Enrollment: the Windows driver asks for 15 samples on this sensor */
#define MAFP_ENROLL_STAGES 15

/* Templates v4: header (magic, count, 16 byte id) + count ridge images,
 * 88x88 int8 each (see match4.c) */
#define MAFP_TPL4_MAGIC 0x34303845u            /* "E804" */
#define MAFP_TPL4_HDR_SZ 24
#define MAFP_SAMPLE_SZ MAFP_PIXELS
#define MAFP_TPL_BUF_SZ (MAFP_TPL4_HDR_SZ + MAFP_ENROLL_STAGES * MAFP_SAMPLE_SZ)

/* Samples learnt from successful verifications, one file per template */
#define MAFP_LEARN_DIR "/var/lib/fprint/mafp88_learn"
#define MAFP_LEARN_MAGIC 0x314E524Cu           /* "LRN1" */
#define MAFP_LEARN_HDR_SZ 12
#define MAFP_LEARN_SLOTS 30
#define MAFP_LEARN_REDUNDANT 9200              /* do not learn near duplicates */

/* Matching settings, overridable in /etc/ecs088.conf:
 *   [match]
 *   threshold=0.80     score needed to accept (0.60-0.97, lower = more tolerant)
 *   verify_tries=2     captures tried before answering "no match"
 *   learn=true         add well matched captures to the template
 *   learn_max=10       number of learnt captures kept per finger (0-30)
 */
#define MAFP_CONF_PATH "/etc/ecs088.conf"
static int      mafp_threshold = 8000;         /* NCC x 10000 */
static int      mafp_verify_tries = 2;
static gboolean mafp_learn_on = TRUE;
static int      mafp_learn_max = 10;
static int      mafp_learn_margin = 400;       /* learn only above threshold + margin */

static void
mafp_load_conf (void)
{
  g_autoptr(GKeyFile) kf = g_key_file_new ();
  GError *e = NULL;
  int v;
  double d;
  gboolean bo;

  if (g_key_file_load_from_file (kf, MAFP_CONF_PATH, G_KEY_FILE_NONE, NULL))
    {
      d = g_key_file_get_double (kf, "match", "threshold", &e);
      if (!e) mafp_threshold = (int) lround (CLAMP (d, 0.60, 0.97) * 10000);
      g_clear_error (&e);
      v = g_key_file_get_integer (kf, "match", "verify_tries", &e);
      if (!e) mafp_verify_tries = CLAMP (v, 1, 10);
      g_clear_error (&e);
      bo = g_key_file_get_boolean (kf, "match", "learn", &e);
      if (!e) mafp_learn_on = bo;
      g_clear_error (&e);
      v = g_key_file_get_integer (kf, "match", "learn_max", &e);
      if (!e) mafp_learn_max = CLAMP (v, 0, MAFP_LEARN_SLOTS);
      g_clear_error (&e);
    }
  fp_info ("config: threshold=%.2f verify_tries=%d learn=%d learn_max=%d",
           mafp_threshold / 10000.0, mafp_verify_tries, mafp_learn_on, mafp_learn_max);
}

/* Calibration cache */
#define MAFP_CALIB_PATH "/var/lib/fprint/mafp88_calibration"
#define MAFP_CALIB_MAGIC "MF88"
#define MAFP_CALIB_SZ (4 + 1 + 1 + 88 + MAFP_PIXELS * 2)

enum {
  MAFP_JOB_INIT,
  MAFP_JOB_CAPTURE,
  MAFP_JOB_EXTRACT,
  MAFP_JOB_MATCH,
};

struct _FpiDeviceMafp8800
{
  FpDevice parent;

  int      spi_fd;
  guint8   spi_mode;

  /* calibration */
  guint8   ref_ctrl;        /* register 0x14 */
  guint8   ref_ctrl_tp;     /* register 0x18 */
  guint8   table[88];       /* per column offsets, register 0x78 */

  /* frames, 12 bit values */
  guint16 *bg;
  guint16 *cur;
  guint16 *prev;
  guint16 *enhanced;
  guint8  *raw;

  int      diff_bg;         /* mean |cur - bg| of the last capture */
  int      diff_prev;       /* mean |cur - prev| of the last capture */
  int      stable_tries;
  int      last_cov;        /* % of the sensor covered by the finger */
  int      verify_try;

  /* action state */
  guint8  *tpl_buf;
  int      tpl_count;
  int      enroll_stage;
  gboolean stage_ok;
  gint8   *extract_dest;
  gint8    probe[MAFP_SAMPLE_SZ];

  /* matching job: input templates, output */
  GPtrArray *match_data;    /* GBytes, one per candidate print */
  int      match_found;     /* index in match_data, -1 if none */
  int      match_score;     /* best score seen */
  gboolean match_old_tpl;   /* a template from an older driver was seen */
};

G_DECLARE_FINAL_TYPE (FpiDeviceMafp8800, fpi_device_mafp8800, FPI, DEVICE_MAFP8800, FpDevice)
G_DEFINE_TYPE (FpiDeviceMafp8800, fpi_device_mafp8800, FP_TYPE_DEVICE)

/* ------------------------------------------------------------------------ */
/* Low level SPI, blocking: only called from GTask worker threads          */
/* ------------------------------------------------------------------------ */

static gboolean
mafp_xfer (FpiDeviceMafp8800 *self, const guint8 *tx, guint8 *rx, guint32 len,
           GError **error)
{
  struct spi_ioc_transfer t;

  if (*error)
    return FALSE;

  memset (&t, 0, sizeof (t));
  t.tx_buf = (guint64) (guintptr) tx;
  t.rx_buf = (guint64) (guintptr) rx;
  t.len = len;
  t.speed_hz = MAFP_SPI_SPEED;
  t.bits_per_word = 8;

  if (ioctl (self->spi_fd, SPI_IOC_MESSAGE (1), &t) < 0)
    {
      int e = errno;
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                   "SPI transfer of %u bytes failed: %s%s",
                                                   len, g_strerror (e),
                                                   e == EMSGSIZE ?
                                                   " (load spidev with bufsiz=65536)" : ""));
      return FALSE;
    }
  return TRUE;
}

static guint8
mafp_reg (FpiDeviceMafp8800 *self, guint8 reg, guint8 val, GError **error)
{
  guint8 tx[4] = { reg, val, 0xFF, 0xFF };
  guint8 rx[4] = { 0 };

  mafp_xfer (self, tx, rx, 4, error);
  return rx[2];
}

static void
mafp_write_table (FpiDeviceMafp8800 *self, const guint8 *table, GError **error)
{
  guint8 tx[90], rx[90];

  tx[0] = 0x78;
  memcpy (tx + 1, table, 88);
  tx[89] = 0xFF;
  mafp_xfer (self, tx, rx, sizeof (tx), error);
}

static gboolean
mafp_set_mode (FpiDeviceMafp8800 *self, guint8 mode, GError **error)
{
  guint8 bpw = 8;
  guint32 speed = MAFP_SPI_SPEED;

  if (ioctl (self->spi_fd, SPI_IOC_WR_MODE, &mode) < 0 ||
      ioctl (self->spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bpw) < 0 ||
      ioctl (self->spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0)
    {
      int e = errno;
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                   "SPI configuration failed: %s",
                                                   g_strerror (e)));
      return FALSE;
    }
  self->spi_mode = mode;
  return TRUE;
}

/* sensor_reset_mode() of the Windows driver */
static gboolean
mafp_reset (FpiDeviceMafp8800 *self, GError **error)
{
  guint8 st = 0;

  mafp_reg (self, 0x8C, 0x00, error);
  for (int i = 0; i < 20 && !*error; i++)
    {
      g_usleep (1000);
      st = mafp_reg (self, 0x00, 0x00, error);
      if (st == 0x41 || st == 0x45)
        return TRUE;
    }
  if (!*error)
    g_propagate_error (error,
                       fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                 "sensor not responding to reset (status 0x%02x)",
                                                 st));
  return FALSE;
}

static void
mafp_unpack_frame (const guint8 *raw, guint16 *out)
{
  /* raw line 0 is not image data, keep lines 1..88 */
  for (int r = 0; r < MAFP_ROWS; r++)
    {
      const guint8 *p = raw + MAFP_RAW_OFS + (r + 1) * MAFP_RAW_STRIDE;
      guint16 *o = out + r * MAFP_COLS;

      for (int g = 0; g < 44; g++, p += 3)
        {
          o[2 * g]     = (guint16) ((p[0] << 4) | (p[2] >> 4));
          o[2 * g + 1] = (guint16) ((p[1] << 4) | (p[2] & 0x0F));
        }
    }
}

static void
mafp_read_frame (FpiDeviceMafp8800 *self, guint16 *out, GError **error)
{
  memset (self->raw, 0, MAFP_RAW_LEN);
  self->raw[0] = 0x74;
  if (mafp_xfer (self, self->raw, self->raw, MAFP_RAW_LEN, error))
    mafp_unpack_frame (self->raw, out);
}

static void
mafp_read_line (FpiDeviceMafp8800 *self, int *out, GError **error)
{
  guint8 buf[MAFP_LINE_LEN] = { 0x70 };

  if (!mafp_xfer (self, buf, buf, sizeof (buf), error))
    return;
  for (int g = 0; g < 44; g++)
    {
      const guint8 *p = buf + MAFP_LINE_OFS + 3 * g;
      out[2 * g]     = (p[0] << 4) | (p[2] >> 4);
      out[2 * g + 1] = (p[1] << 4) | (p[2] & 0x0F);
    }
}

/* MafpSensor88 capture sequence */
static void
mafp_capture (FpiDeviceMafp8800 *self, guint16 *out, GError **error)
{
  mafp_reset (self, error);
  mafp_reg (self, 0x10, 0xF0, error);
  mafp_reg (self, 0x14, self->ref_ctrl, error);
  mafp_write_table (self, self->table, error);
  mafp_reg (self, 0x20, 0x10, error);
  mafp_reg (self, 0x28, 0x3F, error);
  mafp_reg (self, 0x18, self->ref_ctrl_tp, error);
  mafp_reg (self, 0x30, 0x00, error);
  mafp_reg (self, 0x38, 0x01, error);
  mafp_reg (self, 0x34, 0x59, error);
  mafp_reg (self, 0x50, 0x00, error);
  mafp_read_frame (self, out, error);
}

static int
mafp_mean_absdiff (const guint16 *a, const guint16 *b)
{
  gint64 s = 0;

  for (int i = 0; i < MAFP_PIXELS; i++)
    s += ABS ((int) a[i] - (int) b[i]);
  return (int) (s / MAFP_PIXELS);
}

/* ------------------------------------------------------------------------ */
/* Calibration (MafpSensor88::calc_cali_data / calc_ref_ctrl / _tp)         */
/* ------------------------------------------------------------------------ */

/* 0x1800065d0: TRUE when the frame is saturated */
static gboolean
mafp_saturated (const guint16 *f)
{
  int low = 0;

  for (int i = 0; i < MAFP_PIXELS; i++)
    {
      if (f[i] < 100)
        low++;
      else if (f[i] > 0x3FF)
        return TRUE;
    }
  return low > 88;
}

static gboolean
mafp_calibrate (FpiDeviceMafp8800 *self, GError **error)
{
  guint8 hi[88], lo[88], cur[88];
  int line[88];
  gboolean changed = TRUE;
  int h, l, c, best;
  gint64 sum;
  int mean_bg;

  fp_info ("calibrating sensor (keep the sensor untouched)");

  /* 1. per column table */
  memset (hi, 0xFF, sizeof (hi));
  memset (lo, 0x00, sizeof (lo));
  memset (cur, 0x7F, sizeof (cur));
  mafp_reset (self, error);
  mafp_reg (self, 0x10, 0xF0, error);
  mafp_reg (self, 0x20, 0x14, error);
  mafp_reg (self, 0x28, 0x3F, error);
  while (changed && !*error)
    {
      mafp_write_table (self, cur, error);
      mafp_reg (self, 0x50, 0x2C, error);
      mafp_read_line (self, line, error);
      mafp_read_line (self, line, error);
      for (int i = 87; i >= 0; i--)
        {
          if (line[87 - i] == 0)
            lo[i] = cur[i];
          else
            hi[i] = cur[i];
        }
      changed = FALSE;
      for (int i = 0; i < 88; i++)
        if (hi[i] - lo[i] > 1)
          {
            cur[i] = (hi[i] + lo[i]) / 2;
            changed = TRUE;
          }
    }
  memcpy (self->table, hi, 88);

  /* 2. register 0x14 */
  mafp_reset (self, error);
  mafp_reg (self, 0x28, 0x3F, error);
  mafp_write_table (self, self->table, error);
  mafp_reg (self, 0x14, 0x00, error);
  mafp_reg (self, 0x30, 0x00, error);
  mafp_reg (self, 0x38, 0x01, error);
  mafp_reg (self, 0x34, 0x59, error);
  mafp_reg (self, 0x50, 0x00, error);
  mafp_read_frame (self, self->cur, error);
  if (*error)
    return FALSE;
  if (mafp_saturated (self->cur))
    {
      g_propagate_error (error, fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                          "calibration: frame saturated at ref 0"));
      return FALSE;
    }
  h = 0xFF; l = 0; c = 0x7F; best = 0;
  while (h - l > 1 && !*error)
    {
      mafp_reg (self, 0x14, (guint8) c, error);
      mafp_reg (self, 0x50, 0x00, error);
      mafp_read_frame (self, self->cur, error);
      if (mafp_saturated (self->cur))
        {
          h = c;
          best = c;
        }
      else
        {
          l = c;
        }
      c = (h + l) / 2;
    }
  self->ref_ctrl = (guint8) best;

  /* 3. register 0x18 */
  mafp_reset (self, error);
  mafp_reg (self, 0x10, 0xF0, error);
  mafp_reg (self, 0x14, self->ref_ctrl, error);
  mafp_reg (self, 0x20, 0x10, error);
  mafp_reg (self, 0x28, 0x3F, error);
  mafp_write_table (self, self->table, error);
  mafp_reg (self, 0x30, 0x00, error);
  mafp_reg (self, 0x38, 0x01, error);
  mafp_reg (self, 0x34, 0x59, error);
  mafp_reg (self, 0x50, 0x01, error);
  /* the Windows driver averages raw lines 0..87 */
  memset (self->raw, 0, MAFP_RAW_LEN);
  self->raw[0] = 0x74;
  mafp_xfer (self, self->raw, self->raw, MAFP_RAW_LEN, error);
  if (*error)
    return FALSE;
  sum = 0;
  for (int r = 0; r < 88; r++)
    for (int g = 0; g < 44; g++)
      {
        const guint8 *p = self->raw + MAFP_RAW_OFS + r * MAFP_RAW_STRIDE + 3 * g;
        sum += (p[0] << 4) | (p[2] >> 4);
        sum += (p[1] << 4) | (p[2] & 0x0F);
      }
  mean_bg = (int) (sum / (88 * 88));

  h = 0xFF; l = 0; c = 0x7F;
  while (h - l > 1 && !*error)
    {
      int m = 0;

      mafp_reg (self, 0x18, (guint8) c, error);
      mafp_reg (self, 0x50, 0x00, error);
      mafp_read_line (self, line, error);
      mafp_read_line (self, line, error);
      for (int i = 0; i < 88; i++)
        m += line[i];
      m /= 88;
      if (m > mean_bg)
        l = c;
      else if (m < mean_bg)
        h = c;
      else
        break;
      c = (h + l) / 2;
    }
  self->ref_ctrl_tp = (guint8) ((h - l == 1) ? h : c);

  if (*error)
    return FALSE;

  fp_info ("calibration: ref_ctrl=0x%02x ref_ctrl_tp=0x%02x (background mean %d)",
           self->ref_ctrl, self->ref_ctrl_tp, mean_bg);
  return TRUE;
}

static gboolean
mafp_load_calib (FpiDeviceMafp8800 *self)
{
  g_autofree guint8 *buf = NULL;
  gsize len = 0;

  if (!g_file_get_contents (MAFP_CALIB_PATH, (gchar **) &buf, &len, NULL))
    return FALSE;
  if (len != MAFP_CALIB_SZ || memcmp (buf, MAFP_CALIB_MAGIC, 4) != 0)
    return FALSE;
  self->ref_ctrl = buf[4];
  self->ref_ctrl_tp = buf[5];
  memcpy (self->table, buf + 6, 88);
  for (int i = 0; i < MAFP_PIXELS; i++)
    self->bg[i] = (guint16) (buf[94 + 2 * i] | (buf[95 + 2 * i] << 8));
  return TRUE;
}

static void
mafp_save_calib (FpiDeviceMafp8800 *self)
{
  g_autofree guint8 *buf = g_malloc (MAFP_CALIB_SZ);
  g_autoptr(GError) err = NULL;

  memcpy (buf, MAFP_CALIB_MAGIC, 4);
  buf[4] = self->ref_ctrl;
  buf[5] = self->ref_ctrl_tp;
  memcpy (buf + 6, self->table, 88);
  for (int i = 0; i < MAFP_PIXELS; i++)
    {
      buf[94 + 2 * i] = self->bg[i] & 0xFF;
      buf[95 + 2 * i] = self->bg[i] >> 8;
    }
  g_mkdir_with_parents ("/var/lib/fprint", 0700);
  if (!g_file_set_contents (MAFP_CALIB_PATH, (const gchar *) buf, MAFP_CALIB_SZ, &err))
    g_warning ("could not save calibration: %s", err->message);
}

/* ------------------------------------------------------------------------ */
/* Worker thread jobs                                                       */
/* ------------------------------------------------------------------------ */

static gboolean
mafp_job_init (FpiDeviceMafp8800 *self, GError **error)
{
  guint8 cid;
  gboolean have_calib;

  /* Chip select polarity: try the ACPI one, then the inverted one */
  if (!mafp_set_mode (self, SPI_MODE_0, error))
    return FALSE;
  if (!mafp_reset (self, error))
    {
      g_clear_error (error);
      if (!mafp_set_mode (self, SPI_MODE_0 | SPI_CS_HIGH, error))
        return FALSE;
      if (!mafp_reset (self, error))
        return FALSE;
      fp_info ("sensor answers with inverted chip select");
    }

  cid = mafp_reg (self, 0x04, 0x00, error);
  if (*error)
    return FALSE;
  fp_info ("chip id 0x%02x", cid);
  if (cid == MAFP_CHIPID_FP36)
    {
      g_propagate_error (error, fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                          "FP36 chip (0x24): use the MR !580 driver"));
      return FALSE;
    }
  if (cid != MAFP_CHIPID_ECS088)
    {
      g_propagate_error (error, fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                          "unknown chip id 0x%02x", cid));
      return FALSE;
    }

  have_calib = mafp_load_calib (self);
  if (!have_calib)
    {
      if (!mafp_calibrate (self, error))
        return FALSE;
    }

  /* Fresh background, unless a finger is already on the sensor */
  mafp_capture (self, self->cur, error);
  if (*error)
    return FALSE;
  if (!have_calib || mafp_mean_absdiff (self->cur, self->bg) < MAFP_FINGER_ON)
    memcpy (self->bg, self->cur, MAFP_PIXELS * sizeof (guint16));
  else
    fp_info ("finger on sensor at open, keeping the stored background");

  mafp_save_calib (self);
  return TRUE;
}

static gboolean
mafp_job_capture (FpiDeviceMafp8800 *self, GError **error)
{
  mafp_capture (self, self->cur, error);
  if (*error)
    return FALSE;
  self->diff_bg = mafp_mean_absdiff (self->cur, self->bg);
  self->diff_prev = mafp_mean_absdiff (self->cur, self->prev);
  fp_dbg ("capture: diff to background %d, to previous %d",
          self->diff_bg, self->diff_prev);
  return TRUE;
}

/* ------------------------------------------------------------------------ */
/* Matcher v4: phase correlation alignment + ridge correlation               */
/*                                                                          */
/* The ECS088 only sees ~88x88 px of the finger, so a capture rarely holds  */
/* more than a handful of minutiae and two captures of the same finger      */
/* often overlap only partially.  Keypoint matching proved unreliable on    */
/* real data (FRR > 80 %).  Instead each sample is stored as a normalised   */
/* ridge image; matching searches the rotation (-45..45 deg) and the        */
/* translation with band limited phase only correlation (on a 2x down-      */
/* sampled copy), then scores the best candidates with a normalised cross   */
/* correlation of band-passed ridges over the overlapping area.            */
/* The score is that correlation (x10000).                                  */
/* ------------------------------------------------------------------------ */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define M4_N        88
#define M4_PIX      (M4_N * M4_N)
#define M4_H        44
#define M4_P        64
#define M4_PP       (M4_P * M4_P)
#define M4_ANG_LIM  45
#define M4_ANG_STEP 3
#define M4_ANG_CACHE 50                        /* cache slots -50..50 deg */
#define M4_NSLOT    (2 * M4_ANG_CACHE + 1)
#define M4_QSCALE   32.0f
#define M4_NPK      3
#define M4_SEARCH   2
#define M4_AMIN     1200

static int m4_kcand = 12;          /* candidates (angle, shift) scored with NCC */
static float m4_dog_s1 = 1.0f, m4_dog_s2 = 3.0f;

typedef struct { float re, im; } M4c;

/* ---- small helpers ---------------------------------------------------- */

static inline int
m4_reflect (int i, int n)
{
  while (i < 0 || i >= n)
    i = i < 0 ? -i - 1 : 2 * n - i - 1;
  return i;
}

/* separable gaussian, scipy "reflect" boundary, truncate 4 sigma */
static void
m4_gauss (const float *in, float *out, float sigma)
{
  int rad = (int) (4.0f * sigma + 0.5f);
  float k[64], sum = 0;
  float tmp[M4_PIX];

  if (rad > 31)
    rad = 31;
  for (int i = -rad; i <= rad; i++)
    sum += k[i + rad] = expf (-0.5f * i * i / (sigma * sigma));
  for (int i = 0; i <= 2 * rad; i++)
    k[i] /= sum;

  for (int r = 0; r < M4_N; r++)
    for (int c = 0; c < M4_N; c++)
      {
        float a = 0;
        for (int i = -rad; i <= rad; i++)
          a += k[i + rad] * in[r * M4_N + m4_reflect (c + i, M4_N)];
        tmp[r * M4_N + c] = a;
      }
  for (int r = 0; r < M4_N; r++)
    for (int c = 0; c < M4_N; c++)
      {
        float a = 0;
        for (int i = -rad; i <= rad; i++)
          a += k[i + rad] * tmp[m4_reflect (r + i, M4_N) * M4_N + c];
        out[r * M4_N + c] = a;
      }
}

static int
m4_fcmp (const void *a, const void *b)
{
  float x = *(const float *) a, y = *(const float *) b;

  return (x > y) - (x < y);
}

/* in-place radix-2 complex FFT, n = 64 (stride for columns) */
static void
m4_fft1 (M4c *x, int stride, int inv)
{
  const int n = M4_P;

  for (int i = 1, j = 0; i < n; i++)
    {
      int bit = n >> 1;
      for (; j & bit; bit >>= 1)
        j ^= bit;
      j ^= bit;
      if (i < j)
        {
          M4c t = x[i * stride];
          x[i * stride] = x[j * stride];
          x[j * stride] = t;
        }
    }
  for (int len = 2; len <= n; len <<= 1)
    {
      float ang = (inv ? 2.0f : -2.0f) * (float) M_PI / len;
      M4c wl = { cosf (ang), sinf (ang) };
      for (int i = 0; i < n; i += len)
        {
          M4c w = { 1, 0 };
          for (int j = 0; j < len / 2; j++)
            {
              M4c *u = &x[(i + j) * stride], *v = &x[(i + j + len / 2) * stride];
              M4c t = { v->re * w.re - v->im * w.im, v->re * w.im + v->im * w.re };
              v->re = u->re - t.re; v->im = u->im - t.im;
              u->re += t.re; u->im += t.im;
              float wr = w.re * wl.re - w.im * wl.im;
              w.im = w.re * wl.im + w.im * wl.re;
              w.re = wr;
            }
        }
    }
}

static void
m4_fft2 (M4c *x, int inv)
{
  for (int r = 0; r < M4_P; r++)
    m4_fft1 (x + r * M4_P, 1, inv);
  for (int c = 0; c < M4_P; c++)
    m4_fft1 (x + c, M4_P, inv);
}

/* ---- preprocessing ---------------------------------------------------- */

/* cur/bg: 12 bit frames.  Output: locally normalised ridge image, int8. */
static void
m4_prep (const guint16 *cur, const guint16 *bg, gint8 *q)
{
  static float e[M4_PIX], lo[M4_PIX], h[M4_PIX], s[M4_PIX];
  float col[M4_N];

  for (int i = 0; i < M4_PIX; i++)
    e[i] = (float) cur[i] - (float) bg[i];
  m4_gauss (e, lo, 6.0f);
  for (int i = 0; i < M4_PIX; i++)
    h[i] = e[i] - lo[i];
  /* vertical stripes: per-column fixed pattern */
  for (int c = 0; c < M4_N; c++)
    {
      float m;
      for (int r = 0; r < M4_N; r++)
        col[r] = h[r * M4_N + c];
      qsort (col, M4_N, sizeof (float), m4_fcmp);
      m = 0.5f * (col[M4_N / 2 - 1] + col[M4_N / 2]);
      for (int r = 0; r < M4_N; r++)
        h[r * M4_N + c] -= m;
    }
  m4_gauss (h, e, 0.8f);
  for (int i = 0; i < M4_PIX; i++)
    h[i] = e[i] * e[i];
  m4_gauss (h, s, 6.0f);
  for (int i = 0; i < M4_PIX; i++)
    {
      float v = e[i] / (sqrtf (s[i]) + 1e-3f) * M4_QSCALE;
      q[i] = (gint8) CLAMP (lrintf (v), -127, 127);
    }
}

/* ---- per image matching data ------------------------------------------ */

typedef struct
{
  float img[M4_PIX];               /* dequantised ridge image */
  float bp[M4_PIX];                /* band-passed (DoG) */
  /* lazily computed rotated data, index = angle + M4_ANG_CACHE */
  M4c   *spec[M4_NSLOT];
  float *rbp[M4_NSLOT];
  guint8 *rmask[M4_NSLOT];
} M4Img;

static float m4_band[M4_PP];
static float m4_hann[M4_H];
static int   m4_init_done;

static void
m4_init (void)
{
  if (m4_init_done)
    return;
  for (int y = 0; y < M4_P; y++)
    for (int x = 0; x < M4_P; x++)
      {
        float fy = (y < M4_P / 2 ? y : y - M4_P) / (float) M4_P;
        float fx = (x < M4_P / 2 ? x : x - M4_P) / (float) M4_P;
        float r = sqrtf (fy * fy + fx * fx);
        m4_band[y * M4_P + x] = (r >= 0.1f && r <= 0.4f) ? 1.0f : 0.0f;
      }
  for (int i = 0; i < M4_H; i++)
    m4_hann[i] = 0.5f - 0.5f * cosf (2.0f * (float) M_PI * i / (M4_H - 1));
  m4_init_done = 1;
}

static M4Img *
m4_img_new (const gint8 *q)
{
  M4Img *m = calloc (1, sizeof (M4Img));
  float g1[M4_PIX], g2[M4_PIX];

  m4_init ();
  for (int i = 0; i < M4_PIX; i++)
    m->img[i] = q[i] / M4_QSCALE;
  m4_gauss (m->img, g1, m4_dog_s1);
  m4_gauss (m->img, g2, m4_dog_s2);
  for (int i = 0; i < M4_PIX; i++)
    m->bp[i] = g1[i] - g2[i];
  return m;
}

static void
m4_img_free (M4Img *m)
{
  if (!m)
    return;
  for (int i = 0; i < M4_NSLOT; i++)
    {
      free (m->spec[i]);
      free (m->rbp[i]);
      free (m->rmask[i]);
    }
  free (m);
}

/* bilinear rotation about the centre, 0 outside; mask = fully inside */
static void
m4_rotate (const float *in, float *out, guint8 *mask, int deg)
{
  float a = deg * (float) M_PI / 180.0f, ca = cosf (a), sa = sinf (a);
  const float c0 = (M4_N - 1) / 2.0f;

  for (int r = 0; r < M4_N; r++)
    for (int c = 0; c < M4_N; c++)
      {
        float y = r - c0, x = c - c0;
        float sy = ca * y - sa * x + c0, sx = sa * y + ca * x + c0;
        int y0 = (int) floorf (sy), x0 = (int) floorf (sx);
        float fy = sy - y0, fx = sx - x0, v = 0;
        int inside = sy >= -1e-4f && sx >= -1e-4f &&
                     sy <= M4_N - 1 + 1e-4f && sx <= M4_N - 1 + 1e-4f;

        for (int dy = 0; dy <= 1; dy++)
          for (int dx = 0; dx <= 1; dx++)
            {
              int yy = y0 + dy, xx = x0 + dx;
              float w = (dy ? fy : 1 - fy) * (dx ? fx : 1 - fx);
              if (yy >= 0 && yy < M4_N && xx >= 0 && xx < M4_N)
                v += w * in[yy * M4_N + xx];
            }
        out[r * M4_N + c] = v;
        if (mask)
          mask[r * M4_N + c] = inside;
      }
}

/* phase-only, band limited spectrum of the 2x downsampled image */
static void
m4_spectrum (const float *img, M4c *F)
{
  memset (F, 0, sizeof (M4c) * M4_PP);
  for (int r = 0; r < M4_H; r++)
    for (int c = 0; c < M4_H; c++)
      {
        const float *p = img + 2 * r * M4_N + 2 * c;
        float v = 0.25f * (p[0] + p[1] + p[M4_N] + p[M4_N + 1]);
        F[r * M4_P + c].re = v * m4_hann[r] * m4_hann[c];
      }
  m4_fft2 (F, 0);
  for (int i = 0; i < M4_PP; i++)
    {
      float mag = sqrtf (F[i].re * F[i].re + F[i].im * F[i].im) + 1e-9f;
      F[i].re *= m4_band[i] / mag;
      F[i].im *= m4_band[i] / mag;
    }
}

static int
m4_slot (M4Img *m, int deg)
{
  int s = deg + M4_ANG_CACHE;

  if (m->spec[s])
    return s;
  float *rimg = malloc (sizeof (float) * M4_PIX);
  m->spec[s] = malloc (sizeof (M4c) * M4_PP);
  m->rbp[s] = malloc (sizeof (float) * M4_PIX);
  m->rmask[s] = malloc (M4_PIX);
  m4_rotate (m->img, rimg, NULL, deg);
  m4_spectrum (rimg, m->spec[s]);
  m4_rotate (m->bp, m->rbp[s], m->rmask[s], deg);
  free (rimg);
  return s;
}

/* NCC between a (fixed) and b shifted by (ty,tx): a[y][x] ~ b[y-ty][x-tx] */
static float
m4_ncc (const float *a, const float *b, const guint8 *mb, int ty, int tx, int *area)
{
  int y0 = MAX (0, ty), y1 = MIN (M4_N, M4_N + ty);
  int x0 = MAX (0, tx), x1 = MIN (M4_N, M4_N + tx);
  double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
  int n = 0;

  *area = 0;
  if (y1 - y0 < 10 || x1 - x0 < 10)
    return -1;
  for (int y = y0; y < y1; y++)
    {
      const float *pa = a + y * M4_N, *pb = b + (y - ty) * M4_N - tx;
      const guint8 *pm = mb + (y - ty) * M4_N - tx;
      for (int x = x0; x < x1; x++)
        if (pm[x])
          {
            float va = pa[x], vb = pb[x];
            sa += va; sb += vb; saa += va * va; sbb += vb * vb; sab += va * vb;
            n++;
          }
    }
  *area = n;
  if (n < M4_AMIN)
    return -1;
  double ca = saa - sa * sa / n, cb = sbb - sb * sb / n, cab = sab - sa * sb / n;
  return (float) (cab / sqrt (ca * cb + 1e-12));
}

typedef struct { float v; int deg, ty, tx; } M4Cand;

static int
m4_cand_cmp (const void *a, const void *b)
{
  float x = ((const M4Cand *) a)->v, y = ((const M4Cand *) b)->v;

  return (x < y) - (x > y);
}

/* top-k local maxima (7x7, wrap) of the correlation surface */
static int
m4_peaks (const M4c *C, int deg, M4Cand *out, int k)
{
  int n = 0;

  for (int y = 0; y < M4_P; y++)
    for (int x = 0; x < M4_P; x++)
      {
        float v = C[y * M4_P + x].re;
        int ismax = 1;
        if (n == k && v <= out[k - 1].v)
          continue;
        for (int dy = -3; dy <= 3 && ismax; dy++)
          for (int dx = -3; dx <= 3; dx++)
            if (C[((y + dy) & (M4_P - 1)) * M4_P + ((x + dx) & (M4_P - 1))].re > v)
              {
                ismax = 0;
                break;
              }
        if (!ismax)
          continue;
        M4Cand c = { v, deg, (y < M4_P / 2 ? y : y - M4_P) * 2, (x < M4_P / 2 ? x : x - M4_P) * 2 };
        int i = n < k ? n++ : k - 1;
        while (i > 0 && out[i - 1].v < v)
          {
            out[i] = out[i - 1];
            i--;
          }
        out[i] = c;
      }
  return n;
}

static void
m4_corr (const M4c *FA, const M4c *FB, M4c *C)
{
  for (int i = 0; i < M4_PP; i++)
    {
      C[i].re = FA[i].re * FB[i].re + FA[i].im * FB[i].im;
      C[i].im = FA[i].im * FB[i].re - FA[i].re * FB[i].im;
    }
  m4_fft2 (C, 1);
}

typedef struct { float score; int area, deg, ty, tx; } M4Result;

static void
m4_score_cand (M4Img *a, M4Img *b, const M4Cand *c, M4Result *best)
{
  int s = m4_slot (b, c->deg);

  for (int dy = -M4_SEARCH; dy <= M4_SEARCH; dy++)
    for (int dx = -M4_SEARCH; dx <= M4_SEARCH; dx++)
      {
        int area;
        float r = m4_ncc (a->bp, b->rbp[s], b->rmask[s], c->ty + dy, c->tx + dx, &area);
        if (r > best->score)
          *best = (M4Result) { r, area, c->deg, c->ty + dy, c->tx + dx };
      }
}

/* a = enrolled sample (not rotated), b = probe (rotated) */
static M4Result
m4_match (M4Img *a, M4Img *b)
{
  static M4c FA[M4_PP], C[M4_PP];
  M4Cand all[(2 * M4_ANG_LIM / M4_ANG_STEP + 1) * M4_NPK], pk[M4_NPK];
  int nall = 0;
  M4Result best = { -1, 0, 0, 0, 0 };

  /* the gallery sample is used unrotated: slot 0 holds its spectrum */
  memcpy (FA, a->spec[m4_slot (a, 0)], sizeof FA);

  for (int deg = -M4_ANG_LIM; deg <= M4_ANG_LIM; deg += M4_ANG_STEP)
    {
      m4_corr (FA, b->spec[m4_slot (b, deg)], C);
      int n = m4_peaks (C, deg, pk, M4_NPK);
      memcpy (all + nall, pk, n * sizeof (M4Cand));
      nall += n;
    }
  /* stage 1: coarse NCC (2 px grid) on every candidate */
  for (int i = 0; i < nall; i++)
    {
      int s = m4_slot (b, all[i].deg), area, by = 0, bx = 0;
      float bestv = -1;
      for (int dy = -2; dy <= 2; dy += 2)
        for (int dx = -2; dx <= 2; dx += 2)
          {
            float r = m4_ncc (a->bp, b->rbp[s], b->rmask[s], all[i].ty + dy, all[i].tx + dx, &area);
            if (r > bestv)
              {
                bestv = r; by = dy; bx = dx;
              }
          }
      all[i].v = bestv;
      all[i].ty += by;
      all[i].tx += bx;
    }
  /* stage 2: fine search around the best ones */
  qsort (all, nall, sizeof (M4Cand), m4_cand_cmp);
  for (int i = 0; i < MIN (nall, m4_kcand); i++)
    m4_score_cand (a, b, &all[i], &best);

  if (best.score > -1)
    {
      int d0 = best.deg;
      for (int d = d0 - 2; d <= d0 + 2; d++)
        {
          if (d == d0 || d < -M4_ANG_CACHE || d > M4_ANG_CACHE)
            continue;
          m4_corr (FA, b->spec[m4_slot (b, d)], C);
          if (m4_peaks (C, d, pk, 1) == 1)
            m4_score_cand (a, b, &pk[0], &best);
        }
    }
  return best;
}


/* Background subtraction + ridge normalisation of the current frame */
static gboolean
mafp_job_extract (FpiDeviceMafp8800 *self, GError **error)
{
  int covered = 0;

  for (int i = 0; i < MAFP_PIXELS; i++)
    if (ABS ((int) self->cur[i] - (int) self->bg[i]) > MAFP_COVER_DIFF)
      covered++;
  self->last_cov = covered * 100 / MAFP_PIXELS;
  m4_prep (self->cur, self->bg, self->extract_dest);
  return TRUE;
}

/* ---- learnt samples ---------------------------------------------------- */

static gchar *
mafp_learn_path (const guint8 *id)
{
  g_autofree gchar *hex = g_malloc0 (33);

  for (int i = 0; i < 16; i++)
    g_snprintf (hex + 2 * i, 3, "%02x", id[i]);
  return g_strdup_printf ("%s/%s.bin", MAFP_LEARN_DIR, hex);
}

/* returns the number of samples, *buf owns the file content */
static int
mafp_learn_load (const guint8 *id, guint8 **buf, gsize *len)
{
  g_autofree gchar *path = mafp_learn_path (id);
  guint32 magic, count;

  *buf = NULL;
  if (!g_file_get_contents (path, (gchar **) buf, len, NULL))
    return 0;
  if (*len < MAFP_LEARN_HDR_SZ)
    return 0;
  memcpy (&magic, *buf, 4);
  memcpy (&count, *buf + 4, 4);
  if (magic != MAFP_LEARN_MAGIC)
    return 0;
  return MIN ((gsize) count, (*len - MAFP_LEARN_HDR_SZ) / MAFP_SAMPLE_SZ);
}

static void
mafp_learn_add (const guint8 *id, const gint8 *sample)
{
  g_autofree gchar *path = mafp_learn_path (id);
  g_autofree guint8 *old = NULL;
  g_autofree guint8 *buf = NULL;
  gsize len = 0;
  guint32 magic = MAFP_LEARN_MAGIC, count, next = 0;
  int n = mafp_learn_load (id, &old, &len);
  GError *err = NULL;

  if (n > 0)
    memcpy (&next, old + 8, 4);
  n = MIN (n, mafp_learn_max);
  if (mafp_learn_max == 0)
    return;
  buf = g_malloc0 (MAFP_LEARN_HDR_SZ + mafp_learn_max * MAFP_SAMPLE_SZ);
  if (n > 0)
    memcpy (buf + MAFP_LEARN_HDR_SZ, old + MAFP_LEARN_HDR_SZ, n * MAFP_SAMPLE_SZ);
  if (n < mafp_learn_max)
    next = n++;
  else
    next %= mafp_learn_max;
  memcpy (buf + MAFP_LEARN_HDR_SZ + next * MAFP_SAMPLE_SZ, sample, MAFP_SAMPLE_SZ);
  next = (next + 1) % mafp_learn_max;
  count = n;
  memcpy (buf, &magic, 4);
  memcpy (buf + 4, &count, 4);
  memcpy (buf + 8, &next, 4);
  g_mkdir_with_parents (MAFP_LEARN_DIR, 0700);
  if (!g_file_set_contents (path, (const gchar *) buf,
                            MAFP_LEARN_HDR_SZ + n * MAFP_SAMPLE_SZ, &err))
    {
      g_warning ("could not save learnt sample: %s", err->message);
      g_error_free (err);
    }
  else
    fp_info ("learn: template now has %d learnt samples", n);
}

/* ---- matching ---------------------------------------------------------- */

/* Score the probe against one template; returns the best score, stops at
 * the first sample above the threshold. */
static int
mafp_match_one (M4Img *probe, const guint8 *tpl, gsize len, int idx)
{
  guint32 magic = 0, count = 0;
  g_autofree guint8 *learnt = NULL;
  gsize llen = 0;
  int nl, best = -10000;

  if (len >= 4)
    memcpy (&magic, tpl, 4);
  if (len < MAFP_TPL4_HDR_SZ || magic != MAFP_TPL4_MAGIC)
    return G_MININT;
  memcpy (&count, tpl + 4, 4);
  count = MIN ((gsize) count, (len - MAFP_TPL4_HDR_SZ) / MAFP_SAMPLE_SZ);
  nl = mafp_learn_load (tpl + 8, &learnt, &llen);

  /* learnt samples first: they look like recent touches */
  for (int i = 0; i < nl + (int) count; i++)
    {
      const gint8 *q = i < nl ?
        (const gint8 *) learnt + MAFP_LEARN_HDR_SZ + i * MAFP_SAMPLE_SZ :
        (const gint8 *) tpl + MAFP_TPL4_HDR_SZ + (i - nl) * MAFP_SAMPLE_SZ;
      M4Img *g = m4_img_new (q);
      M4Result r = m4_match (g, probe);
      int s = (int) lrintf (r.score * 10000);

      m4_img_free (g);
      fp_dbg ("match: print %d %s sample %d score %d (rot %d, shift %d,%d, overlap %d)",
              idx, i < nl ? "learnt" : "enrolled", i < nl ? i : i - nl,
              s, r.deg, r.ty, r.tx, r.area);
      best = MAX (best, s);
      if (s >= mafp_threshold)
        break;
    }
  return best;
}

static gboolean
mafp_job_match (FpiDeviceMafp8800 *self, GError **error)
{
  M4Img *probe = m4_img_new (self->probe);

  self->match_found = -1;
  self->match_score = -10000;
  self->match_old_tpl = FALSE;
  for (guint p = 0; p < self->match_data->len && self->match_found < 0; p++)
    {
      gsize len;
      const guint8 *tpl = g_bytes_get_data (g_ptr_array_index (self->match_data, p), &len);
      int s = mafp_match_one (probe, tpl, len, p);

      if (s == G_MININT)
        {
          self->match_old_tpl = TRUE;
          continue;
        }
      self->match_score = MAX (self->match_score, s);
      if (s >= mafp_threshold)
        {
          self->match_found = p;
          if (mafp_learn_on && s >= mafp_threshold + mafp_learn_margin &&
              s < MAFP_LEARN_REDUNDANT)
            mafp_learn_add (tpl + 8, self->probe);
        }
    }
  m4_img_free (probe);
  fp_info ("match: best score %.3f, threshold %.2f -> %s",
           self->match_score / 10000.0, mafp_threshold / 10000.0,
           self->match_found >= 0 ? "MATCH" : "no match");
  return TRUE;
}

static void
mafp_job_thread (GTask *task, gpointer source_object, gpointer task_data,
                 GCancellable *cancellable)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (source_object);
  GError *error = NULL;
  gboolean ok;

  if (g_cancellable_set_error_if_cancelled (cancellable, &error))
    {
      g_task_return_error (task, error);
      return;
    }

  switch (GPOINTER_TO_INT (task_data))
    {
    case MAFP_JOB_INIT:
      ok = mafp_job_init (self, &error);
      break;

    case MAFP_JOB_CAPTURE:
      ok = mafp_job_capture (self, &error);
      break;

    case MAFP_JOB_EXTRACT:
      ok = mafp_job_extract (self, &error);
      break;

    case MAFP_JOB_MATCH:
      ok = mafp_job_match (self, &error);
      break;

    default:
      g_assert_not_reached ();
    }

  if (ok)
    g_task_return_boolean (task, TRUE);
  else
    g_task_return_error (task, error);
}

static void
mafp_job_ssm_cb (GObject *source, GAsyncResult *res, gpointer user_data)
{
  FpiSsm *ssm = user_data;
  GError *error = NULL;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    fpi_ssm_mark_failed (ssm, error);
  else
    fpi_ssm_next_state (ssm);
}

/* Run a blocking job in a worker thread, advance the SSM when done */
static void
mafp_run_job (FpiDeviceMafp8800 *self, FpiSsm *ssm, int job)
{
  g_autoptr(GTask) task = NULL;

  task = g_task_new (self, fpi_device_get_cancellable (FP_DEVICE (self)),
                     mafp_job_ssm_cb, ssm);
  g_task_set_task_data (task, GINT_TO_POINTER (job), NULL);
  g_task_run_in_thread (task, mafp_job_thread);
}


/* ------------------------------------------------------------------------ */
/* Open / close                                                             */
/* ------------------------------------------------------------------------ */

static void
mafp_release_session (FpiDeviceMafp8800 *self)
{
  g_clear_pointer (&self->bg, g_free);
  g_clear_pointer (&self->cur, g_free);
  g_clear_pointer (&self->prev, g_free);
  g_clear_pointer (&self->enhanced, g_free);
  g_clear_pointer (&self->raw, g_free);
  g_clear_pointer (&self->tpl_buf, g_free);
  g_clear_pointer (&self->match_data, g_ptr_array_unref);
  if (self->spi_fd >= 0)
    {
      close (self->spi_fd);
      self->spi_fd = -1;
    }
}

static void
mafp_open_done (GObject *source, GAsyncResult *res, gpointer user_data)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (source);
  GError *error = NULL;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    mafp_release_session (self);
  fpi_device_open_complete (FP_DEVICE (self), error);
}

static void
mafp_open (FpDevice *dev)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (dev);
  const char *path = fpi_device_get_udev_data (dev, FPI_DEVICE_UDEV_SUBTYPE_SPIDEV);
  g_autoptr(GTask) task = NULL;

  fp_info ("opening %s", path ? path : "(null)");
  if (!path)
    {
      fpi_device_open_complete (dev, fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                               "no spidev path"));
      return;
    }

  self->spi_fd = open (path, O_RDWR);
  if (self->spi_fd < 0)
    {
      int e = errno;
      fpi_device_open_complete (dev, fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                               "open %s: %s", path,
                                                               g_strerror (e)));
      return;
    }

  self->bg       = g_new0 (guint16, MAFP_PIXELS);
  self->cur      = g_new0 (guint16, MAFP_PIXELS);
  self->prev     = g_new0 (guint16, MAFP_PIXELS);
  self->enhanced = g_new0 (guint16, MAFP_PIXELS);
  self->raw      = g_malloc0 (MAFP_RAW_LEN);
  mafp_load_conf ();

  task = g_task_new (self, NULL, mafp_open_done, NULL);
  g_task_set_task_data (task, GINT_TO_POINTER (MAFP_JOB_INIT), NULL);
  g_task_run_in_thread (task, mafp_job_thread);
}

static void
mafp_close (FpDevice *dev)
{
  mafp_release_session (FPI_DEVICE_MAFP8800 (dev));
  fpi_device_close_complete (dev, NULL);
}

static gboolean
mafp_check_cancelled (FpDevice *dev, FpiSsm *ssm)
{
  GError *error = NULL;

  if (g_cancellable_set_error_if_cancelled (fpi_device_get_cancellable (dev), &error))
    {
      fpi_ssm_mark_failed (ssm, error);
      return TRUE;
    }
  return FALSE;
}

/* ------------------------------------------------------------------------ */
/* Finger acquisition, shared by enroll and verify                          */
/* ------------------------------------------------------------------------ */

/* Returns TRUE when the SSM may move on (finger present), otherwise it has
 * already scheduled the next poll. */
static gboolean
mafp_wait_finger_check (FpiDeviceMafp8800 *self, FpiSsm *ssm, int capture_state)
{
  if (self->diff_bg < MAFP_FINGER_ON)
    {
      /* no finger: track slow background drift */
      if (self->diff_bg < MAFP_FINGER_OFF)
        memcpy (self->bg, self->cur, MAFP_PIXELS * sizeof (guint16));
      fpi_ssm_jump_to_state_delayed (ssm, capture_state, MAFP_POLL_MS);
      return FALSE;
    }
  memcpy (self->prev, self->cur, MAFP_PIXELS * sizeof (guint16));
  self->stable_tries = 0;
  return TRUE;
}

/* Returns 1 when stable, 0 when another stability capture was scheduled,
 * -1 when the finger went away. */
static int
mafp_stable_check (FpiDeviceMafp8800 *self, FpiSsm *ssm, int capture_state)
{
  if (self->diff_bg < MAFP_FINGER_ON)
    return -1;
  if (self->diff_prev < MAFP_STABLE_DIFF || ++self->stable_tries >= MAFP_STABLE_TRIES)
    return 1;
  memcpy (self->prev, self->cur, MAFP_PIXELS * sizeof (guint16));
  fpi_ssm_jump_to_state_delayed (ssm, capture_state, 30);
  return 0;
}

/* ------------------------------------------------------------------------ */
/* Enroll                                                                   */
/* ------------------------------------------------------------------------ */

enum {
  EN_STAGE_START,
  EN_WAIT_CAPTURE,
  EN_WAIT_CHECK,
  EN_STABLE_CAPTURE,
  EN_STABLE_CHECK,
  EN_EXTRACT,
  EN_EXTRACT_CHECK,
  EN_REMOVE_CAPTURE,
  EN_REMOVE_CHECK,
  EN_NSTATES
};

static void
mafp_enroll_ssm_handler (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case EN_STAGE_START:
      fp_dbg ("enroll: stage %d/%d", self->enroll_stage + 1, MAFP_ENROLL_STAGES);
      fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NEEDED,
                                               FP_FINGER_STATUS_NONE);
      fpi_ssm_next_state (ssm);
      return;

    case EN_WAIT_CAPTURE:
    case EN_STABLE_CAPTURE:
    case EN_REMOVE_CAPTURE:
      if (mafp_check_cancelled (dev, ssm))
        return;
      mafp_run_job (self, ssm, MAFP_JOB_CAPTURE);
      return;

    case EN_WAIT_CHECK:
      if (mafp_wait_finger_check (self, ssm, EN_WAIT_CAPTURE))
        {
          fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_PRESENT,
                                                   FP_FINGER_STATUS_NONE);
          fpi_ssm_next_state_delayed (ssm, 30);
        }
      return;

    case EN_STABLE_CHECK:
      switch (mafp_stable_check (self, ssm, EN_STABLE_CAPTURE))
        {
        case 1:
          fpi_ssm_next_state (ssm);
          break;

        case -1:
          fp_dbg ("enroll: finger lifted too early");
          fpi_ssm_jump_to_state (ssm, EN_STAGE_START);
          break;
        }
      return;

    case EN_EXTRACT:
      self->extract_dest = (gint8 *) self->tpl_buf + MAFP_TPL4_HDR_SZ +
                           self->tpl_count * MAFP_SAMPLE_SZ;
      mafp_run_job (self, ssm, MAFP_JOB_EXTRACT);
      return;

    case EN_EXTRACT_CHECK:
      fp_dbg ("enroll: finger covers %d%% of the sensor", self->last_cov);
      if (self->last_cov < MAFP_MIN_COVERAGE)
        {
          self->stage_ok = FALSE;
          fpi_device_enroll_progress (dev, self->enroll_stage, NULL,
                                      fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
        }
      else
        {
          self->stage_ok = TRUE;
          self->tpl_count++;
          self->enroll_stage++;
          fpi_device_enroll_progress (dev, self->enroll_stage, NULL, NULL);
        }
      fpi_ssm_next_state_delayed (ssm, MAFP_POLL_MS);
      return;

    case EN_REMOVE_CHECK:
      if (self->diff_bg > MAFP_FINGER_OFF)
        {
          fpi_ssm_jump_to_state_delayed (ssm, EN_REMOVE_CAPTURE, MAFP_POLL_MS);
          return;
        }
      fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NONE,
                                               FP_FINGER_STATUS_PRESENT);
      memcpy (self->bg, self->cur, MAFP_PIXELS * sizeof (guint16));
      if (self->enroll_stage < MAFP_ENROLL_STAGES)
        fpi_ssm_jump_to_state (ssm, EN_STAGE_START);
      else
        fpi_ssm_mark_completed (ssm);
      return;
    }
}

static void
mafp_enroll_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (dev);
  FpPrint *print = NULL;
  GVariant *data;

  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NONE,
                                           FP_FINGER_STATUS_NEEDED | FP_FINGER_STATUS_PRESENT);
  if (error)
    {
      g_clear_pointer (&self->tpl_buf, g_free);
      fpi_device_enroll_complete (dev, NULL, error);
      return;
    }

  {
    guint32 magic = MAFP_TPL4_MAGIC, count = self->tpl_count;

    memcpy (self->tpl_buf, &magic, 4);
    memcpy (self->tpl_buf + 4, &count, 4);
    for (int i = 0; i < 4; i++)
      {
        guint32 r = g_random_int ();
        memcpy (self->tpl_buf + 8 + 4 * i, &r, 4);
      }
  }
  fpi_device_get_enroll_data (dev, &print);
  data = g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE, self->tpl_buf,
                                    MAFP_TPL4_HDR_SZ + self->tpl_count * MAFP_SAMPLE_SZ, 1);
  fpi_print_set_type (print, FPI_PRINT_RAW);
  fpi_print_set_device_stored (print, FALSE);
  g_object_set (print, "fpi-data", data, NULL);
  g_clear_pointer (&self->tpl_buf, g_free);

  fp_dbg ("enroll: complete, %d samples", self->tpl_count);
  fpi_device_enroll_complete (dev, g_object_ref (print), NULL);
}

static void
mafp_enroll (FpDevice *dev)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (dev);

  self->tpl_buf = g_malloc0 (MAFP_TPL_BUF_SZ);
  self->tpl_count = 0;
  self->enroll_stage = 0;
  fpi_ssm_start (fpi_ssm_new (dev, mafp_enroll_ssm_handler, EN_NSTATES),
                 mafp_enroll_done);
}

/* ------------------------------------------------------------------------ */
/* Verify / identify                                                        */
/* ------------------------------------------------------------------------ */

enum {
  VF_WAIT_CAPTURE,
  VF_WAIT_CHECK,
  VF_STABLE_CAPTURE,
  VF_STABLE_CHECK,
  VF_EXTRACT,
  VF_MATCH,
  VF_REPORT,
  VF_NSTATES
};

static void
mafp_add_print_data (FpiDeviceMafp8800 *self, FpPrint *print)
{
  g_autoptr(GVariant) var = NULL;
  GBytes *bytes;

  if (print)
    g_object_get (print, "fpi-data", &var, NULL);
  if (var)
    bytes = g_variant_get_data_as_bytes (var);
  else
    bytes = g_bytes_new (NULL, 0);
  g_ptr_array_add (self->match_data, bytes);
}

static void
mafp_verify_ssm_handler (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceMafp8800 *self = FPI_DEVICE_MAFP8800 (dev);
  gboolean is_verify = fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_VERIFY;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case VF_WAIT_CAPTURE:
    case VF_STABLE_CAPTURE:
      if (mafp_check_cancelled (dev, ssm))
        return;
      mafp_run_job (self, ssm, MAFP_JOB_CAPTURE);
      return;

    case VF_WAIT_CHECK:
      if (mafp_wait_finger_check (self, ssm, VF_WAIT_CAPTURE))
        {
          fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_PRESENT,
                                                   FP_FINGER_STATUS_NONE);
          fpi_ssm_next_state_delayed (ssm, 30);
        }
      return;

    case VF_STABLE_CHECK:
      switch (mafp_stable_check (self, ssm, VF_STABLE_CAPTURE))
        {
        case 1:
          fpi_ssm_next_state (ssm);
          break;

        case -1:
          fpi_ssm_jump_to_state (ssm, VF_WAIT_CAPTURE);
          break;
        }
      return;

    case VF_EXTRACT:
      memcpy (self->prev, self->cur, MAFP_PIXELS * sizeof (guint16));
      self->stable_tries = 0;
      self->extract_dest = self->probe;
      mafp_run_job (self, ssm, MAFP_JOB_EXTRACT);
      return;

    case VF_MATCH:
      fp_dbg ("verify: finger covers %d%% of the sensor", self->last_cov);
      if (self->last_cov < MAFP_MIN_COVERAGE)
        {
          GError *retry = fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER);

          if (is_verify)
            fpi_device_verify_report (dev, FPI_MATCH_ERROR, NULL, retry);
          else
            fpi_device_identify_report (dev, NULL, NULL, retry);
          fpi_ssm_mark_completed (ssm);
          return;
        }
      g_clear_pointer (&self->match_data, g_ptr_array_unref);
      self->match_data = g_ptr_array_new_with_free_func ((GDestroyNotify) g_bytes_unref);
      if (is_verify)
        {
          FpPrint *enrolled = NULL;

          fpi_device_get_verify_data (dev, &enrolled);
          mafp_add_print_data (self, enrolled);
        }
      else
        {
          GPtrArray *gallery = NULL;

          fpi_device_get_identify_data (dev, &gallery);
          for (guint i = 0; i < gallery->len; i++)
            mafp_add_print_data (self, g_ptr_array_index (gallery, i));
        }
      mafp_run_job (self, ssm, MAFP_JOB_MATCH);
      return;

    case VF_REPORT:
      if (self->match_found < 0 && self->match_old_tpl)
        {
          fpi_ssm_mark_failed (ssm, fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                                              "fingerprint enrolled with an older "
                                                              "driver version, please enroll again"));
          return;
        }
      if (self->match_found < 0 && ++self->verify_try < mafp_verify_tries)
        {
          fp_dbg ("verify: no match, retrying with a new capture (%d)", self->verify_try);
          fpi_ssm_jump_to_state_delayed (ssm, VF_STABLE_CAPTURE, 80);
          return;
        }
      if (is_verify)
        {
          fpi_device_verify_report (dev, self->match_found >= 0 ? FPI_MATCH_SUCCESS : FPI_MATCH_FAIL,
                                    NULL, NULL);
        }
      else
        {
          GPtrArray *gallery = NULL;
          FpPrint *found = NULL;

          fpi_device_get_identify_data (dev, &gallery);
          if (self->match_found >= 0 && (guint) self->match_found < gallery->len)
            found = g_ptr_array_index (gallery, self->match_found);
          fpi_device_identify_report (dev, found, NULL, NULL);
        }
      fpi_ssm_mark_completed (ssm);
      return;
    }
}

static void
mafp_verify_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NONE,
                                           FP_FINGER_STATUS_NEEDED | FP_FINGER_STATUS_PRESENT);
  if (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_VERIFY)
    fpi_device_verify_complete (dev, error);
  else
    fpi_device_identify_complete (dev, error);
}

static void
mafp_verify (FpDevice *dev)
{
  FPI_DEVICE_MAFP8800 (dev)->verify_try = 0;
  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NEEDED,
                                           FP_FINGER_STATUS_NONE);
  fpi_ssm_start (fpi_ssm_new (dev, mafp_verify_ssm_handler, VF_NSTATES),
                 mafp_verify_done);
}

/* ------------------------------------------------------------------------ */
/* GObject                                                                  */
/* ------------------------------------------------------------------------ */

static const FpIdEntry mafp_id_table[] = {
  { .udev_types = FPI_DEVICE_UDEV_SUBTYPE_SPIDEV,
    .spi_acpi_id = "MAFP8800", .driver_data = 0 },
  { .udev_types = 0 }
};

static void
fpi_device_mafp8800_init (FpiDeviceMafp8800 *self)
{
  self->spi_fd = -1;
}

static void
fpi_device_mafp8800_finalize (GObject *obj)
{
  mafp_release_session (FPI_DEVICE_MAFP8800 (obj));
  G_OBJECT_CLASS (fpi_device_mafp8800_parent_class)->finalize (obj);
}

static void
fpi_device_mafp8800_class_init (FpiDeviceMafp8800Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);

  dev_class->id               = "mafp8800";
  dev_class->full_name        = "Microarray ECS088 Fingerprint Sensor";
  dev_class->type             = FP_DEVICE_TYPE_UDEV;
  dev_class->id_table         = mafp_id_table;
  dev_class->scan_type        = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = MAFP_ENROLL_STAGES;

  dev_class->open     = mafp_open;
  dev_class->close    = mafp_close;
  dev_class->enroll   = mafp_enroll;
  dev_class->verify   = mafp_verify;
  dev_class->identify = mafp_verify;

  G_OBJECT_CLASS (klass)->finalize = fpi_device_mafp8800_finalize;

  fpi_device_class_auto_initialize_features (dev_class);
}
