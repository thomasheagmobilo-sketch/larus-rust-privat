#include "ff.h"
#include <string.h>
static FATFS fs;
static FIL fil;
/* Logger-Test: mounten, Ordner logger/ pruefen, Datei RSTEST.LRX schreiben (Kopf + n Saetze), zuruecklesen, vergleichen.
   Rueckgabe: 0 = ok, sonst 100*Schritt + FRESULT */
int larus_sd_logtest(unsigned records)
{
  UINT n; FRESULT r; unsigned i;
  static unsigned char rec[16];
  r = f_mount(&fs, "", 1);
  if (r) return 100 + r;
  r = f_open(&fil, "logger/RSTEST.LRX", FA_CREATE_ALWAYS | FA_WRITE | FA_READ);
  if (r) return 200 + r;
  for (i = 0; i < records; i++) {
    memset(rec, (unsigned char)i, sizeof rec);
    rec[0] = 'R'; rec[1] = (unsigned char)(i >> 8); rec[2] = (unsigned char)i;
    r = f_write(&fil, rec, sizeof rec, &n);
    if (r || n != sizeof rec) return 300 + r;
  }
  r = f_sync(&fil);
  if (r) return 400 + r;
  r = f_lseek(&fil, 0);
  if (r) return 500 + r;
  for (i = 0; i < records; i++) {
    r = f_read(&fil, rec, sizeof rec, &n);
    if (r || n != sizeof rec) return 600 + r;
    if (rec[0] != 'R' || rec[1] != (unsigned char)(i >> 8) || rec[2] != (unsigned char)i || rec[5] != (unsigned char)i) return 700;
  }
  r = f_close(&fil);
  if (r) return 800 + r;
  return 0;
}

/* ---- Log-/Berichtsdateien (sdlog.rs) ---- */
static FIL logf;
static int mounted;
static int mount_once(void) { if (mounted) return 0; FRESULT r = f_mount(&fs, "", 1); if (r) return (int)r; mounted = 1; return 0; }
/* Karte abmelden (Fehler, Kartenwechsel): der naechste Zugriff liest das Dateisystem neu; gibt auch die Sperren nicht
   schliessbarer Dateien frei */
void larus_unmount(void) { f_mount(0, "", 0); mounted = 0; }
int larus_log_open(const char *name)
{
  FRESULT r = (FRESULT)mount_once(); if (r) return 100 + r;
  /* wie out_file/flex_file der C++-Firmware: eine vorhandene Datei nie ueberschreiben */
  r = f_open(&logf, name, FA_CREATE_NEW | FA_WRITE);
  return r ? 200 + r : 0;
}
/* 1 = Datei vorhanden (f_stat ok), 0 = nicht vorhanden, sonst negativ */
int larus_exists(const char *name)
{
  FILINFO fi; FRESULT r = (FRESULT)mount_once(); if (r) return -100 - (int)r;
  r = f_stat(name, &fi);
  return r == FR_OK ? 1 : (r == FR_NO_FILE || r == FR_NO_PATH) ? 0 : -200 - (int)r;
}
int larus_log_write(const void *p, unsigned n)
{
  UINT w; FRESULT r = f_write(&logf, p, n, &w);
  return (r || w != n) ? 300 + r : 0;
}
int larus_log_close(void)
{
  FRESULT r = f_sync(&logf); if (r) return 400 + r;
  r = f_close(&logf);
  return r ? 500 + r : 0;
}
int larus_log_sync(void) { FRESULT r = f_sync(&logf); return r ? 400 + r : 0; }
int larus_mkdir(const char *name) { FRESULT r = (FRESULT)mount_once(); if (r) return 100 + r; r = f_mkdir(name); return (r && r != FR_EXIST) ? 200 + r : 0; }
/* ganze Datei in einem Zug (Absturzbericht); append: 0 = neu */
int larus_file_put(const char *name, const void *p, unsigned n)
{
  FIL f; UINT w; FRESULT r = (FRESULT)mount_once(); if (r) return 100 + r;
  r = f_open(&f, name, FA_CREATE_ALWAYS | FA_WRITE); if (r) return 200 + r;
  r = f_write(&f, p, n, &w); if (r || w != n) { f_close(&f); return 300 + r; }
  r = f_close(&f);
  return r ? 500 + r : 0;
}
/* Datei lesen (ini); Rueckgabe: Bytes oder negativ */
int larus_file_get(const char *name, void *p, unsigned max)
{
  FIL f; UINT n; FRESULT r = (FRESULT)mount_once(); if (r) return -100 - (int)r;
  r = f_open(&f, name, FA_READ); if (r) return -200 - (int)r;
  r = f_read(&f, p, max, &n); f_close(&f);
  return r ? -300 - (int)r : (int)n;
}
int larus_file_rename(const char *a, const char *b) { FRESULT r = (FRESULT)mount_once(); if (r) return 100 + r; r = f_rename(a, b); return r ? 200 + r : 0; }

/* ---- ini-Datei zeichenweise (config.rs) ---- */
static FIL inif;
int larus_ini_open(const char *name)
{
  FRESULT r = (FRESULT)mount_once(); if (r) return 100 + r;
  r = f_open(&inif, name, FA_READ);
  return r ? 200 + r : 0;
}
/* Zeichen, -1 = Dateiende, -2 = Lesefehler */
int larus_ini_getc(void)
{
  BYTE b; UINT n;
  if (f_read(&inif, &b, 1, &n)) return -2;
  if (n != 1) return -1;
  return b;
}
void larus_ini_close(void) { f_close(&inif); }
int larus_file_unlink(const char *name) { FRESULT r = f_unlink(name); return (int)r; }
