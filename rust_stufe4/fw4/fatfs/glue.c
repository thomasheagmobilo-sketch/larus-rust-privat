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

/* ---- WLAN-Verbindung (link.rs): hoechstens eine Datei und ein Verzeichnis; Rueckgabe: FRESULT ---- */
static FIL linkf;
static DIR linkd;
int larus_link_open(const char *name, int create)
{
  FRESULT r = (FRESULT)mount_once(); if (r) return r;
  return f_open(&linkf, name, create ? (FA_CREATE_ALWAYS | FA_WRITE | FA_READ) : FA_READ);
}
void larus_link_close(void) { f_close(&linkf); }
unsigned long larus_link_size(void) { return f_size(&linkf); }
int larus_link_seek(unsigned long offset) { return f_lseek(&linkf, offset); }
/* Byte oder negativ */
int larus_link_read(void *p, unsigned n) { UINT got; FRESULT r = f_read(&linkf, p, n, &got); return r ? -(int)r : (int)got; }
int larus_link_write(const void *p, unsigned n) { UINT put; FRESULT r = f_write(&linkf, p, n, &put); return r ? -(int)r : (int)put; }
int larus_link_sync(void) { return f_sync(&linkf); }
int larus_link_stat(const char *name, unsigned char *is_dir)
{
  FILINFO fi; FRESULT r = (FRESULT)mount_once(); if (r) return r;
  r = f_stat(name, &fi);
  if (r == FR_OK) *is_dir = (fi.fattrib & AM_DIR) != 0;
  return r;
}
int larus_link_unlink(const char *name) { FRESULT r = (FRESULT)mount_once(); if (r) return r; return f_unlink(name); }
int larus_link_opendir(const char *name) { FRESULT r = (FRESULT)mount_once(); if (r) return r; return f_opendir(&linkd, name); }
/* Laenge des Namens, -1 = Ende oder Fehler */
int larus_link_readdir(unsigned char *name, unsigned cap, unsigned long *size, unsigned short *date, unsigned short *time,
                       unsigned char *is_dir)
{
  static FILINFO fi;
  unsigned n;
  if (f_readdir(&linkd, &fi) || !fi.fname[0]) return -1;
  for (n = 0; n < cap && fi.fname[n]; n++) name[n] = (unsigned char)fi.fname[n];
  *size = fi.fsize; *date = fi.fdate; *time = fi.ftime; *is_dir = (fi.fattrib & AM_DIR) != 0;
  return (int)n;
}
void larus_link_closedir(void) { f_closedir(&linkd); }
int larus_getfree(unsigned long long *free_bytes, unsigned long long *total_bytes)
{
  DWORD clusters; FATFS *f; FRESULT r = (FRESULT)mount_once(); if (r) return r;
  r = f_getfree("", &clusters, &f);
  if (r) return r;
  unsigned long long per_cluster = (unsigned long long)f->csize * 512u;
#if _MAX_SS != _MIN_SS
  per_cluster = (unsigned long long)f->csize * f->ssize;
#endif
  *free_bytes = clusters * per_cluster;
  *total_bytes = (f->n_fatent - 2) * per_cluster;
  return 0;
}
/* nur abgemeldet aufrufen */
int larus_link_mkfs(void *work, unsigned n) { return f_mkfs("", FM_ANY, 0, work, n); }
int larus_link_mount(void) { FRESULT r = f_mount(&fs, "", 1); mounted = !r; return r; }

/* ---- Firmware-Update beim Start (update.rs), Dateizugriffe ueber larus_link_* ---- */
static DIR findd;
/* 1 = gefunden, 0 = keine weitere, -1 = Fehler */
int larus_update_find(int first, char *name, unsigned cap)
{
  static FILINFO fi;
  FRESULT r = (FRESULT)mount_once(); if (r) return -1;
  r = first ? f_findfirst(&findd, &fi, "", "????*.bin") : f_findnext(&findd, &fi);
  if (r) return -1;
  if (!fi.fname[0]) return 0;
  { unsigned n = 0; while (fi.fname[n]) n++; if (n >= cap) return -1; memcpy(name, fi.fname, n + 1); }
  return 1;
}
void larus_update_find_end(void) { f_closedir(&findd); }
/* set_image_aside */
void larus_update_aside(const char *name)
{
  static char bad[_MAX_LFN + 5];
  unsigned n = 0; while (name[n]) n++;
  if (n + 5 > sizeof bad) return;
  memcpy(bad, name, n); memcpy(bad + n, ".bad", 5);
  (void)f_unlink(bad);
  (void)f_rename(name, bad);
}
