#include "ff.h"
static FATFS fs;
static FIL fil; static BYTE work[2048];
/* Test: mount, optional mkfs, write file with long name, read back */
int larus_fs_test(void)
{
  UINT n; FRESULT r; char buf[32];
  r = f_mount(&fs, "", 1);
  if (r == FR_NO_FILESYSTEM) { r = f_mkfs("", FM_ANY, 0, work, sizeof work); if (r) return 100 + r; r = f_mount(&fs, "", 1); }
  if (r) return 200 + r;
  r = f_open(&fil, "Langer Dateiname fuer Test.txt", FA_CREATE_ALWAYS | FA_WRITE | FA_READ);
  if (r) return 300 + r;
  f_printf(&fil, "hello %d\n", 42);
  f_lseek(&fil, 0);
  f_read(&fil, buf, sizeof buf, &n);
  f_sync(&fil);
  f_close(&fil);
  return (int)n;
}
