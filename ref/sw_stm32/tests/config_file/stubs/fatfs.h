// Host stub: the FatFs calls read_configuration_file.cpp makes. The file
// content comes from config_file_test.cpp; f_gets() mirrors FatFs R0.12
// with _USE_STRFUNC == 2 (Middlewares/Third_Party/FatFs/src/ff.c).
#pragma once
#include <stdint.h>
typedef unsigned UINT;
typedef enum { FR_OK = 0, FR_DISK_ERR, FR_NO_FILE = 4 } FRESULT;
typedef struct { uint32_t fptr; uint8_t err; } FIL;
#define FA_READ 0x01
#define f_error(fp) ((fp)->err)
FRESULT f_open (FIL *, const char *, uint8_t);
FRESULT f_close (FIL *);
char *f_gets (char *, int, FIL *);
