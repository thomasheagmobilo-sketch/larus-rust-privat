// Referenz: ORIGINAL read_init_file() (Communication/read_configuration_file.cpp) mit dem ORIGINAL Parametertabelle-Code (persistent_data.cpp);
// SD-Datei = Datei auf dem Host (f_gets wie FatFs mit _USE_STRFUNC == 2), EEPROM = Abbildung. Ausgabe: je Schreibzugriff "W id bits", am Ende "RET n".
#include <stdio.h>
#include <string.h>
#include <string>
#include <map>
#include "fatfs.h"
#include "persistent_data.h"
#include "read_configuration_file.h"

static std::string file_content;
static bool file_present = true;
FRESULT f_open(FIL *fp, const char *, uint8_t) { if (!file_present) return FR_NO_FILE; fp->fptr = 0; fp->err = 0; return FR_OK; }
FRESULT f_close(FIL *) { return FR_OK; }
static UINT read_byte(FIL *fp, char *c) { if (fp->fptr >= file_content.size()) return 0; *c = file_content[fp->fptr++]; return 1; }
char *f_gets(char *buff, int len, FIL *fp) {
  int n = 0; char c, *p = buff;
  while (n < len - 1) { if (read_byte(fp, &c) != 1) break; if (c == '\r') continue; *p++ = c; n++; if (c == '\n') break; }
  *p = 0; return n ? buff : 0;
}
static std::map<int, float> eeprom;
bool write_EEPROM_value(EEPROM_PARAMETER_ID id, float value) {
  eeprom[id] = value; uint32_t u; memcpy(&u, &value, 4); printf("W %d %08x\n", (int)id, u); return true;
}
bool read_EEPROM_value(EEPROM_PARAMETER_ID id, float &value) {
  auto it = eeprom.find(id); if (it == eeprom.end()) return true; value = it->second; return false;
}
int main(int, char **argv) {
  FILE *f = fopen(argv[1], "rb"); char b[65536]; size_t n = fread(b, 1, sizeof b, f); fclose(f);
  file_content.assign(b, n);
  bool r = read_init_file("larus_sensor_config.ini");
  printf("RET %d\n", r ? 1 : 0);
}
