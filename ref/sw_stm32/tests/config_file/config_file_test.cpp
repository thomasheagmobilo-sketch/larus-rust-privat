// Host test for reading larus_sensor_config.ini
// (Communication/read_configuration_file.cpp).
//
// Builds the real read_init_file() with the real parameter table
// (lib/Persistent_Data/persistent_data.cpp); the file content comes from a
// string and the EEPROM is a map.
//
//   consecutive_lines    every line of a file is applied, also the ones
//                        directly following another parameter line.
//   long_file            a file larger than 1 KB is read completely.
//   long_line            only the start of a very long line counts: a
//                        parameter name at its end is not applied, the next
//                        line is, and a long comment behind a value is fine.
//   horizon_in_one_line  HorizBlockUntil without month and day is ignored
//                        and does not take them from the following lines.
//   crlf                 Windows line ends.
//   read_error           a read error: the file is not reported as used.
//   longer_name          a name that only starts with a parameter name
//                        (find_parameter_from_name() compares prefixes) is
//                        not taken for that parameter.

#include <stdio.h>
#include <string.h>
#include <string>
#include <map>

#include "fatfs.h"
#include "persistent_data.h"
#include "read_configuration_file.h"

// ---- simulated SD card file -------------------------------------------------

static std::string file_content;
static bool file_present;
static uint32_t error_at = UINT32_MAX; // f_read fails at this file position
static int open_files;

FRESULT f_open (FIL *fp, const char *, uint8_t)
{
  if (! file_present)
    return FR_NO_FILE;
  fp->fptr = 0;
  fp->err = 0;
  ++open_files;
  return FR_OK;
}

FRESULT f_close (FIL *)
{
  --open_files;
  return FR_OK;
}

static UINT read_byte (FIL *fp, char *c)
{
  if (fp->fptr >= error_at)
    {
      fp->err = FR_DISK_ERR;
      return 0;
    }
  if (fp->fptr >= file_content.size ())
    return 0;
  *c = file_content[fp->fptr++];
  return 1;
}

char *f_gets (char *buff, int len, FIL *fp)
{
  int n = 0;
  char c, *p = buff;
  while (n < len - 1)
    {
      if (read_byte (fp, &c) != 1)
	break;
      if (c == '\r')
	continue; // _USE_STRFUNC == 2
      *p++ = c;
      n++;
      if (c == '\n')
	break;
    }
  *p = 0;
  return n ? buff : 0;
}

// ---- simulated EEPROM -------------------------------------------------------

static std::map<int, float> eeprom;

static bool eeprom_full;

bool write_EEPROM_value (EEPROM_PARAMETER_ID id, float value)
{
  if (eeprom_full)
    return false;
  eeprom[id] = value;
  return true; // success
}

bool read_EEPROM_value (EEPROM_PARAMETER_ID id, float &value)
{
  auto it = eeprom.find (id);
  if (it == eeprom.end ())
    return true; // missing
  value = it->second;
  return false;
}

// ---- scenarios --------------------------------------------------------------

static int failures;

static void check (bool ok, const std::string &what)
{
  printf ("%s %s\n", ok ? "  ok  " : "  FAIL", what.c_str ());
  if (! ok)
    ++failures;
}

static bool load (const std::string &content)
{
  file_content = content;
  file_present = true;
  error_at = UINT32_MAX;
  eeprom.clear ();
  open_files = 0;
  bool used = read_init_file ("larus_sensor_config.ini");
  check (open_files == 0, "file closed");
  return used;
}

static void check_value (EEPROM_PARAMETER_ID id, float expected)
{
  auto it = eeprom.find (id);
  const persistent_data_t *p = find_parameter_from_ID (id);
  if (it == eeprom.end ())
    {
      check (false, std::string (p->mnemonic) + " not written");
      return;
    }
  char text[80];
  snprintf (text, sizeof text, "%s = %g (expected %g)", p->mnemonic, it->second, expected);
  check (it->second == expected, text);
}

static void check_not_written (EEPROM_PARAMETER_ID id)
{
  const persistent_data_t *p = find_parameter_from_ID (id);
  check (eeprom.find (id) == eeprom.end (), std::string (p->mnemonic) + " not written");
}

static std::string comments (size_t bytes)
{
  std::string text;
  while (text.size () < bytes)
    text += "# a comment line that makes the file longer\n";
  return text;
}

static void consecutive_lines (void)
{
  check (load ("Vario_TC = 3\nWind_TC = 7\n  Mean_Wind_TC=40\nVario_Int_TC = 25"),
	 "file used");
  check_value (VARIO_TC, 3.0f);
  check_value (WIND_TC, 7.0f);
  check_value (MEAN_WIND_TC, 40.0f);
  check_value (VARIO_INT_TC, 25.0f);
}

static void long_file (void)
{
  std::string text = "Vario_TC = 4\n" + comments (3000) + "Wind_TC = 8\n";
  printf ("  file size %zu bytes\n", text.size ());
  check (load (text), "file used");
  check_value (VARIO_TC, 4.0f);
  check_value (WIND_TC, 8.0f);
}

static void long_line (void)
{
  std::string text = "# " + std::string (300, 'x') + "Vario_TC = 9\n"
    + "Wind_TC = 6\n"
    + "Mean_Wind_TC = 33 # " + std::string (300, 'y') + "\n"
    + "Vario_P_TC = 2\n";
  check (load (text), "file used");
  check_not_written (VARIO_TC);
  check_value (WIND_TC, 6.0f);
  check_value (MEAN_WIND_TC, 33.0f);
  check_value (VARIO_P_TC, 2.0f);
}

static void horizon_in_one_line (void)
{
  check (load ("HorizBlockUntil = 2027\nSensTilt_Roll = -5\nSensTilt_Pitch = -7\n"), "file used");
  check_not_written (HORIZON);
  check (eeprom.count (SENS_TILT_ROLL) && eeprom.count (SENS_TILT_PITCH), "tilt angles written");

  check (load ("HorizBlockUntil = 2027-05-07\n"), "file used");
  union { float f; uint32_t u; } value;
  value.f = eeprom.count (HORIZON) ? eeprom[HORIZON] : 0.0f;
  check (value.u == ((2027u << 16) | (5u << 8) | 7u), "HorizBlockUntil = 2027-05-07 written");
}

static void crlf (void)
{
  check (load ("Vario_TC = 3\r\nWind_TC = 7\r\n"), "file used");
  check_value (VARIO_TC, 3.0f);
  check_value (WIND_TC, 7.0f);
}

// Windows editors may put a UTF-8 byte order mark in front of the file
static void byte_order_mark (void)
{
  check (load ("\xef\xbb\xbfVario_TC = 3\r\nWind_TC = 7\r\n"), "file used");
  check_value (VARIO_TC, 3.0f);
  check_value (WIND_TC, 7.0f);
}

static void read_error (void)
{
  file_content = "Vario_TC = 3\n" + comments (2000);
  file_present = true;
  eeprom.clear ();
  open_files = 0;
  error_at = 1000;
  check (! read_init_file ("larus_sensor_config.ini"), "file not used after a read error");
  check (open_files == 0, "file closed");

  file_present = false;
  check (! read_init_file ("larus_sensor_config.ini"), "missing file not used");
  file_present = true;
  error_at = UINT32_MAX;
  file_content = "";
  check (! read_init_file ("larus_sensor_config.ini"), "empty file not used");
}

static void longer_name (void)
{
  check (load ("Vario_TCX = 3\nWind_TC_old = 4\nVario_TC2=5\nWind_TC = 6\n"), "file used");
  check_not_written (VARIO_TC);
  check_value (WIND_TC, 6.0f);
}

// no space left: no reset, and the file is kept for the next start
static void full_eeprom (void)
{
  eeprom_full = true;
  check (! load ("Vario_TC = 3\nWind_TC = 7\n"), "file not used when the EEPROM is full");
  check (! load ("HorizBlockUntil = 2027-1-1\n"), "same for the date");
  eeprom_full = false;
}

int main (int argc, char **argv)
{
  const char *which = argc > 1 ? argv[1] : "all";
  bool all = strcmp (which, "all") == 0;
  struct { const char *name; void (*run) (void); } scenarios[] =
    {
      { "consecutive_lines", consecutive_lines },
      { "long_file", long_file },
      { "long_line", long_line },
      { "horizon_in_one_line", horizon_in_one_line },
      { "crlf", crlf },
      { "byte_order_mark", byte_order_mark },
      { "read_error", read_error },
      { "longer_name", longer_name },
      { "full_eeprom", full_eeprom },
    };
  for (auto &s : scenarios)
    if (all || strcmp (which, s.name) == 0)
      {
	printf ("%s\n", s.name);
	s.run ();
      }
  return failures ? 1 : 0;
}
