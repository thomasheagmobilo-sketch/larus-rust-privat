// Spielt die Folgen aus script.txt (src/tests/diff.rs) durch das originale wlan_link_handler.cpp /
// wlan_link_protocol.cpp / CAN_bridge.cpp und schreibt die Antworten; je Folge ein eigener Prozess.
// (Nach dem Muster von tests/wlan_link der Larus-Firmware, Dr. Klaus Schaefer, GPL-3.0.)
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include "firmware_stubs.h"
#include "fatfs_access.h"
#include "wlan_link_protocol.h"

void ref_capture (unsigned id, unsigned seed, unsigned flags);
void ref_bus_mode (unsigned mode);
std::string ref_take_sent (void);

bool logging_active, logging_paused_by_user, logging_force_start, logging_stopped_sd_full,
  logger_directory_created, sd_card_mounted = true, crashfile, host_airborne;
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_rx, hdma_spi2_tx;

static void (*handler_task) (void *), (*prefetch_task) (void *);
void host_register_task (const char *name, void (*code) (void *))
{
  (strcmp (name, "WLAN_LINK") ? prefetch_task : handler_task) = code;
}

// --- die Karte --------------------------------------------------------------
typedef std::vector<uint8_t> bytes;
static std::map<std::string, bytes> files;
static std::set<std::string> directories = { "logger" };
static bool locked, busy, sync_fails, open_denied, mkfs_fails, mount_fails, no_room;
static size_t capacity = 1 << 20;

bool fatfs_lock (unsigned) { if (locked || busy) return false; return locked = true; }
void fatfs_unlock (void) { assert (locked); locked = false; }
bool sd_card_has_room_for_logging (void) { return ! no_room; }

static std::string &name_of (FIL *f) { return *(std::string *) f->file; }
FRESULT f_open (FIL *f, const char *name, uint8_t mode)
{
  if (mode & FA_CREATE_ALWAYS)
    {
      if (open_denied)
	return FR_DENIED;
      files[name].clear ();
    }
  if (! files.count (name))
    return FR_NO_FILE;
  f->file = new std::string (name);
  f->pos = 0;
  return FR_OK;
}
FRESULT f_close (FIL *) { return FR_OK; }
FRESULT f_read (FIL *f, void *to, UINT size, UINT *done)
{
  *done = 0;
  if (! files.count (name_of (f)))
    return FR_DISK_ERR;
  bytes &b = files[name_of (f)];
  *done = f->pos >= b.size () ? 0 : (UINT) (b.size () - f->pos < size ? b.size () - f->pos : size);
  if (*done)
    memcpy (to, b.data () + f->pos, *done);
  f->pos += *done;
  return FR_OK;
}
FRESULT f_write (FIL *f, const void *from, UINT size, UINT *done)
{
  *done = 0;
  if (! files.count (name_of (f)))
    return FR_DISK_ERR;
  bytes &b = files[name_of (f)];
  size_t room = f->pos >= capacity ? 0 : capacity - f->pos;
  UINT n = size < room ? size : (UINT) room;
  if (n)
    {
      if (b.size () < f->pos + n)
	b.resize (f->pos + n);
      memcpy (b.data () + f->pos, from, n);
    }
  f->pos += n;
  *done = n;
  return FR_OK;
}
FRESULT f_lseek (FIL *f, FSIZE_t pos) { f->pos = pos; return FR_OK; }
FRESULT f_sync (FIL *) { return sync_fails ? FR_DISK_ERR : FR_OK; }
FSIZE_t f_size (FIL *f) { return files[name_of (f)].size (); }
FRESULT f_unlink (const char *name) { return (files.erase (name) || directories.erase (name)) ? FR_OK : FR_NO_FILE; }
FRESULT f_stat (const char *name, FILINFO *info)
{
  info->fattrib = directories.count (name) ? AM_DIR : 0;
  return (files.count (name) || directories.count (name)) ? FR_OK : FR_NO_FILE;
}
FRESULT f_opendir (DIR *d, const char *path)
{
  if (strcmp (path, "/") && ! directories.count (path))
    return FR_NO_FILE;
  strcpy (d->prefix, strcmp (path, "/") ? "logger/" : "");
  d->last[0] = 0;
  return FR_OK;
}
FRESULT f_closedir (DIR *) { return FR_OK; }
FRESULT f_readdir (DIR *d, FILINFO *info)
{
  std::set<std::string> all = directories;
  for (auto &f : files)
    all.insert (f.first);
  info->fname[0] = 0;
  size_t p = strlen (d->prefix);
  for (const std::string &k : all)
    {
      if (k.compare (0, p, d->prefix) || k.find ('/', p) != std::string::npos || ! (k.substr (p) > std::string (d->last)))
	continue;
      strcpy (info->fname, k.c_str () + p);
      strcpy (d->last, info->fname);
      info->fattrib = directories.count (k) ? AM_DIR : 0;
      info->fsize = files.count (k) ? files[k].size () : 0;
      info->fdate = (uint16_t) (0x5000 + strlen (info->fname));
      info->ftime = (uint16_t) (0x6000 + (uint8_t) info->fname[0]);
      break;
    }
  return FR_OK;
}
FRESULT f_getfree (const char *, DWORD *n, FATFS **fs)
{
  SDFatFS.csize = 64, SDFatFS.ssize = 512, SDFatFS.n_fatent = 5002;
  *n = 1000, *fs = &SDFatFS;
  return FR_OK;
}
FRESULT f_mount (FATFS *fs, const char *, uint8_t) { return fs && mount_fails ? FR_DISK_ERR : FR_OK; }
FRESULT f_mkfs (const char *, uint8_t, DWORD, void *, UINT)
{
  if (mkfs_fails)
    return FR_DISK_ERR;
  files.clear ();
  directories.clear ();
  return FR_OK;
}
FRESULT f_mkdir (const char *name) { return directories.insert (name).second ? FR_OK : FR_EXIST; }

static unsigned mic_state, mic_available, mic_seed;
int microphone_get_state (void) { return mic_state; }
bool microphone_get_latest (microphone_record_t &r)
{
  if (! mic_available)
    return false;
  float v = (float) mic_seed * 0.25f - 90.0f;
  r.record_count = mic_seed, r.ENL = mic_seed % 1000, r.status = mic_seed << 16;
  r.ENL_band_dBFS = v, r.broadband_dBFS = v + 1.0f, r.peak_dBFS = v + 2.0f;
  for (unsigned i = 0; i < MIC_BANDS; ++i)
    r.band_dBFS[i] = v + 3.0f + (float) i;
  return true;
}

// --- der ESP32 --------------------------------------------------------------
static std::vector<std::string> lines; // eine Folge
static size_t next_line;
static uint8_t *rx_target, *tx_source;
static uint16_t rx_size, tx_size;
static bytes payload;
static bool payload_due, answer_missing;

static bytes unhex (const std::string &s)
{
  bytes b;
  if (s != "-")
    for (size_t i = 0; i + 1 < s.size (); i += 2)
      b.push_back ((uint8_t) strtoul (s.substr (i, 2).c_str (), 0, 16));
  return b;
}
static std::string hex (const uint8_t *p, size_t n)
{
  static const char *d = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; ++i)
    s += d[p[i] >> 4], s += d[p[i] & 15];
  return n ? s : "-";
}

static void finish (void)
{
  if (answer_missing)
    printf ("-\n%s", ref_take_sent ().c_str ());
  answer_missing = false;
}
static void dump_and_exit (void)
{
  for (auto &f : files)
    {
      bytes b = f.second;
      b.resize ((b.size () + 3) & ~(size_t) 3);
      printf ("file %s %zu %08x\n", hex ((const uint8_t *) f.first.data (), f.first.size ()).c_str (), f.second.size (),
	      wlan_link_crc32_update (wlan_link_crc32_init (), b.data (), b.size ()));
    }
  for (auto &d : directories)
    printf ("dir %s\n", hex ((const uint8_t *) d.data (), d.size ()).c_str ());
  printf ("end locked %d paused %d force %d full %d made %d\n", locked, logging_paused_by_user, logging_force_start,
	  logging_stopped_sd_full, logger_directory_created);
  fflush (stdout);
  _exit (0);
}

static void event (const std::string &line)
{
  std::istringstream in (line.substr (2));
  std::string a;
  unsigned x = 0, y = 0, z = 0;
  switch (line[0])
    {
    case 'S':
      {
	in >> a >> x;
	if (a == "airborne") host_airborne = x;
	else if (a == "logging") logging_active = x;
	else if (a == "paused") logging_paused_by_user = x;
	else if (a == "full") logging_stopped_sd_full = x;
	else if (a == "mounted") sd_card_mounted = x;
	else if (a == "busy") busy = x;
	else if (a == "syncfail") sync_fails = x;
	else if (a == "denied") open_denied = x;
	else if (a == "mkfsfail") mkfs_fails = x;
	else if (a == "mountfail") mount_fails = x;
	else if (a == "noroom") no_room = x;
	else if (a == "cap") capacity = x;
	else abort ();
      }
      break;
    case 'W':
      {
	in >> a >> x >> y;
	bytes b (x);
	for (unsigned i = 0; i < x; ++i)
	  b[i] = (uint8_t) (i * y);
	files[a] = b;
      }
      break;
    case 'D': in >> a; files.erase (a); break;
    case 'C': in >> x >> y >> z; ref_capture (x, y, z); break;
    case 'B': in >> x; ref_bus_mode (x); break;
    case 'M': in >> mic_state >> mic_available >> mic_seed; break;
    default: abort ();
    }
}

HAL_StatusTypeDef HAL_SPI_Receive_DMA (SPI_HandleTypeDef *, uint8_t *data, uint16_t size)
{
  rx_target = data; rx_size = size; tx_source = 0;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA (SPI_HandleTypeDef *, uint8_t *tx, uint8_t *, uint16_t size)
{
  tx_source = tx; tx_size = size;
  return HAL_OK;
}

BaseType_t xTaskNotifyWait (uint32_t, uint32_t, uint32_t *value, TickType_t ticks)
{
  *value = WLAN_LINK_SPI2_NOTIFY_FULL_COMPLETE;
  if (tx_source)
    {
      printf ("R %s\n%s", hex (tx_source, tx_size).c_str (), ref_take_sent ().c_str ());
      answer_missing = false;
      tx_source = 0;
      sim::block (1);
      return pdTRUE;
    }
  if (payload_due)
    {
      assert (rx_size == payload.size ());
      memcpy (rx_target, payload.data (), rx_size);
      payload_due = false;
      return pdTRUE;
    }
  finish ();
  sim::block (1); // das Vorauslesen laeuft
  for (size_t i = next_line; i < lines.size (); ++i)
    if (lines[i][0] == 'F')
      {
	std::istringstream in (lines[i].substr (2));
	uint64_t at;
	std::string header, data;
	in >> at >> header >> data;
	if (at > sim::now + ticks - 1)
	  {
	    sim::block (ticks - 1);
	    return pdFALSE;
	  }
	if (at > sim::now)
	  sim::block (at - sim::now);
	while (next_line < i)
	  event (lines[next_line++]);
	++next_line;
	bytes h = unhex (header);
	memcpy (rx_target, h.data (), 16);
	payload = unhex (data);
	payload_due = ! payload.empty ();
	answer_missing = true;
	return pdTRUE;
      }
  while (next_line < lines.size ())
    event (lines[next_line++]);
  dump_and_exit ();
  return pdFALSE;
}

void reset_by_watchdog (const char *)
{
  printf ("REBOOT\n");
  dump_and_exit ();
}

static void run (const std::string &name)
{
  fflush (stdout);
  pid_t child = fork ();
  if (child == 0)
    {
      alarm (20);
      printf ("%s\n", name.c_str ());
      coordinates = { 26, 12, 26, 13, 14, 15 };
      sim::add (handler_task);
      sim::add (prefetch_task);
      sim::run (~0ull - 1);
      printf ("HANG\n");
      fflush (stdout);
      _exit (1);
    }
  int status = 0;
  waitpid (child, &status, 0);
  if (! WIFEXITED (status) || WEXITSTATUS (status))
    printf ("CRASH %s\n", name.c_str ());
}

int main (int argc, char **argv)
{
  std::ifstream script (argv[1]);
  std::string line, name;
  while (std::getline (script, line))
    if (line[0] == 'N')
      {
	if (! name.empty ())
	  run (name);
	name = line;
	lines.clear ();
      }
    else
      lines.push_back (line);
  run (name);
  return 0;
}
