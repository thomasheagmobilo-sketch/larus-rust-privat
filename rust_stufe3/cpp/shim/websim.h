// Gemeinsamer Zustand der Web-Nachbildung (Anfrage, Antwortaufzeichnung, Seiteneffekte).
#pragma once
#include "Arduino.h"
#include <vector>
#include <string>
struct WebSim
{
  // Anfrage
  std::string method, path, host, origin; bool has_origin = false;
  std::vector<std::pair<std::string, std::string>> args;
  // Antwort
  int status = 0; std::string ctype; std::string cl = "auto";
  std::vector<std::pair<std::string, std::string>> headers;
  std::string body; std::vector<size_t> sc; bool stopped = false; bool disconnected = false;
  long cfail = -1; long disc_after = -1; long written = 0; long writes = 0;
  std::vector<std::string> fx;
  // Plattform
  bool sta = false, sta_cfg = false, always_on = false, save_ok = true;
  std::string sta_ssid, ip_sta = "10.1.2.3", ip_ap = "192.168.4.1";
  int ufail = 0; int uwrites = 0;
  void reset () { status = 0; ctype.clear (); cl = "auto"; headers.clear (); body.clear (); sc.clear (); stopped = false; disconnected = false; written = 0; writes = 0; fx.clear (); uwrites = 0; }
};
extern WebSim g_web;
