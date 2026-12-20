#pragma once
#include "Arduino.h"
#include "websim.h"
#include <functional>
#include <vector>
enum HTTPMethod { HTTP_GET, HTTP_POST };
enum HTTPUploadStatus { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
#define CONTENT_LENGTH_UNKNOWN ((size_t) -1)
struct HTTPUpload { HTTPUploadStatus status; String filename, name, type; size_t totalSize, currentSize; uint8_t *buf; };
class WiFiClient
{
public:
  size_t write (const uint8_t *d, size_t n);
  bool connected () const;
  void stop ();
  IPAddress remoteIP () const { return IPAddress (); }
  operator bool () const { return true; }
};
class WebServer
{
public:
  typedef std::function<void (void)> THandlerFunction;
  struct Route { std::string path; HTTPMethod m; THandlerFunction h, up; };
  std::vector<Route> routes;
  HTTPUpload up;
  WiFiClient cl;
  WebServer (int) {}
  void collectHeaders (const char **, size_t) {}
  void on (const char *p, HTTPMethod m, THandlerFunction h) { routes.push_back ({p, m, h, nullptr}); }
  void on (const char *p, HTTPMethod m, THandlerFunction h, THandlerFunction u) { routes.push_back ({p, m, h, u}); }
  void begin () {}
  void handleClient () {}
  bool hasArg (const String &n) const { for (auto &a : g_web.args) if (a.first == n.s) return true; return false; }
  String arg (const String &n) const { for (auto &a : g_web.args) if (a.first == n.s) return String (a.second); return String (); }
  String hostHeader () const { return String (g_web.host); }
  bool hasHeader (const String &n) const { return n.s == "Origin" && g_web.has_origin && ! g_web.origin.empty (); }
  String header (const String &n) const { return n.s == "Origin" ? String (g_web.origin) : String (); }
  void sendHeader (const String &k, const String &v) { g_web.headers.push_back ({k.s, v.s}); }
  void setContentLength (size_t n) { g_web.cl = (n == CONTENT_LENGTH_UNKNOWN) ? "unk" : std::to_string (n); }
  void send (int code, const char *ct, const String &c) { g_web.status = code; g_web.ctype = ct; g_web.body += c.s; }
  void send (int code, const char *ct, const char *c) { g_web.status = code; g_web.ctype = ct; g_web.body += c; }
  void send_P (int code, const char *ct, const char *c) { send (code, ct, c); }
  void sendContent (const String &c) { g_web.body += c.s; g_web.sc.push_back (c.s.size ()); ++g_web.writes; }
  WiFiClient &client () { return cl; }
  HTTPUpload &upload () { return up; }
};
