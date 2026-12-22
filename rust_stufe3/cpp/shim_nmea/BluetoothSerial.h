#pragma once
#include "Arduino.h"
class BluetoothSerial
{
public:
  bool begin (const char *name);
  void end ();
  bool hasClient ();
  int available ();
  int read ();
  size_t write (const uint8_t *d, size_t n);
};
