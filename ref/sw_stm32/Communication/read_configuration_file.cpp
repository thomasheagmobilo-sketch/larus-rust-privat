/**
 * @file 	read_configuration_file.cpp
 * @brief 	individual sensor configuration read routines
 * @author: 	Klaus Schaefer
 * @copyright 	Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 	This project is released under the GNU Public License GPL-3.0

    <Larus Flight Sensor Firmware>

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.

 **************************************************************************/

#include "system_configuration.h"
#include "main.h"
#include "FreeRTOS_wrapper.h"
#include "fatfs.h"
#include "common.h"
#include "ascii_support.h"
#include "embedded_memory.h"
#include "embedded_math.h"
#include "read_configuration_file.h"
#include "persistent_data.h"
#include "stdlib.h"

#define TEST_MODULE 0

#define LINELEN 50

bool is_white( char c)
{
  return( (c == ' ') || ( c == '\t'));
}

bool is_number_start( char c)
{
  return (( c >= '0') && ( c <='9')) || ( c =='-') || ( c =='+');
}

//! Reads a text file line by line. Each line is returned zero-terminated,
//! so a parser can never run into the next line. Only the first
//! LINE_BUFLEN-2 characters of a line are returned, the rest of a longer
//! line is skipped (comments only, a parameter line is much shorter).
//! There is no limit on the file size.
class ASCII_file_reader
{
  enum { LINE_BUFLEN = 128};
public:
  ASCII_file_reader( char * filename)
    : is_open( false),
      line_pending( false)
  {
    FRESULT fresult;
    fresult = f_open(&infile, filename, FA_READ);
    if( fresult != FR_OK)
      return;

    is_open = true;
    line_pending = fetch_line();
  }

  ~ASCII_file_reader( void)
  {
    if( is_open)
      f_close( &infile);
  }

  // return true if next line read, false if EOF
  bool read_line( char * &target)
  {
    if( ! line_pending && ! fetch_line())
      return false;
    line_pending = false;
    target = line;
    return true;
  }
  bool is_eof( void) // before the first read_line(): file missing or empty
  {
    return ! line_pending;
  }
  bool read_error( void)
  {
    return is_open && (f_error( &infile) != 0);
  }
private:
  bool fetch_line( void)
  {
    if( f_gets( line, LINE_BUFLEN, &infile) == 0)
      return false;

    if( ! ends_with_newline( line))
      {
	char rest[16]; // skip the rest of a line too long for the buffer
	while( (f_gets( rest, sizeof( rest), &infile) != 0) && ! ends_with_newline( rest))
	  ;
      }
    return true;
  }
  static bool ends_with_newline( const char * text)
  {
    size_t length = strlen( text);
    return (length == 0) || (text[length-1] == '\n'); // empty: a NUL byte, not a long line
  }
  FIL infile;
  char line[LINE_BUFLEN];
  bool is_open;
  bool line_pending;
};

bool read_init_file( const char * filename)
{
  ASCII_file_reader file_reader((char *)filename);
  if( file_reader.is_eof())
    return false;

  char *position;

  // get all readable configuration lines and program data into EEPROM
  bool write_failed = false;
  while( file_reader.read_line( position))
    {
      // skip a UTF-8 byte order mark, some Windows editors write it in front
      if( strncmp( position, "\xef\xbb\xbf", 3) == 0)
	position += 3;

      // skip blanks and tabs
      while( is_white( *position))
	++position;

      const persistent_data_t *persistent_parameter = find_parameter_from_name( position);

      if( persistent_parameter == 0) // unable to find parameter name
	continue;

      position += strlen( persistent_parameter->mnemonic);

      // skip blanks and tabs
      while( is_white( *position))
	++position;

      // be sure we have a '='
      if( *position != '=')
	continue; // try next line

      ++position;

      // skip blanks and tabs
	while( is_white( *position))
	  ++position;

      if( ! is_number_start( *position))
	continue; // found some form of garbage

      if( persistent_parameter->id == HORIZON)
	{
	  unsigned year = atoi( position);
	  if(( year < 2000) or (year > 2100))
	    continue;

	  position = strchr( position, '-');
	  if( position ==  0)
	    continue;

	  ++position;

	  unsigned month = atoi( position);
	  if( month > 12)
	    continue;

	  position = strchr( position, '-');
	  if( position ==  0)
	    continue;

	  ++position;

	  unsigned day = atoi( position);
	  if( day > 31)
	    continue;

	  union { float32_t f; uint32_t u;} new_value;
	  new_value.u =  (year << 16) + (month << 8) + day;

	  union { float32_t f; uint32_t u;} old_value;
	  bool fail = read_EEPROM_value( HORIZON, old_value.f);
	  if( (not fail) && (old_value.u > new_value.u)) // never accept earlier date
	    continue;

	  if( not write_EEPROM_value( persistent_parameter->id, new_value.f))
	    {
	      write_failed = true;
	      break;
	    }
	}
      else
	{
	  float value = my_atof( position);

	  if( ! __builtin_isfinite( value))
	    continue; // e.g. "1e39"


	  if( persistent_parameter->is_an_angle)
	    {
	      value *= M_PI_F / 180.0;
	      // map angle range, without a loop that never ends for huge values
	      value = remainderf( value, M_PI_F * 2.0f);
	    }

	  if( not write_EEPROM_value( persistent_parameter->id, value))
	    {
	      write_failed = true;
	      break;
	    }
	}
    }

  // a read error: don't report the file as used, it is read again next boot.
  // The same if the EEPROM page is full (no reset: that repeated at every
  // start); the next start swaps the page.
  return ! write_failed && ! file_reader.read_error();
}
