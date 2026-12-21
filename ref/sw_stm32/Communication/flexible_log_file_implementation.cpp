#include "flexible_file_format.h"
#include <flexible_log_file_implementation.h>
#include "CRC16.h"
#include "my_assert.h"
#include "common.h"
#include "system_configuration.h"
#include "signal_flight_event.h"

bool flexible_log_file_implementation_t::open (char *file_name)
{
  FRESULT fresult;
  fresult = f_open (&out_file, (const TCHAR*)file_name, FA_CREATE_ALWAYS | FA_WRITE);
  if( fresult == FR_OK)
    {
      write_pointer = buffer;
      status = FILLING_LOW;
      overrun = false;
      file_is_open = true; // last: the communicator task may append right away
      return true;
    }
  return false;
}

bool flexible_log_file_implementation_t::close( void)
{
  file_is_open = false;
  if( status == 0) // not open (or closed already): without a half being filled the sizes below are meaningless
    return true;
  UINT writtenBytes = 0;

  // A half that was completed but not yet written by flush_buffer() (the card
  // was busy, e.g. in f_sync, when the logger decided to close the file) is
  // older than the half being filled: write it first, in this order.
  if( status & WRITING_LOW)
    f_write( &out_file, (const char *)buffer, (second_part - buffer) * sizeof( uint32_t), &writtenBytes);
  else if( status & WRITING_HIGH)
    f_write( &out_file, (const char *)second_part, (buffer_end - second_part) * sizeof( uint32_t), &writtenBytes);

  if( status & FILLING_LOW)
    f_write( &out_file, (const char *)flexible_log_file_t::buffer, (flexible_log_file_t::write_pointer - flexible_log_file_t::buffer) * sizeof( uint32_t), &writtenBytes);
  else
    f_write( &out_file, (const char *)second_part, (flexible_log_file_t::write_pointer - second_part) * sizeof( uint32_t), &writtenBytes);

  f_close ( &out_file);

  status = 0;
  return true;
}

bool flexible_log_file_implementation_t::sync_file (void)
{
  FRESULT fresult;
  HAL_GPIO_WritePin (LED_STATUS1_GPIO_Port, LED_STATUS2_Pin, GPIO_PIN_SET);
  fresult = f_sync (&out_file);
  HAL_GPIO_WritePin (LED_STATUS1_GPIO_Port, LED_STATUS2_Pin, GPIO_PIN_RESET);
  return (fresult == FR_OK);
}

bool flexible_log_file_implementation_t::flush_buffer( void)
{
  UINT written_bytes = 0;
  FRESULT fresult;

#if MEASURE_WRITE_TIME
  uint64_t time;
  extern uint64_t getTime_usec(void);
  #endif

  unsigned size_bytes = (second_part - buffer) * sizeof( uint32_t);

  if( status & WRITING_LOW)
    {
      ASSERT( not( status & FILLING_LOW));

      HAL_GPIO_WritePin (LED_STATUS1_GPIO_Port, LED_STATUS2_Pin, GPIO_PIN_SET);

#if MEASURE_WRITE_TIME
      time = getTime_usec();
#endif

      fresult = f_write( &out_file, (const char *)buffer, size_bytes, &written_bytes);

#if MEASURE_WRITE_TIME
      time = getTime_usec() - time;
      signal_logger_event( DEBUGGER_DATA | time);
#endif
      HAL_GPIO_WritePin (LED_STATUS1_GPIO_Port, LED_STATUS2_Pin, GPIO_PIN_RESET);

#if 0 // debug version
      ASSERT(( fresult == FR_OK) && (written_bytes == size_bytes));
#else
      if( not (( fresult == FR_OK) && (written_bytes == size_bytes)))
	block_input();
#endif

#if ANALYZE_WRITE_PERFORMANCE // using debugger
      if( (write_pointer - second_part) > used_size)
	{
	  used_size = write_pointer - second_part;
	  signal_logger_event( DEBUGGER_DATA | (used_size << 8));
	}

#endif
    }
  else if( ( status & WRITING_HIGH))
    {
      ASSERT( not( status & FILLING_HIGH));

      HAL_GPIO_WritePin (LED_STATUS1_GPIO_Port, LED_STATUS2_Pin, GPIO_PIN_SET);
      fresult = f_write( &out_file, (const char *)second_part, size_bytes, &written_bytes);
      HAL_GPIO_WritePin (LED_STATUS1_GPIO_Port, LED_STATUS2_Pin, GPIO_PIN_RESET);

#if 0 // debug version
      ASSERT(( fresult == FR_OK) && (written_bytes == size_bytes));
#else
      if( not (( fresult == FR_OK) && (written_bytes == size_bytes)))
	block_input();
#endif

#if ANALYZE_WRITE_PERFORMANCE
      if( (write_pointer - buffer) > used_size)
	{
	  used_size = write_pointer - buffer;
	  signal_logger_event( DEBUGGER_DATA | (used_size << 8));
	}
#endif
    }
  else
    {
      // Nothing to write: the notification was stale (it stayed pending when
      // the previous file was closed). That is no card failure, and treating it
      // as one stopped logging until the next power cycle.
      status &= ~(WRITING_LOW | WRITING_HIGH);
      return true;
    }

  status &= ~(WRITING_LOW | WRITING_HIGH);

  return ( size_bytes == written_bytes);
}

bool flexible_log_file_implementation_t::write_block (uint32_t *p_data,
						 uint32_t size_words)
{
  bool need_to_signal = false;

  if (overrun) // the rest of a record after an overrun
    return false;

  while (size_words--)
    {

      *write_pointer++ = *p_data++;

      // The half to be filled next must have been written to the SD card.
      // If not, the card is too slow (a latency peak): block the input
      // instead of an ASSERT, which used to reset the sensor in flight.
      // write_pointer stays at the end of the full half, close() writes it
      // after the pending half, the logger then starts a new file.
      if (write_pointer >= buffer_end)
	{
	  if (status & WRITING_LOW)
	    {
	      handle_overrun ();
	      break;
	    }

	  write_pointer = buffer;

	  status &= ~FILLING_HIGH;
	  status |= FILLING_LOW;
	  status |= WRITING_HIGH;

	  need_to_signal = true;
	}
      else if (write_pointer == second_part)
	{
	  if (status & WRITING_HIGH)
	    {
	      handle_overrun ();
	      break;
	    }

	  status &= ~FILLING_LOW;
	  status |= FILLING_HIGH;
	  status |= WRITING_LOW;

	  need_to_signal = true;

	}
    }

  if (need_to_signal)
    signal ();

  return not overrun;
}

void flexible_log_file_implementation_t::handle_overrun (void)
{
  overrun = true;
  ++overrun_count;
  block_input ();
}
