/** @file
 * @brief A read only Modbus RTU slave on the secondary serial port. See comms_modbus.h
 */
#include "globals.h"
#include "comms_modbus.h"
#include "comms_secondary.h"
#include "logger.h"
#include "unit_testing.h"

static constexpr uint32_t MODBUS_MIN_FRAME_GAP_US = 1750UL; /**< The frame gap used at higher baud rates, from the Modbus serial line specification */

TESTABLE_INLINE_STATIC uint16_t modbusCrc16(const uint8_t *data, uint8_t length);
TESTABLE_INLINE_STATIC uint32_t modbusBaudFromCode(uint8_t code);
TESTABLE_INLINE_STATIC uint8_t modbusFormatFromCode(uint8_t code);
TESTABLE_INLINE_STATIC uint32_t modbusFrameGap(uint32_t baud, uint8_t parityCode);

/**
 * @brief The Modbus CRC-16 (polynomial 0xA001 reflected, initial value 0xFFFF)
 *
 * Bit by bit rather than table driven: frames are short and flash is scarce.
 * @return The CRC. On the line the low byte is sent first.
 */
TESTABLE_INLINE_STATIC uint16_t modbusCrc16(const uint8_t *data, uint8_t length)
{
  uint16_t crc = 0xFFFFU;

  for(uint8_t x = 0U; x < length; x++)
  {
    crc ^= (uint16_t)data[x];
    for(uint8_t y = 0U; y < 8U; y++)
    {
      if((crc & 0x0001U) != 0U) { crc = (crc >> 1U) ^ 0xA001U; }
      else { crc = crc >> 1U; }
    }
  }

  return crc;
}

/** @brief Convert the tune's baud selection to a baud rate. Invalid selections give 9600 */
TESTABLE_INLINE_STATIC uint32_t modbusBaudFromCode(uint8_t code)
{
  uint32_t baud;

  switch(code)
  {
    case 1U: baud = 19200UL; break;
    case 2U: baud = 38400UL; break;
    case 3U: baud = 57600UL; break;
    case 4U: baud = 115200UL; break;
    default: baud = 9600UL; break;
  }

  return baud;
}

/** @brief Convert the tune's parity selection to a serial format. Invalid selections give no parity */
TESTABLE_INLINE_STATIC uint8_t modbusFormatFromCode(uint8_t code)
{
  uint8_t format;

  switch(code)
  {
    case 1U: format = (uint8_t)SERIAL_8E1; break;
    case 2U: format = (uint8_t)SERIAL_8O1; break;
    default: format = (uint8_t)SERIAL_8N1; break;
  }

  return format;
}

/**
 * @brief The silence, in microseconds, that ends a frame: 3.5 character times, but at least 1750us
 * @param baud The baud rate
 * @param parityCode The tune's parity selection. A character is 11 bits with parity and 10 without
 */
TESTABLE_INLINE_STATIC uint32_t modbusFrameGap(uint32_t baud, uint8_t parityCode)
{
  uint32_t bitsPerCharacter = 10UL;
  uint32_t gap;

  if((parityCode == 1U) || (parityCode == 2U)) { bitsPerCharacter = 11UL; }
  gap = (3500000UL * bitsPerCharacter) / baud;
  if(gap < MODBUS_MIN_FRAME_GAP_US) { gap = MODBUS_MIN_FRAME_GAP_US; }

  return gap;
}

uint32_t modbusBaudRate(void)
{
  return modbusBaudFromCode(configPage9.modbusBaud);
}

uint8_t modbusSerialFormat(void)
{
  return modbusFormatFromCode(configPage9.modbusParity);
}
