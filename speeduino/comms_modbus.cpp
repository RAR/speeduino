/** @file
 * @brief A read only Modbus RTU slave on the secondary serial port. See comms_modbus.h
 */
#include "globals.h"
#include "comms_modbus.h"
#include "comms_secondary.h"
#include "logger.h"
#include "unit_testing.h"
#if defined(SD_LOGGING)
#include "SD_logger.h"
static_assert(MODBUS_READABLE_REGISTERS == SD_LOG_NUM_FIELDS, "The readable Modbus block must cover every readable log field");
#endif

static constexpr uint32_t MODBUS_MIN_FRAME_GAP_US = 1750UL; /**< The frame gap used at higher baud rates, from the Modbus serial line specification */
static constexpr uint8_t  MODBUS_FUNCTION_READ_HOLDING   = 3U;
static constexpr uint8_t  MODBUS_FUNCTION_READ_INPUT     = 4U;
static constexpr uint8_t  MODBUS_EXCEPTION_FLAG          = 0x80U; /**< Added to the function code in an exception reply */
static constexpr uint8_t  MODBUS_ILLEGAL_FUNCTION        = 1U;
static constexpr uint8_t  MODBUS_ILLEGAL_DATA_ADDRESS    = 2U;
static constexpr uint8_t  MODBUS_ILLEGAL_DATA_VALUE      = 3U;
static constexpr uint8_t  MODBUS_MAX_SLAVE_ADDRESS       = 247U;
static constexpr uint16_t MODBUS_RAW_REGISTERS           = ((uint16_t)LOG_ENTRY_SIZE + 1U) / 2U; /**< Registers needed to hold the live data block */

TESTABLE_INLINE_STATIC uint16_t modbusCrc16(const uint8_t *data, uint8_t length);
TESTABLE_INLINE_STATIC uint32_t modbusBaudFromCode(uint8_t code);
TESTABLE_INLINE_STATIC uint8_t modbusFormatFromCode(uint8_t code);
TESTABLE_INLINE_STATIC uint32_t modbusFrameGap(uint32_t baud, uint8_t parityCode);
TESTABLE_INLINE_STATIC bool modbusReadRegister(uint16_t address, uint16_t &value);
TESTABLE_INLINE_STATIC uint8_t modbusBuildReply(const uint8_t *request, uint8_t slaveAddress, uint8_t *reply);
static inline uint8_t modbusAppendCrc(uint8_t *frame, uint8_t length);
static inline uint8_t modbusBuildException(const uint8_t *request, uint8_t code, uint8_t *reply);
TESTABLE_INLINE_STATIC void modbusService(Stream &port, uint32_t now, uint32_t frameGap, uint8_t slaveAddress);

static uint8_t  modbusWindow[MODBUS_REQUEST_SIZE]; /**< The last 8 bytes heard */
static uint8_t  modbusByteCount = 0U;              /**< Bytes heard since the last frame gap. Stops counting at 255 */
static uint32_t modbusLastByteTime = 0UL;          /**< micros() when bytes were last read */
static uint32_t modbusFrameGapMicros = MODBUS_MIN_FRAME_GAP_US; /**< The silence that ends a frame */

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

/**
 * @brief Read 1 register of the map
 * @param address The register address, zero based as sent on the line
 * @param value Receives the register's value
 * @return false if there is no register at that address
 */
TESTABLE_INLINE_STATIC bool modbusReadRegister(uint16_t address, uint16_t &value)
{
  bool isValid = false;
  uint16_t firstByte;

  if(address < MODBUS_READABLE_REGISTERS)
  {
    value = (uint16_t)getReadableLogEntry(address);
    isValid = true;
  }
  else if((address >= MODBUS_RAW_BLOCK_START) && ((address - MODBUS_RAW_BLOCK_START) < MODBUS_RAW_REGISTERS))
  {
    firstByte = (address - MODBUS_RAW_BLOCK_START) * 2U;
    value = (uint16_t)((uint16_t)getTSLogEntry(firstByte) << 8U);
    if((firstByte + 1U) < LOG_ENTRY_SIZE) { value |= (uint16_t)getTSLogEntry(firstByte + 1U); }
    isValid = true;
  }
  else
  {
    //No register at this address
  }

  return isValid;
}

/** @brief Append the CRC to a frame, low byte first. @return The new length */
static inline uint8_t modbusAppendCrc(uint8_t *frame, uint8_t length)
{
  uint16_t crc = modbusCrc16(frame, length);

  frame[length] = lowByte(crc);
  frame[length + 1U] = highByte(crc);

  return length + 2U;
}

/** @brief Build an exception reply: address, function + 0x80, code, CRC. @return The reply length */
static inline uint8_t modbusBuildException(const uint8_t *request, uint8_t code, uint8_t *reply)
{
  reply[0] = request[0];
  reply[1] = request[1] | MODBUS_EXCEPTION_FLAG;
  reply[2] = code;

  return modbusAppendCrc(reply, 3U);
}

/**
 * @brief Work out the reply to a request
 *
 * This has no side effects: it does not touch the serial port.
 * @param request The 8 bytes of the request: address, function, start (high, low), quantity (high, low), CRC (low, high)
 * @param slaveAddress This device's address from the tune
 * @param reply Receives the reply. Must have room for MODBUS_MAX_REPLY_SIZE bytes
 * @return The length of the reply. 0 if nothing is to be sent: the request is for another
 * device, is a broadcast, has a bad CRC, or no valid address is set in the tune
 */
TESTABLE_INLINE_STATIC uint8_t modbusBuildReply(const uint8_t *request, uint8_t slaveAddress, uint8_t *reply)
{
  uint8_t length = 0U;
  uint16_t start;
  uint16_t quantity;
  uint16_t value;
  bool isValid = true;

  if((slaveAddress != 0U) && (slaveAddress <= MODBUS_MAX_SLAVE_ADDRESS) && (request[0] == slaveAddress)
    && (modbusCrc16(request, MODBUS_REQUEST_SIZE - 2U) == word(request[7], request[6])))
  {
    start = word(request[2], request[3]);
    quantity = word(request[4], request[5]);

    if((request[1] != MODBUS_FUNCTION_READ_HOLDING) && (request[1] != MODBUS_FUNCTION_READ_INPUT))
    {
      length = modbusBuildException(request, MODBUS_ILLEGAL_FUNCTION, reply);
    }
    else if((quantity == 0U) || (quantity > MODBUS_MAX_REGISTERS))
    {
      length = modbusBuildException(request, MODBUS_ILLEGAL_DATA_VALUE, reply);
    }
    else
    {
      reply[0] = request[0];
      reply[1] = request[1];
      reply[2] = (uint8_t)(quantity * 2U);
      length = 3U;
      for(uint16_t x = 0U; x < quantity; x++)
      {
        //A start address near 65535 must not wrap round to register 0
        if(((uint16_t)(start + x) < start) || (modbusReadRegister(start + x, value) == false)) { isValid = false; }
        else
        {
          reply[length] = highByte(value);
          reply[length + 1U] = lowByte(value);
          length += 2U;
        }
      }
      if(isValid == true) { length = modbusAppendCrc(reply, length); }
      else { length = modbusBuildException(request, MODBUS_ILLEGAL_DATA_ADDRESS, reply); }
    }
  }

  return length;
}

/**
 * @brief Read what has arrived and, once the line has been quiet for a frame gap, answer a request
 *
 * Only the last 8 bytes heard are kept. Every supported request is 8 bytes long, so if
 * a slow main loop misses the gap between another device's reply and the next request,
 * the request is still the last 8 bytes and is still answered.
 * @param port The serial port
 * @param now The current time in microseconds
 * @param frameGap The silence, in microseconds, that ends a frame
 * @param slaveAddress This device's address from the tune
 */
TESTABLE_INLINE_STATIC void modbusService(Stream &port, uint32_t now, uint32_t frameGap, uint8_t slaveAddress)
{
  bool isReceiving = false;
  uint8_t reply[MODBUS_MAX_REPLY_SIZE];
  uint8_t length;

  while(port.available() > 0)
  {
    for(uint8_t x = 0U; x < (MODBUS_REQUEST_SIZE - 1U); x++) { modbusWindow[x] = modbusWindow[x + 1U]; }
    modbusWindow[MODBUS_REQUEST_SIZE - 1U] = (uint8_t)port.read();
    if(modbusByteCount < UINT8_MAX) { modbusByteCount++; }
    isReceiving = true;
  }

  if(isReceiving == true)
  {
    modbusLastByteTime = now;
  }
  else if((modbusByteCount > 0U) && ((now - modbusLastByteTime) >= frameGap))
  {
    if(modbusByteCount >= MODBUS_REQUEST_SIZE)
    {
      length = modbusBuildReply(modbusWindow, slaveAddress, reply);
      if(length > 0U) { (void)port.write(reply, length); }
    }
    modbusByteCount = 0U;
  }
  else
  {
    //Nothing has arrived, or the frame has not ended yet
  }
}

void modbusInit(void)
{
  modbusByteCount = 0U;
  modbusFrameGapMicros = modbusFrameGap(modbusBaudRate(), configPage9.modbusParity);
}

void modbusPoll(void)
{
  modbusService(secondarySerial, micros(), modbusFrameGapMicros, configPage9.modbusAddress);
}
