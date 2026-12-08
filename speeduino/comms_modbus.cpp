/** @file
 * @brief A read only Modbus RTU slave on the secondary serial port. See comms_modbus.h
 */
#include "globals.h"
#include "comms_modbus.h"
#include "comms_secondary.h"
#include "logger.h"
#include "unit_testing.h"
#include "atomic.h"
#include "scheduler_fuel_controller.h"
#include "src/hal/board_definition.h"
#include "src/controllers/progammableIO/programmableIOControl.h"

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
static inline void modbusLatchTimers(void);
static inline uint16_t modbusStatusBits(const statuses &current);
static inline uint16_t modbusProtectionBits(const statuses &current);
static inline uint16_t modbusReadFixedRegister(uint16_t address, const statuses &current);
TESTABLE_INLINE_STATIC bool modbusReadRegister(uint16_t address, uint16_t &value);
TESTABLE_INLINE_STATIC uint8_t modbusBuildReply(const uint8_t *request, uint8_t slaveAddress, uint8_t *reply);
static inline uint8_t modbusAppendCrc(uint8_t *frame, uint8_t length);
static inline uint8_t modbusBuildException(const uint8_t *request, uint8_t code, uint8_t *reply);
TESTABLE_INLINE_STATIC void modbusService(Stream &port, uint32_t now, uint32_t frameGap, uint8_t slaveAddress);

static uint8_t  modbusWindow[MODBUS_REQUEST_SIZE]; /**< The last 8 bytes heard */
static uint8_t  modbusByteCount = 0U;              /**< Bytes heard since the last frame gap. Stops counting at 255 */
static uint32_t modbusLastByteTime = 0UL;          /**< micros() when bytes were last read */
static uint32_t modbusFrameGapMicros = MODBUS_MIN_FRAME_GAP_US; /**< The silence that ends a frame */
static uint32_t modbusUptimeSeconds = 0UL;         /**< Seconds since power on, latched at the start of a reply so both words agree */
static uint32_t modbusRunSeconds = 0UL;            /**< Seconds the engine has been running, latched likewise */
static uint16_t modbusFramesHeard = 0U;            /**< Frames heard on the bus */
static uint16_t modbusRepliesSent = 0U;            /**< Replies sent, exceptions included */
static uint16_t modbusExceptionsSent = 0U;         /**< Exception replies sent */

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

/** @brief Convert the tune's parity selection to a serial format */
TESTABLE_INLINE_STATIC uint8_t modbusFormatFromCode(uint8_t code)
{
  uint8_t format;

  switch(code)
  {
    case 1U: format = (uint8_t)SERIAL_8E1; break;
    case 2U: format = (uint8_t)SERIAL_8O1; break;
    case 3U: format = (uint8_t)SERIAL_8N2; break;
    default: format = (uint8_t)SERIAL_8N1; break;
  }

  return format;
}

/**
 * @brief The silence, in microseconds, that ends a frame: 3.5 character times, but at least 1750us
 * @param baud The baud rate
 * @param parityCode The tune's parity selection. A character is 10 bits with no parity and 1 stop bit, otherwise 11
 */
TESTABLE_INLINE_STATIC uint32_t modbusFrameGap(uint32_t baud, uint8_t parityCode)
{
  uint32_t bitsPerCharacter = 10UL;
  uint32_t gap;

  if(parityCode != 0U) { bitsPerCharacter = 11UL; }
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
 * @brief Copy the 32-bit timers, so the 2 registers that carry each one come from the same reading
 *
 * The timers are changed in an interrupt, so the copy is made with interrupts off.
 */
static inline void modbusLatchTimers(void)
{
  uint32_t uptimeTenths;
  uint32_t runTenths;

  ATOMIC()
  {
    uptimeTenths = seclx10;
    runTenths = runSecsX10;
  }
  modbusUptimeSeconds = uptimeTenths / 10UL;
  modbusRunSeconds = runTenths / 10UL;
}

/** @brief Build the status register. See @ref MODBUS_REG_STATUS */
static inline uint16_t modbusStatusBits(const statuses &current)
{
  uint16_t bits = 0U;
  const SyncStatus syncStatus = current.decoder.getStatus().syncStatus;

  if(current.rotationStatus == EngineRotationStatus::Running)  { bits |= 0x0001U; }
  if(current.rotationStatus == EngineRotationStatus::Cranking) { bits |= 0x0002U; }
  if(syncStatus == SyncStatus::Full)                           { bits |= 0x0004U; }
  if(syncStatus == SyncStatus::Partial)                        { bits |= 0x0008U; }
  if(current.engineProtect.isActive() == true)                 { bits |= 0x0010U; }
  if(current.softLimitActive == true)                          { bits |= 0x0020U; }
  if(current.secondSparkTableActive == true)                   { bits |= 0x0040U; }
  if(current.isTestModeActive == true)                         { bits |= 0x0080U; }

  return bits;
}

/** @brief Build the engine protection register. See @ref MODBUS_REG_PROTECTION */
static inline uint16_t modbusProtectionBits(const statuses &current)
{
  uint16_t bits = 0U;

  if(current.engineProtect.rpm == true)      { bits |= 0x0001U; }
  if(current.engineProtect.boostCut == true) { bits |= 0x0002U; }
  if(current.engineProtect.oil == true)      { bits |= 0x0004U; }
  if(current.engineProtect.afr == true)      { bits |= 0x0008U; }
  if(current.engineProtect.coolant == true)  { bits |= 0x0010U; }
  if(current.ioError == true)                { bits |= 0x0020U; }

  return bits;
}

/**
 * @brief Read 1 register of the fixed list
 * @param address The register address. Must be less than MODBUS_FIXED_REGISTERS
 * @param current The current status
 */
static inline uint16_t modbusReadFixedRegister(uint16_t address, const statuses &current)
{
  uint16_t value;

  switch(address)
  {
    case MODBUS_REG_MAP_VERSION:   value = MODBUS_MAP_VERSION; break;
    case MODBUS_REG_STATUS:        value = modbusStatusBits(current); break;
    case MODBUS_REG_PROTECTION:    value = modbusProtectionBits(current); break;
    case MODBUS_REG_RPM:           value = current.RPM; break;
    case MODBUS_REG_MAP:           value = current.MAP; break;
    case MODBUS_REG_BARO:          value = current.baro; break;
    case MODBUS_REG_COOLANT:       value = (uint16_t)current.coolant; break;
    case MODBUS_REG_IAT:           value = (uint16_t)current.IAT; break;
    case MODBUS_REG_BATTERY:       value = current.battery10; break;
    case MODBUS_REG_ADVANCE:       value = (uint16_t)(int16_t)current.advance; break;
    case MODBUS_REG_DWELL:         value = current.dwell; break;
    case MODBUS_REG_SYNC_LOSS:     value = current.syncLossCounter; break;
    case MODBUS_REG_SECONDS:       value = current.secl; break;
    case MODBUS_REG_LOOPS:         value = current.loopsPerSecond; break;
    case MODBUS_REG_FREE_RAM:      value = freeRam(); break;
    case MODBUS_REG_OUTPUTS:       value = getProgrammableIOOutputStatus(); break;
    case MODBUS_REG_UPTIME_HIGH:   value = (uint16_t)(modbusUptimeSeconds >> 16U); break;
    case MODBUS_REG_UPTIME_LOW:    value = (uint16_t)(modbusUptimeSeconds & 0xFFFFUL); break;
    case MODBUS_REG_RUN_TIME_HIGH: value = (uint16_t)(modbusRunSeconds >> 16U); break;
    case MODBUS_REG_RUN_TIME_LOW:  value = (uint16_t)(modbusRunSeconds & 0xFFFFUL); break;
    case MODBUS_REG_FRAMES_HEARD:  value = modbusFramesHeard; break;
    case MODBUS_REG_REPLIES_SENT:  value = modbusRepliesSent; break;
    case MODBUS_REG_EXCEPTIONS_SENT: value = modbusExceptionsSent; break;
    case MODBUS_REG_TPS:           value = (uint16_t)current.TPS * 5U; break; //TPS is stored in 0.5% steps
    case MODBUS_REG_O2:            value = current.O2; break;
    case MODBUS_REG_AFR_TARGET:    value = current.afrTarget; break;
    case MODBUS_REG_VE:            value = current.VE; break;
    case MODBUS_REG_PULSE_WIDTH:   value = fuelSchedule1.pw; break;
    case MODBUS_REG_FUEL_PRESSURE: value = current.fuelPressure; break;
    case MODBUS_REG_OIL_PRESSURE:  value = current.oilPressure; break;
    case MODBUS_REG_VSS:           value = current.vss; break;
    case MODBUS_REG_GEAR:          value = current.gear; break;
    default:                       value = 0U; break;
  }

  return value;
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

  if(address < (uint16_t)MODBUS_FIXED_REGISTERS)
  {
    value = modbusReadFixedRegister(address, currentStatus);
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

  if((slaveAddress != 0U) && (slaveAddress <= MODBUS_MAX_SLAVE_ADDRESS) && (request[0] == slaveAddress)
    && (modbusCrc16(request, MODBUS_REQUEST_SIZE - 2U) == word(request[7], request[6])))
  {
    uint16_t start = word(request[2], request[3]);
    uint16_t quantity = word(request[4], request[5]);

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
      uint16_t value = 0U;
      bool isValid = true;

      modbusLatchTimers();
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
    modbusFramesHeard++;
    if(modbusByteCount >= MODBUS_REQUEST_SIZE)
    {
      length = modbusBuildReply(modbusWindow, slaveAddress, reply);
      if(length > 0U)
      {
        (void)port.write(reply, length);
        modbusRepliesSent++;
        if((reply[1] & MODBUS_EXCEPTION_FLAG) != 0U) { modbusExceptionsSent++; }
      }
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
