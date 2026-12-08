/** @file
 * @brief A read only Modbus RTU slave on the secondary serial port
 *
 * Selected with the secondary serial protocol @ref SECONDARY_SERIAL_PROTO_MODBUS.
 * Answers function codes 03 (read holding registers) and 04 (read input
 * registers) addressed to the slave address in the tune. Both read the same map:
 * - Registers 0 to 31: a fixed list of values in plain units. See @ref modbusRegister_t
 * - Registers 1000 onwards: the TunerStudio live data block, 2 bytes per register
 *
 * There are no write functions.
 */
#ifndef COMMS_MODBUS_H
#define COMMS_MODBUS_H

#include <Arduino.h>

constexpr uint8_t  MODBUS_REQUEST_SIZE       = 8U;    /**< Every supported request is: address, function, 2 x 16-bit fields, CRC */
constexpr uint8_t  MODBUS_MAX_REGISTERS      = 29U;   /**< The most registers in 1 request. Keeps a reply within a 64 byte transmit buffer */
constexpr uint8_t  MODBUS_MAX_REPLY_SIZE     = 63U;   /**< address, function, byte count, 29 registers, CRC */
constexpr uint16_t MODBUS_MAP_VERSION        = 1U;    /**< The version of the fixed register list. Increase it if a register's number, meaning or scaling changes */
constexpr uint16_t MODBUS_RAW_BLOCK_START    = 1000U; /**< The first register of the TunerStudio live data block */

/**
 * @brief The fixed register list
 *
 * These numbers are an interface to other devices: never renumber or rescale an entry.
 * New values are added at the end. Any other change needs a new @ref MODBUS_MAP_VERSION
 */
enum modbusRegister_t : uint16_t
{
  MODBUS_REG_MAP_VERSION = 0U,   /**< @ref MODBUS_MAP_VERSION */
  MODBUS_REG_STATUS,             /**< Bit 0 running, 1 cranking, 2 full sync, 3 half sync, 4 any engine protection active, 5 soft limiter active, 6 second spark table in use, 7 hardware test mode */
  MODBUS_REG_PROTECTION,         /**< Bit 0 RPM limit, 1 boost limit, 2 oil pressure, 3 AFR, 4 coolant, 5 I/O pin error */
  MODBUS_REG_RPM,                /**< rpm */
  MODBUS_REG_MAP,                /**< kPa */
  MODBUS_REG_BARO,               /**< kPa */
  MODBUS_REG_COOLANT,            /**< Degrees C, signed */
  MODBUS_REG_IAT,                /**< Degrees C, signed */
  MODBUS_REG_BATTERY,            /**< 0.1V */
  MODBUS_REG_ADVANCE,            /**< Degrees, signed */
  MODBUS_REG_DWELL,              /**< Microseconds */
  MODBUS_REG_SYNC_LOSS,          /**< Count of sync losses */
  MODBUS_REG_SECONDS,            /**< Seconds counter. Wraps at 255, restarts at 0 after a reset */
  MODBUS_REG_LOOPS,              /**< Main loops per second */
  MODBUS_REG_FREE_RAM,           /**< Bytes */
  MODBUS_REG_OUTPUTS,            /**< Programmable output states, 1 bit per rule */
  MODBUS_REG_UPTIME_HIGH,        /**< Seconds since power on, high word. Wraps after 13.6 years */
  MODBUS_REG_UPTIME_LOW,         /**< Seconds since power on, low word */
  MODBUS_REG_RUN_TIME_HIGH,      /**< Seconds the engine has been running, high word. 0 when it is not running */
  MODBUS_REG_RUN_TIME_LOW,       /**< Seconds the engine has been running, low word */
  MODBUS_REG_FRAMES_HEARD,       /**< Frames heard on the bus, for any device. Wraps at 65535 */
  MODBUS_REG_REPLIES_SENT,       /**< Replies sent, exceptions included. Wraps at 65535 */
  MODBUS_REG_EXCEPTIONS_SENT,    /**< Exception replies sent. Wraps at 65535 */
  MODBUS_REG_TPS,                /**< 0.1% */
  MODBUS_REG_O2,                 /**< 0.1 AFR */
  MODBUS_REG_AFR_TARGET,         /**< 0.1 AFR */
  MODBUS_REG_VE,                 /**< % */
  MODBUS_REG_PULSE_WIDTH,        /**< Injector channel 1 pulse width, microseconds */
  MODBUS_REG_FUEL_PRESSURE,      /**< PSI */
  MODBUS_REG_OIL_PRESSURE,       /**< PSI */
  MODBUS_REG_VSS,                /**< km/h */
  MODBUS_REG_GEAR,               /**< Gear number */
  MODBUS_FIXED_REGISTERS         /**< The number of registers in the fixed list */
};

/** @brief Reset the receiver and work out the frame gap from the tune. Call when the port is opened */
void modbusInit(void);

/** @brief Service the secondary serial port. Call on every pass of the main loop when the Modbus protocol is selected */
void modbusPoll(void);

/** @brief The baud rate selected in the tune */
uint32_t modbusBaudRate(void);

/** @brief The serial format (SERIAL_8N1, SERIAL_8E1, SERIAL_8O1 or SERIAL_8N2) selected in the tune */
uint8_t modbusSerialFormat(void);

#endif
