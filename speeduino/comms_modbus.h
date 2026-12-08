/** @file
 * @brief A read only Modbus RTU slave on the secondary serial port
 *
 * Selected with the secondary serial protocol @ref SECONDARY_SERIAL_PROTO_MODBUS.
 * Answers function codes 03 (read holding registers) and 04 (read input
 * registers) addressed to the slave address in the tune. Both read the same map:
 * - Registers 0 onwards: the readable log values. Register n is getReadableLogEntry(n)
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
constexpr uint16_t MODBUS_READABLE_REGISTERS = 99U;   /**< The number of readable log values. Matches SD_LOG_NUM_FIELDS */
constexpr uint16_t MODBUS_RAW_BLOCK_START    = 1000U; /**< The first register of the TunerStudio live data block */

/** @brief Reset the receiver and work out the frame gap from the tune. Call when the port is opened */
void modbusInit(void);

/** @brief Service the secondary serial port. Call on every pass of the main loop when the Modbus protocol is selected */
void modbusPoll(void);

/** @brief The baud rate selected in the tune */
uint32_t modbusBaudRate(void);

/** @brief The serial format (SERIAL_8N1, SERIAL_8E1 or SERIAL_8O1) selected in the tune */
uint8_t modbusSerialFormat(void);

#endif
