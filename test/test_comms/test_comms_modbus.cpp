#include "../test_utils.h"
#include "globals.h"
#include "comms_secondary.h"
#include "comms_modbus.h"
#include "logger.h"
#include "decoder_builder.h"
#include "scheduler_fuel_controller.h"
#include "src/controllers/progammableIO/programmableIOControl.h"
#include "src/hal/board_definition.h"
#include "test_stream.h"

extern uint16_t modbusCrc16(const uint8_t *data, uint8_t length);
extern uint32_t modbusBaudFromCode(uint8_t code);
extern uint8_t modbusFormatFromCode(uint8_t code);
extern uint32_t modbusFrameGap(uint32_t baud, uint8_t parityCode);

extern bool modbusReadRegister(uint16_t address, uint16_t &value);
extern uint8_t modbusBuildReply(const uint8_t *request, uint8_t slaveAddress, uint8_t *reply);

static constexpr uint8_t TEST_ADDRESS = 2U;
static constexpr uint16_t RAW_REGISTERS = (LOG_ENTRY_SIZE + 1U) / 2U;

// Fill an 8 byte read request, with a valid CRC
static void makeRequest(uint8_t *request, uint8_t address, uint8_t function, uint16_t start, uint16_t quantity)
{
  request[0] = address;
  request[1] = function;
  request[2] = highByte(start);
  request[3] = lowByte(start);
  request[4] = highByte(quantity);
  request[5] = lowByte(quantity);
  const uint16_t crc = modbusCrc16(request, 6U);
  request[6] = lowByte(crc);
  request[7] = highByte(crc);
}

static void assertCrcValid(const uint8_t *frame, uint8_t length)
{
  const uint16_t crc = modbusCrc16(frame, length - 2U);
  TEST_ASSERT_EQUAL_HEX8(lowByte(crc), frame[length - 2U]);
  TEST_ASSERT_EQUAL_HEX8(highByte(crc), frame[length - 1U]);
}

static void assertException(uint8_t function, uint16_t start, uint16_t quantity, uint8_t code)
{
  uint8_t request[8];
  uint8_t reply[MODBUS_MAX_REPLY_SIZE] = { 0 };
  makeRequest(request, TEST_ADDRESS, function, start, quantity);
  TEST_ASSERT_EQUAL_UINT8(5U, modbusBuildReply(request, TEST_ADDRESS, reply));
  TEST_ASSERT_EQUAL_HEX8(TEST_ADDRESS, reply[0]);
  TEST_ASSERT_EQUAL_HEX8(function | 0x80U, reply[1]);
  TEST_ASSERT_EQUAL_HEX8(code, reply[2]);
  assertCrcValid(reply, 5U);
}

static decoder_status_t modbusTestDecoderStatus;
static decoder_status_t getModbusTestDecoderStatus(void) noexcept
{
  return modbusTestDecoderStatus;
}

static uint16_t readRegister(uint16_t address)
{
  uint16_t value = 0xA5A5U;
  TEST_ASSERT_TRUE(modbusReadRegister(address, value));
  return value;
}

// The register numbers and scalings below are an interface to other devices.
// A change that makes this test fail needs a new MODBUS_MAP_VERSION, not an edited test
static void test_read_register_fixed_block(void)
{
  uint16_t value = 0U;

  TEST_ASSERT_EQUAL_UINT16(1U, readRegister(0U)); // Map version

  currentStatus.RPM = 1800U;
  currentStatus.MAP = 97U;
  currentStatus.baro = 101U;
  currentStatus.coolant = -5;
  currentStatus.IAT = 31;
  currentStatus.battery10 = 138U;
  currentStatus.advance = -3;
  currentStatus.dwell = 3200U;
  currentStatus.syncLossCounter = 4U;
  currentStatus.secl = 200U;
  currentStatus.loopsPerSecond = 1500U;
  TEST_ASSERT_EQUAL_UINT16(1800U, readRegister(3U));
  TEST_ASSERT_EQUAL_UINT16(97U, readRegister(4U));
  TEST_ASSERT_EQUAL_UINT16(101U, readRegister(5U));
  TEST_ASSERT_EQUAL_HEX16(0xFFFB, readRegister(6U));  // -5 as two's complement
  TEST_ASSERT_EQUAL_UINT16(31U, readRegister(7U));
  TEST_ASSERT_EQUAL_UINT16(138U, readRegister(8U));   // 0.1V
  TEST_ASSERT_EQUAL_HEX16(0xFFFD, readRegister(9U));  // -3 degrees
  TEST_ASSERT_EQUAL_UINT16(3200U, readRegister(10U)); // Microseconds
  TEST_ASSERT_EQUAL_UINT16(4U, readRegister(11U));
  TEST_ASSERT_EQUAL_UINT16(200U, readRegister(12U));
  TEST_ASSERT_EQUAL_UINT16(1500U, readRegister(13U));
  TEST_ASSERT_UINT16_WITHIN(64U, freeRam(), readRegister(14U)); // The stack depth differs a little between the 2 calls
  TEST_ASSERT_EQUAL_UINT16(getProgrammableIOOutputStatus(), readRegister(15U));

  currentStatus.TPS = 150U; // Stored in 0.5% steps
  currentStatus.O2 = 147U;
  currentStatus.afrTarget = 132U;
  currentStatus.VE = 85U;
  fuelSchedule1.pw = 4321U;
  currentStatus.fuelPressure = 43U;
  currentStatus.oilPressure = 60U;
  currentStatus.vss = 300U;
  currentStatus.gear = 4U;
  TEST_ASSERT_EQUAL_UINT16(750U, readRegister(23U));  // 0.1%
  TEST_ASSERT_EQUAL_UINT16(147U, readRegister(24U));
  TEST_ASSERT_EQUAL_UINT16(132U, readRegister(25U));
  TEST_ASSERT_EQUAL_UINT16(85U, readRegister(26U));
  TEST_ASSERT_EQUAL_UINT16(4321U, readRegister(27U));
  TEST_ASSERT_EQUAL_UINT16(43U, readRegister(28U));
  TEST_ASSERT_EQUAL_UINT16(60U, readRegister(29U));
  TEST_ASSERT_EQUAL_UINT16(300U, readRegister(30U));
  TEST_ASSERT_EQUAL_UINT16(4U, readRegister(31U));

  TEST_ASSERT_EQUAL_UINT16(32U, MODBUS_FIXED_REGISTERS);
  TEST_ASSERT_FALSE(modbusReadRegister(MODBUS_FIXED_REGISTERS, value));
  TEST_ASSERT_FALSE(modbusReadRegister(MODBUS_RAW_BLOCK_START - 1U, value));
}

static void test_read_register_status_bits(void)
{
  const decoder_t previousDecoder = currentStatus.decoder;
  currentStatus.decoder = decoder_builder_t().setGetStatus(getModbusTestDecoderStatus).build();

  modbusTestDecoderStatus.syncStatus = SyncStatus::None;
  currentStatus.rotationStatus = EngineRotationStatus::Stopped;
  currentStatus.engineProtect.reset();
  currentStatus.softLimitActive = false;
  currentStatus.secondSparkTableActive = false;
  currentStatus.isTestModeActive = false;
  currentStatus.ioError = false;
  TEST_ASSERT_EQUAL_HEX16(0x0000, readRegister(1U));
  TEST_ASSERT_EQUAL_HEX16(0x0000, readRegister(2U));

  currentStatus.rotationStatus = EngineRotationStatus::Running;
  TEST_ASSERT_EQUAL_HEX16(0x0001, readRegister(1U));
  currentStatus.rotationStatus = EngineRotationStatus::Cranking;
  TEST_ASSERT_EQUAL_HEX16(0x0002, readRegister(1U));
  currentStatus.rotationStatus = EngineRotationStatus::Stopped;
  modbusTestDecoderStatus.syncStatus = SyncStatus::Full;
  TEST_ASSERT_EQUAL_HEX16(0x0004, readRegister(1U));
  modbusTestDecoderStatus.syncStatus = SyncStatus::Partial;
  TEST_ASSERT_EQUAL_HEX16(0x0008, readRegister(1U));
  modbusTestDecoderStatus.syncStatus = SyncStatus::None;
  currentStatus.softLimitActive = true;
  TEST_ASSERT_EQUAL_HEX16(0x0020, readRegister(1U));
  currentStatus.softLimitActive = false;
  currentStatus.secondSparkTableActive = true;
  TEST_ASSERT_EQUAL_HEX16(0x0040, readRegister(1U));
  currentStatus.secondSparkTableActive = false;
  currentStatus.isTestModeActive = true;
  TEST_ASSERT_EQUAL_HEX16(0x0080, readRegister(1U));
  currentStatus.isTestModeActive = false;

  // Each protection sets its own bit, and the "any protection" status bit
  currentStatus.engineProtect.rpm = true;
  TEST_ASSERT_EQUAL_HEX16(0x0001, readRegister(2U));
  TEST_ASSERT_EQUAL_HEX16(0x0010, readRegister(1U));
  currentStatus.engineProtect.reset();
  currentStatus.engineProtect.boostCut = true;
  TEST_ASSERT_EQUAL_HEX16(0x0002, readRegister(2U));
  currentStatus.engineProtect.reset();
  currentStatus.engineProtect.oil = true;
  TEST_ASSERT_EQUAL_HEX16(0x0004, readRegister(2U));
  currentStatus.engineProtect.reset();
  currentStatus.engineProtect.afr = true;
  TEST_ASSERT_EQUAL_HEX16(0x0008, readRegister(2U));
  currentStatus.engineProtect.reset();
  currentStatus.engineProtect.coolant = true;
  TEST_ASSERT_EQUAL_HEX16(0x0010, readRegister(2U));
  TEST_ASSERT_EQUAL_HEX16(0x0010, readRegister(1U));
  currentStatus.engineProtect.reset();
  currentStatus.ioError = true;
  TEST_ASSERT_EQUAL_HEX16(0x0020, readRegister(2U));
  TEST_ASSERT_EQUAL_HEX16(0x0000, readRegister(1U)); // An I/O error is not a protection cut
  currentStatus.ioError = false;

  currentStatus.decoder = previousDecoder;
}

static void test_read_register_raw_block(void)
{
  uint16_t value = 0U;
  currentStatus.MAP = 0x0164; // Bytes 4 and 5 of the live data block, low byte first
  TEST_ASSERT_TRUE(modbusReadRegister(MODBUS_RAW_BLOCK_START + 2U, value));
  TEST_ASSERT_EQUAL_HEX16(0x6401, value); // Byte 4 in the high byte, byte 5 in the low byte
  for(uint16_t k = 0U; k < RAW_REGISTERS; k++)
  {
    uint16_t expected = (uint16_t)getTSLogEntry(2U * k) << 8U;
    if(((2U * k) + 1U) < LOG_ENTRY_SIZE) { expected |= getTSLogEntry((2U * k) + 1U); }
    // Free RAM (bytes 27-28) and the loop counter can change between reads on some platforms
    if((k == 12U) || (k == 13U) || (k == 14U)) { continue; }
    TEST_ASSERT_TRUE(modbusReadRegister(MODBUS_RAW_BLOCK_START + k, value));
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(expected, value, "raw register");
  }
  TEST_ASSERT_FALSE(modbusReadRegister(MODBUS_RAW_BLOCK_START + RAW_REGISTERS, value));
  TEST_ASSERT_FALSE(modbusReadRegister(0xFFFFU, value));
}

static void test_reply_read_holding(void)
{
  uint8_t request[8];
  uint8_t reply[MODBUS_MAX_REPLY_SIZE] = { 0 };
  currentStatus.RPM = 1800U;
  currentStatus.MAP = 0U;
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 2U);
  TEST_ASSERT_EQUAL_UINT8(9U, modbusBuildReply(request, TEST_ADDRESS, reply));
  TEST_ASSERT_EQUAL_HEX8(TEST_ADDRESS, reply[0]);
  TEST_ASSERT_EQUAL_HEX8(3U, reply[1]);
  TEST_ASSERT_EQUAL_UINT8(4U, reply[2]);     // Byte count
  TEST_ASSERT_EQUAL_HEX8(0x07, reply[3]);    // 1800 = 0x0708, high byte first
  TEST_ASSERT_EQUAL_HEX8(0x08, reply[4]);
  TEST_ASSERT_EQUAL_HEX8(0x00, reply[5]);
  TEST_ASSERT_EQUAL_HEX8(0x00, reply[6]);
  assertCrcValid(reply, 9U);
}

static void test_reply_read_input_matches_holding(void)
{
  uint8_t request[8];
  uint8_t holding[MODBUS_MAX_REPLY_SIZE] = { 0 };
  uint8_t input[MODBUS_MAX_REPLY_SIZE] = { 0 };
  currentStatus.RPM = 1234U;
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  TEST_ASSERT_EQUAL_UINT8(7U, modbusBuildReply(request, TEST_ADDRESS, holding));
  makeRequest(request, TEST_ADDRESS, 4U, 3U, 1U);
  TEST_ASSERT_EQUAL_UINT8(7U, modbusBuildReply(request, TEST_ADDRESS, input));
  TEST_ASSERT_EQUAL_HEX8(4U, input[1]);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(&holding[2], &input[2], 3U); // Byte count and the register
  assertCrcValid(input, 7U);
}

static void test_reply_maximum_length(void)
{
  uint8_t request[8];
  uint8_t reply[MODBUS_MAX_REPLY_SIZE] = { 0 };
  makeRequest(request, TEST_ADDRESS, 3U, MODBUS_RAW_BLOCK_START, MODBUS_MAX_REGISTERS);
  TEST_ASSERT_EQUAL_UINT8(MODBUS_MAX_REPLY_SIZE, modbusBuildReply(request, TEST_ADDRESS, reply));
  TEST_ASSERT_EQUAL_UINT8(58U, reply[2]);
  assertCrcValid(reply, MODBUS_MAX_REPLY_SIZE);
}

static void test_reply_block_boundaries(void)
{
  uint8_t request[8];
  uint8_t reply[MODBUS_MAX_REPLY_SIZE] = { 0 };
  // The last register of each block reads
  makeRequest(request, TEST_ADDRESS, 3U, MODBUS_FIXED_REGISTERS - 1U, 1U);
  TEST_ASSERT_EQUAL_UINT8(7U, modbusBuildReply(request, TEST_ADDRESS, reply));
  makeRequest(request, TEST_ADDRESS, 3U, MODBUS_RAW_BLOCK_START + RAW_REGISTERS - 1U, 1U);
  TEST_ASSERT_EQUAL_UINT8(7U, modbusBuildReply(request, TEST_ADDRESS, reply));
  // A range that runs off the end of a block does not
  assertException(3U, MODBUS_FIXED_REGISTERS - 1U, 2U, 2U);
  assertException(3U, MODBUS_RAW_BLOCK_START + RAW_REGISTERS - 1U, 2U, 2U);
  assertException(3U, MODBUS_FIXED_REGISTERS, 1U, 2U);
  assertException(4U, MODBUS_RAW_BLOCK_START - 1U, 1U, 2U);
  assertException(3U, 0xFFFFU, 2U, 2U); // start + quantity wraps past 65535
}

static void test_reply_exceptions(void)
{
  assertException(6U, 0U, 1U, 1U);     // Write single register: illegal function
  assertException(1U, 0U, 1U, 1U);     // Read coils: illegal function
  assertException(16U, 0U, 1U, 1U);    // Write multiple registers: illegal function
  assertException(3U, 0U, 0U, 3U);     // Quantity 0: illegal data value
  assertException(3U, 0U, MODBUS_MAX_REGISTERS + 1U, 3U);
  assertException(3U, 5000U, 0U, 3U);  // The quantity is checked before the address
  assertException(6U, 5000U, 0U, 1U);  // The function is checked first
}

static void test_no_reply(void)
{
  uint8_t request[8];
  uint8_t reply[MODBUS_MAX_REPLY_SIZE] = { 0 };
  // Another slave's address
  makeRequest(request, 1U, 3U, 3U, 1U);
  TEST_ASSERT_EQUAL_UINT8(0U, modbusBuildReply(request, TEST_ADDRESS, reply));
  // Broadcast
  makeRequest(request, 0U, 3U, 3U, 1U);
  TEST_ASSERT_EQUAL_UINT8(0U, modbusBuildReply(request, TEST_ADDRESS, reply));
  // No address set in the tune, even for a request to address 0
  TEST_ASSERT_EQUAL_UINT8(0U, modbusBuildReply(request, 0U, reply));
  // An address above the Modbus range in the tune
  makeRequest(request, 248U, 3U, 3U, 1U);
  TEST_ASSERT_EQUAL_UINT8(0U, modbusBuildReply(request, 248U, reply));
  // A bad CRC
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  request[7] ^= 0x01U;
  TEST_ASSERT_EQUAL_UINT8(0U, modbusBuildReply(request, TEST_ADDRESS, reply));
}

static void test_crc16_known_vectors(void)
{
  // Two widely published Modbus RTU requests. The CRC is sent low byte first.
  const uint8_t first[]  = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x0A };  // ... C5 CD
  const uint8_t second[] = { 0x11, 0x03, 0x00, 0x6B, 0x00, 0x03 };  // ... 76 87
  TEST_ASSERT_EQUAL_HEX16(0xCDC5, modbusCrc16(first, sizeof(first)));
  TEST_ASSERT_EQUAL_HEX16(0x8776, modbusCrc16(second, sizeof(second)));
}

static void test_baud_from_code(void)
{
  TEST_ASSERT_EQUAL_UINT32(9600UL, modbusBaudFromCode(0));
  TEST_ASSERT_EQUAL_UINT32(19200UL, modbusBaudFromCode(1));
  TEST_ASSERT_EQUAL_UINT32(38400UL, modbusBaudFromCode(2));
  TEST_ASSERT_EQUAL_UINT32(57600UL, modbusBaudFromCode(3));
  TEST_ASSERT_EQUAL_UINT32(115200UL, modbusBaudFromCode(4));
  TEST_ASSERT_EQUAL_UINT32(9600UL, modbusBaudFromCode(5));
  TEST_ASSERT_EQUAL_UINT32(9600UL, modbusBaudFromCode(7));
}

static void test_format_from_code(void)
{
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8N1, modbusFormatFromCode(0));
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8E1, modbusFormatFromCode(1));
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8O1, modbusFormatFromCode(2));
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8N2, modbusFormatFromCode(3));
}

static void test_frame_gap(void)
{
  // 3.5 characters. 10 bits a character without parity, 11 with.
  TEST_ASSERT_EQUAL_UINT32(3645UL, modbusFrameGap(9600UL, 0));
  TEST_ASSERT_EQUAL_UINT32(4010UL, modbusFrameGap(9600UL, 1));
  TEST_ASSERT_EQUAL_UINT32(4010UL, modbusFrameGap(9600UL, 2));
  TEST_ASSERT_EQUAL_UINT32(4010UL, modbusFrameGap(9600UL, 3)); // No parity, 2 stop bits: still 11 bits
  TEST_ASSERT_EQUAL_UINT32(1822UL, modbusFrameGap(19200UL, 0));
  // Never less than 1750us
  TEST_ASSERT_EQUAL_UINT32(1750UL, modbusFrameGap(38400UL, 0));
  TEST_ASSERT_EQUAL_UINT32(1750UL, modbusFrameGap(115200UL, 1));
}

static void test_settings_from_tune(void)
{
  configPage9.modbusBaud = 1;
  configPage9.modbusParity = 1;
  TEST_ASSERT_EQUAL_UINT32(19200UL, modbusBaudRate());
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8E1, modbusSerialFormat());
  configPage9.modbusBaud = 0;
  configPage9.modbusParity = 0;
  TEST_ASSERT_EQUAL_UINT32(9600UL, modbusBaudRate());
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8N1, modbusSerialFormat());
}

extern void modbusService(Stream &port, uint32_t now, uint32_t frameGap, uint8_t slaveAddress);

static constexpr uint32_t TEST_GAP = 3645UL;
using modbus_stream_t = LegacyTestStream<128>;

// Make more bytes available to read from the stream
static void feed(modbus_stream_t &port, const uint8_t *data, uint8_t length)
{
  for(uint8_t x = 0U; x < length; x++) { port.inputBytes[port.inputLength++] = data[x]; }
}

static void test_service_replies_after_gap(void)
{
  modbus_stream_t port;
  uint8_t request[8];
  currentStatus.RPM = 1800U;
  modbusInit();
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  feed(port, request, 8U);
  modbusService(port, 1000UL, TEST_GAP, TEST_ADDRESS);                 // Reads the bytes
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  modbusService(port, 1000UL + TEST_GAP - 1UL, TEST_GAP, TEST_ADDRESS); // Not quiet for long enough
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  modbusService(port, 1000UL + TEST_GAP, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
  TEST_ASSERT_EQUAL_HEX8(TEST_ADDRESS, port.bytes[0]);
  TEST_ASSERT_EQUAL_HEX8(0x07, port.bytes[3]);
  TEST_ASSERT_EQUAL_HEX8(0x08, port.bytes[4]);
  assertCrcValid(port.bytes.data(), 7U);
  // Nothing more is sent while the line stays quiet
  modbusService(port, 1000UL + (TEST_GAP * 3UL), TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
}

static void test_service_request_in_pieces(void)
{
  modbus_stream_t port;
  uint8_t request[8];
  uint32_t now = 500UL;
  modbusInit();
  makeRequest(request, TEST_ADDRESS, 4U, 3U, 1U);
  for(uint8_t x = 0U; x < 8U; x++)
  {
    feed(port, &request[x], 1U);
    modbusService(port, now, TEST_GAP, TEST_ADDRESS);
    now += 1042UL; // 1 character at 9600 baud
    modbusService(port, now, TEST_GAP, TEST_ADDRESS); // An empty pass between bytes, inside the gap
    TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  }
  modbusService(port, now + TEST_GAP, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
}

static void test_service_merged_frames(void)
{
  // Another slave's 23 byte reply runs straight into a request for this slave
  modbus_stream_t port;
  uint8_t other[23];
  uint8_t request[8];
  modbusInit();
  for(uint8_t x = 0U; x < sizeof(other); x++) { other[x] = (uint8_t)(x * 7U); }
  other[0] = 1U;
  makeRequest(request, TEST_ADDRESS, 3U, 0U, 2U);
  feed(port, other, sizeof(other));
  feed(port, request, 8U);
  modbusService(port, 0UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, TEST_GAP, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(9U, port.index);
  assertCrcValid(port.bytes.data(), 9U);
}

static void test_service_two_requests(void)
{
  modbus_stream_t port;
  uint8_t request[8];
  modbusInit();
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  feed(port, request, 8U);
  modbusService(port, 0UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 5000UL, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
  feed(port, request, 8U);
  modbusService(port, 20000UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 25000UL, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(14U, port.index);
}

static void test_service_ignores(void)
{
  modbus_stream_t port;
  uint8_t request[8];
  modbusInit();
  // 7 bytes: too short, even though a later full request must still work
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  feed(port, request, 7U);
  modbusService(port, 0UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 5000UL, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  // A request for another slave
  makeRequest(request, 1U, 3U, 7U, 59U);
  feed(port, request, 8U);
  modbusService(port, 10000UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 15000UL, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  // The short frame's bytes must not be joined to the next frame
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  feed(port, &request[7], 1U);
  modbusService(port, 20000UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 25000UL, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  // No address in the tune
  feed(port, request, 8U);
  modbusService(port, 30000UL, TEST_GAP, 0U);
  modbusService(port, 35000UL, TEST_GAP, 0U);
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  // And a good request still works afterwards
  feed(port, request, 8U);
  modbusService(port, 40000UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 45000UL, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
}

static void test_service_clock_wraps(void)
{
  modbus_stream_t port;
  uint8_t request[8];
  modbusInit();
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  feed(port, request, 8U);
  modbusService(port, 0xFFFFFF00UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 0xFFFFFF00UL + 1000UL, TEST_GAP, TEST_ADDRESS); // Wrapped, but only 1000us later
  TEST_ASSERT_EQUAL_UINT16(0U, port.index);
  modbusService(port, 0xFFFFFF00UL + TEST_GAP, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
}

static void test_service_long_traffic(void)
{
  // More than 255 bytes with no gap must not wrap the byte counter and hide a request
  modbus_stream_t port;
  uint8_t noise[100];
  uint8_t request[8];
  modbusInit();
  for(uint8_t x = 0U; x < sizeof(noise); x++) { noise[x] = 0x55U; }
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  for(uint8_t pass = 0U; pass < 3U; pass++)
  {
    port.inputIndex = 0U;
    port.inputLength = 0U;
    feed(port, noise, sizeof(noise));
    modbusService(port, 100UL * pass, TEST_GAP, TEST_ADDRESS);
  }
  port.inputIndex = 0U;
  port.inputLength = 0U;
  feed(port, request, 8U);
  modbusService(port, 400UL, TEST_GAP, TEST_ADDRESS);
  modbusService(port, 400UL + TEST_GAP, TEST_GAP, TEST_ADDRESS);
  TEST_ASSERT_EQUAL_UINT16(7U, port.index);
}

#if defined(NATIVE_BOARD)
class modbus_port_t : public SECONDARY_SERIAL_T
{
public:
  uint16_t written = 0U;
  int available(void) override { return 0; }
  int peek(void) override { return -1; }
  int read(void) override { return -1; }
  void flush(void) override {}
  size_t write(uint8_t) override { ++written; return 1; }
};

static void test_no_can_requests_on_modbus_port(void)
{
  modbus_port_t port;
  SECONDARY_SERIAL_T *previousPort = pSecondarySerial;
  const uint8_t previousProtocol = configPage9.secondarySerialProtocol;
  pSecondarySerial = &port;

  configPage9.secondarySerialProtocol = SECONDARY_SERIAL_PROTO_MODBUS;
  sendCancommand(0U, 1U, 2U, 3U, 0x100U);
  sendCancommand(1U, 1U, 2U, 3U, 0x100U);
  sendCancommand(2U, 1U, 2U, 3U, 0x100U);
  TEST_ASSERT_EQUAL_UINT16(0U, port.written);

  configPage9.secondarySerialProtocol = SECONDARY_SERIAL_PROTO_CAN;
  sendCancommand(2U, 1U, 2U, 3U, 0x100U);
  TEST_ASSERT_EQUAL_UINT16(3U, port.written); // The 3 bytes that follow the 'R', which goes through print()

  pSecondarySerial = previousPort;
  configPage9.secondarySerialProtocol = previousProtocol;
}
#endif

// Read registers through a request, as a master does, and return the first `quantity` values
static void readThroughRequest(uint16_t start, uint8_t quantity, uint16_t *values)
{
  uint8_t request[8];
  uint8_t reply[MODBUS_MAX_REPLY_SIZE] = { 0 };
  makeRequest(request, TEST_ADDRESS, 3U, start, quantity);
  TEST_ASSERT_EQUAL_UINT8(5U + (2U * quantity), modbusBuildReply(request, TEST_ADDRESS, reply));
  for(uint8_t x = 0U; x < quantity; x++) { values[x] = word(reply[3U + (2U * x)], reply[4U + (2U * x)]); }
}

static void test_read_register_timers(void)
{
  uint16_t values[4];
  seclx10 = 1234567UL * 10UL + 9UL;   // 0x0012D687 seconds, and 0.9 of the next
  runSecsX10 = 70000UL * 10UL;        // 0x00011170 seconds
  readThroughRequest(16U, 4U, values);
  TEST_ASSERT_EQUAL_HEX16(0x0012, values[0]); // Seconds since power on, high word
  TEST_ASSERT_EQUAL_HEX16(0xD687, values[1]);
  TEST_ASSERT_EQUAL_HEX16(0x0001, values[2]); // Seconds the engine has been running, high word
  TEST_ASSERT_EQUAL_HEX16(0x1170, values[3]);
  runSecsX10 = 0UL;
  readThroughRequest(18U, 2U, values);
  TEST_ASSERT_EQUAL_HEX16(0x0000, values[0]);
  TEST_ASSERT_EQUAL_HEX16(0x0000, values[1]);
}

static void test_service_counters(void)
{
  modbus_stream_t port;
  uint8_t request[8];
  uint16_t before[3];
  uint16_t after[3];
  uint32_t now = 0UL;
  modbusInit();
  readThroughRequest(20U, 3U, before); // Frames heard, replies sent, exceptions sent

  // A request for another slave: heard, not answered
  makeRequest(request, 1U, 3U, 7U, 59U);
  feed(port, request, 8U);
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  // A good request: heard and answered
  makeRequest(request, TEST_ADDRESS, 3U, 3U, 1U);
  feed(port, request, 8U);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  // A request for a register that does not exist: heard, answered with an exception
  makeRequest(request, TEST_ADDRESS, 3U, 500U, 1U);
  feed(port, request, 8U);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  // A short frame: heard, not answered
  feed(port, request, 3U);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);
  now += 5000UL;
  modbusService(port, now, TEST_GAP, TEST_ADDRESS);

  readThroughRequest(20U, 3U, after);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(before[0] + 4U), after[0]);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(before[1] + 2U), after[1]);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(before[2] + 1U), after[2]);
}

void testCommsModbus(void)
{
  SET_UNITY_FILENAME()
  {
    RUN_TEST_P(test_crc16_known_vectors);
    RUN_TEST_P(test_baud_from_code);
    RUN_TEST_P(test_format_from_code);
    RUN_TEST_P(test_frame_gap);
    RUN_TEST_P(test_settings_from_tune);
    RUN_TEST_P(test_read_register_fixed_block);
    RUN_TEST_P(test_read_register_status_bits);
    RUN_TEST_P(test_read_register_raw_block);
    RUN_TEST_P(test_reply_read_holding);
    RUN_TEST_P(test_reply_read_input_matches_holding);
    RUN_TEST_P(test_reply_maximum_length);
    RUN_TEST_P(test_reply_block_boundaries);
    RUN_TEST_P(test_reply_exceptions);
    RUN_TEST_P(test_no_reply);
    RUN_TEST_P(test_service_replies_after_gap);
    RUN_TEST_P(test_service_request_in_pieces);
    RUN_TEST_P(test_service_merged_frames);
    RUN_TEST_P(test_service_two_requests);
    RUN_TEST_P(test_service_ignores);
    RUN_TEST_P(test_service_clock_wraps);
    RUN_TEST_P(test_service_long_traffic);
    RUN_TEST_P(test_read_register_timers);
    RUN_TEST_P(test_service_counters);
#if defined(NATIVE_BOARD)
    RUN_TEST_P(test_no_can_requests_on_modbus_port);
#endif
  }
}
