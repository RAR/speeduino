#include "../test_utils.h"
#include "globals.h"
#include "comms_secondary.h"
#include "comms_modbus.h"
#include "logger.h"
#include "test_stream.h"

extern uint16_t modbusCrc16(const uint8_t *data, uint8_t length);
extern uint32_t modbusBaudFromCode(uint8_t code);
extern uint8_t modbusFormatFromCode(uint8_t code);
extern uint32_t modbusFrameGap(uint32_t baud, uint8_t parityCode);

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
  TEST_ASSERT_EQUAL_UINT8(SERIAL_8N1, modbusFormatFromCode(3));
}

static void test_frame_gap(void)
{
  // 3.5 characters. 10 bits a character without parity, 11 with.
  TEST_ASSERT_EQUAL_UINT32(3645UL, modbusFrameGap(9600UL, 0));
  TEST_ASSERT_EQUAL_UINT32(4010UL, modbusFrameGap(9600UL, 1));
  TEST_ASSERT_EQUAL_UINT32(4010UL, modbusFrameGap(9600UL, 2));
  TEST_ASSERT_EQUAL_UINT32(3645UL, modbusFrameGap(9600UL, 3)); // invalid parity acts as none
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

void testCommsModbus(void)
{
  SET_UNITY_FILENAME()
  {
    RUN_TEST_P(test_crc16_known_vectors);
    RUN_TEST_P(test_baud_from_code);
    RUN_TEST_P(test_format_from_code);
    RUN_TEST_P(test_frame_gap);
    RUN_TEST_P(test_settings_from_tune);
  }
}
