#include "../test_harness_device.h"
#include "../test_harness_native.h"

void runAllTests(void)
{
  extern void testLegacyComms(void);
  extern void testComms(void);
  extern void testSecondaryCan(void);
  extern void testCommsModbus(void);

  testLegacyComms();
  testComms();
  testSecondaryCan();
  testCommsModbus();
}

TEST_HARNESS(runAllTests)
