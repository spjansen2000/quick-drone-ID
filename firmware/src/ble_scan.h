#pragma once
#include <Arduino.h>

// Start a continuous BLE 5 extended scan on both the 1M PHY (legacy and
// extended advertising) and the Coded PHY (Long Range). Returns false on error.
bool bleScanBegin();
