// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//   * Neither the name of the {copyright_holder} nor the names of its
//     contributors may be used to endorse or promote products derived from
//     this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef VESC_DRIVER__FAULT_NAMES_HPP_
#define VESC_DRIVER__FAULT_NAMES_HPP_

#include <cstddef>
#include <string>

namespace vesc_driver
{

/** Returns the name of a fault code of firmware 7.00 (mc_fault_code in its datatypes.h). */
inline std::string faultName(int code)
{
  static const char * const NAMES[] = {
    "NONE",
    "OVER_VOLTAGE",
    "UNDER_VOLTAGE",
    "DRV",
    "ABS_OVER_CURRENT",
    "OVER_TEMP_FET",
    "OVER_TEMP_MOTOR",
    "GATE_DRIVER_OVER_VOLTAGE",
    "GATE_DRIVER_UNDER_VOLTAGE",
    "MCU_UNDER_VOLTAGE",
    "BOOTING_FROM_WATCHDOG_RESET",
    "ENCODER_SPI",
    "ENCODER_SINCOS_BELOW_MIN_AMPLITUDE",
    "ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE",
    "FLASH_CORRUPTION",
    "HIGH_OFFSET_CURRENT_SENSOR_1",
    "HIGH_OFFSET_CURRENT_SENSOR_2",
    "HIGH_OFFSET_CURRENT_SENSOR_3",
    "UNBALANCED_CURRENTS",
    "BRK",
    "RESOLVER_LOT",
    "RESOLVER_DOS",
    "RESOLVER_LOS",
    "FLASH_CORRUPTION_APP_CFG",
    "FLASH_CORRUPTION_MC_CFG",
    "ENCODER_NO_MAGNET",
    "ENCODER_MAGNET_TOO_STRONG",
    "PHASE_FILTER",
    "ENCODER_FAULT",
    "LV_OUTPUT_FAULT",
    "ENCODER_SLIP",
    "OVERSPEED",
    "UNDERSPEED",
    "ABS_OVERSPEED",
  };
  const auto index = static_cast<std::size_t>(code);
  if (code < 0 || index >= sizeof(NAMES) / sizeof(NAMES[0])) {
    return "unknown (" + std::to_string(code) + ")";
  }
  return NAMES[index];
}

}  // namespace vesc_driver

#endif  // VESC_DRIVER__FAULT_NAMES_HPP_
