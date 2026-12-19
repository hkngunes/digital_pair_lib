// SPDX-License-Identifier: Apache-2.0
// Access result of the plain-C++ cores; the SystemC wrapper maps it to a TLM
// response status following library/common bus.hpp rule B5.
#pragma once

namespace dt::soc::tm4c123::memory {

enum class Status {
  Ok,
  AddressError,   // nothing / reserved register at that offset -> bus fault
  GenericError,   // slave error (e.g. EEPROM clock gated)
  CommandError,   // command not allowed (write to ROM / flash array)
  BurstError,     // access size not supported
};

inline const char* status_name(Status s) {
  switch (s) {
    case Status::Ok: return "ok";
    case Status::AddressError: return "address_error";
    case Status::GenericError: return "generic_error";
    case Status::CommandError: return "command_error";
    case Status::BurstError: return "burst_error";
  }
  return "?";
}

}  // namespace dt::soc::tm4c123::memory
