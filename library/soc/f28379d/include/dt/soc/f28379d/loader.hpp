// SPDX-License-Identifier: Apache-2.0
// Program image loader (TI ELF/COFF, hex2000 Intel HEX / S-record / TI-TXT, .bin).
// The loader is shared by every C2000 device model (library/soc/c2000_common,
// dt/soc/c2000/loader.hpp); this header keeps the old names in dt::soc::f28379d.
#pragma once

#include "dt/soc/c2000/loader.hpp"

namespace dt::soc::f28379d {

using c2000::Chunk;
using c2000::detect_format;
using c2000::format_name;
using c2000::HexOptions;
using c2000::Image;
using c2000::ImageFormat;
using c2000::load_image;
using c2000::load_image_file;
using c2000::Symbol;
using c2000::write_elf;
using c2000::write_intel_hex;

}  // namespace dt::soc::f28379d
