# ctest helper: make a compressed bitstream with cv5_bitstream and check it with `info`.
execute_process(COMMAND ${TOOL} make --device 5CEA7 --image 1 --usercode 0xCAFE0001 --compressed --ratio 0.25
                        --design demo -o ${OUT} RESULT_VARIABLE r1 OUTPUT_VARIABLE o1)
if(NOT r1 EQUAL 0)
  message(FATAL_ERROR "make failed: ${o1}")
endif()
execute_process(COMMAND ${TOOL} info ${OUT} RESULT_VARIABLE r2 OUTPUT_VARIABLE o2)
message("${o2}")
if(NOT r2 EQUAL 0 OR NOT o2 MATCHES "device 5CEA7 \\(IDCODE 0x02B130DD\\), image 1, usercode 0xCAFE0001, compressed, 1751252 bytes, design 'demo': valid")
  message(FATAL_ERROR "info mismatch")
endif()
# Flash beyond the bitstream (here one extra byte) is not part of it: still valid.
execute_process(COMMAND ${CMAKE_COMMAND} -E copy ${OUT} ${OUT}.tail)
file(APPEND ${OUT}.tail "x")
execute_process(COMMAND ${TOOL} info ${OUT}.tail RESULT_VARIABLE r3 OUTPUT_VARIABLE o3)
if(NOT r3 EQUAL 0)
  message(FATAL_ERROR "trailing data after total_bytes must still verify: ${o3}")
endif()
