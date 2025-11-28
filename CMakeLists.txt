# SPDX-License-Identifier: Apache-2.0

if(CONFIG_TLX493D_I2C)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/drivers/sensor/tlx493d_i2c 
                   ${CMAKE_CURRENT_BINARY_DIR}/tlx493d_i2c)
endif()