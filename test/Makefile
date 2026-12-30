CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -I../include
ARDUINO_CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -I../src

SRCS = \
	test_spwm_encoder.cpp \
	../src/spwm_chip_specs.cpp \
	../src/spwm_profiles.cpp \
	../src/spwm_encoder.cpp \
	../src/spwm_matrix.cpp \
	../src/spwm_register_finder.cpp \
	../src/hal/spwm_hal_host_stub.cpp

ARDUINO_HAL_SRCS = \
	../src/hal/spwm_hal_esp32_i2s.cpp \
	../src/hal/spwm_hal_s2_i2s.cpp \
	../src/hal/spwm_hal_s3_lcd_cam.cpp \
	../src/hal/spwm_hal_p4_parlio.cpp

TARGET = test_spwm_encoder
ARDUINO_TARGET = test_spwm_encoder_arduino_inc

.PHONY: test clean

test: $(TARGET) $(ARDUINO_TARGET)
	./$(TARGET)
	./$(ARDUINO_TARGET)

$(TARGET): $(SRCS)
	$(CXX) $(CXXFLAGS) -o $@ $(SRCS)

$(ARDUINO_TARGET): $(SRCS) $(ARDUINO_HAL_SRCS)
	$(CXX) $(ARDUINO_CXXFLAGS) -o $@ $(SRCS) $(ARDUINO_HAL_SRCS)

clean:
	rm -f $(TARGET) $(ARDUINO_TARGET)
