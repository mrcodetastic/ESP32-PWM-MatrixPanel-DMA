CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -I../include

SRCS = \
	test_spwm_encoder.cpp \
	../src/spwm_chip_specs.cpp \
	../src/spwm_profiles.cpp \
	../src/spwm_encoder.cpp \
	../src/spwm_matrix.cpp \
	../src/spwm_register_finder.cpp \
	../src/hal/spwm_hal_host_stub.cpp

TARGET = test_spwm_encoder

.PHONY: test clean

test: $(TARGET)
	./$(TARGET)

$(TARGET): $(SRCS)
	$(CXX) $(CXXFLAGS) -o $@ $(SRCS)

clean:
	rm -f $(TARGET)
