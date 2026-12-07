CXX      := clang++
AR       := ar
CXXFLAGS := -std=c++17 -arch arm64 -O2 -Wall -Wextra -Wpedantic -fPIC -Iinclude -isystem /opt/homebrew/include

LIBUSB_A := /opt/homebrew/lib/libusb-1.0.a
FRAMEWORKS := -framework IOKit -framework CoreFoundation -framework Security -lobjc

BUILD_DIR := build
LIB_SRCS  := src/protocol.cpp src/device.cpp src/c_api.cpp
LIB_OBJS  := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(LIB_SRCS))
CLI_OBJ   := $(BUILD_DIR)/cli.o

STATIC_LIB := $(BUILD_DIR)/libtrackir5.a
SHARED_LIB := $(BUILD_DIR)/libtrackir5.dylib
CLI_BIN    := $(BUILD_DIR)/trackir5_cli

.PHONY: all clean test

all: $(STATIC_LIB) $(SHARED_LIB) $(CLI_BIN)

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.cpp include/trackir5/types.hpp include/trackir5/protocol.hpp include/trackir5/device.hpp include/trackir5/c_api.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(STATIC_LIB): $(LIB_OBJS)
	$(AR) rcs $@ $^

$(SHARED_LIB): $(LIB_OBJS)
	$(CXX) -arch arm64 -dynamiclib -install_name @rpath/libtrackir5.dylib -o $@ $^ $(LIBUSB_A) $(FRAMEWORKS)

$(CLI_BIN): $(CLI_OBJ) $(STATIC_LIB)
	$(CXX) -arch arm64 -o $@ $(CLI_OBJ) $(STATIC_LIB) $(LIBUSB_A) $(FRAMEWORKS)

clean:
	rm -rf $(BUILD_DIR)
