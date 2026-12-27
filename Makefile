RACK_DIR ?= ../Rack-SDK
SOURCES += src/plugin.cpp src/MS20/MS20.cpp
DISTRIBUTABLES += res LICENSE.txt

DSP_MATH_FLAGS := -fno-fast-math -fno-unsafe-math-optimizations -ffp-contract=off
EXTRA_FLAGS += -std=c++17 $(DSP_MATH_FLAGS)
include $(RACK_DIR)/plugin.mk

RACK_RUNTIME_DIR ?= $(RACK_DIR)
ifdef ARCH_WIN
RUN_TEST = PATH="$(RACK_RUNTIME_DIR):$$PATH"
else
RUN_TEST = LD_LIBRARY_PATH="$(abspath $(RACK_RUNTIME_DIR)):$$LD_LIBRARY_PATH"
endif

.PHONY: test-ms20
test-ms20: build/tests/ms20.exe
	$(RUN_TEST) $< "$(CURDIR)"

build/tests/ms20.exe: tests/ms20.cpp src/plugin.hpp $(wildcard src/MS20/*) Makefile
	mkdir -p $(@D)
	$(CXX) -std=c++17 -O2 -D_USE_MATH_DEFINES $(DSP_MATH_FLAGS) -I$(RACK_DIR)/include -I$(RACK_DIR)/dep/include $< -L$(RACK_DIR) -lRack -o $@
