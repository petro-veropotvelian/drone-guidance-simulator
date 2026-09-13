# Convenient shortcuts on top of CMake presets. The actual build uses CMake/Ninja.
.PHONY: configure build test clean

PRESET ?= debug

configure:
	cmake --preset $(PRESET)

build: configure
	cmake --build --preset $(PRESET)

test: build
	ctest --preset $(PRESET) --output-on-failure

clean:
	rm -rf build
