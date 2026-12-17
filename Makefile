PREFIX ?= $(HOME)/.local
BTK_BUILD_DIR ?= $(shell if test -w /Volumes/RamBuild; then echo /Volumes/RamBuild/ballance-toolkit-release; else echo /tmp/ballance-toolkit-release; fi)
BTK_ASAN_DIR ?= $(shell if test -w /Volumes/RamBuild; then echo /Volumes/RamBuild/ballance-toolkit-debug-asan; else echo /tmp/ballance-toolkit-debug-asan; fi)
CMAKE_ARGS ?=

.PHONY: build native install test test-native test-asan

build:
	cmake -S . -B "$(BTK_BUILD_DIR)" -DCMAKE_BUILD_TYPE=Release $(CMAKE_ARGS)
	cmake --build "$(BTK_BUILD_DIR)" --target ballance --parallel

native: build

install: build
	cmake --install "$(BTK_BUILD_DIR)" --prefix "$(PREFIX)" --component cli

test: build
	cmake --build "$(BTK_BUILD_DIR)" --parallel
	ctest --test-dir "$(BTK_BUILD_DIR)" --output-on-failure

test-native: test

test-asan:
	cmake -S . -B "$(BTK_ASAN_DIR)" -DCMAKE_BUILD_TYPE=Debug -DBTK_BUILD_SHARED=ON -DBTK_ENABLE_ASAN=ON -DBTK_ENABLE_UBSAN=ON $(CMAKE_ARGS)
	cmake --build "$(BTK_ASAN_DIR)" --parallel
	ctest --test-dir "$(BTK_ASAN_DIR)" --output-on-failure
