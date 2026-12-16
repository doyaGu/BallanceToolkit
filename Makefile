PREFIX ?= $(HOME)/.local
BTK_BUILD_DIR ?= $(shell if test -w /Volumes/RamBuild; then echo /Volumes/RamBuild/ballance-toolkit-release; else echo /tmp/ballance-toolkit-release; fi)
CMAKE_ARGS ?=

.PHONY: native install test-native

native:
	cmake -S cpp -B "$(BTK_BUILD_DIR)" -DCMAKE_BUILD_TYPE=Release -DBTK_BUILD_PYTHON_BINDINGS=OFF $(CMAKE_ARGS)
	cmake --build "$(BTK_BUILD_DIR)" --target ballance --parallel

install: native
	cmake --install "$(BTK_BUILD_DIR)" --prefix "$(PREFIX)" --component cli

test-native: native
	cmake --build "$(BTK_BUILD_DIR)" --parallel
	ctest --test-dir "$(BTK_BUILD_DIR)" --output-on-failure

.PHONY: check-style format test

check-style:
	python3 -m ruff check .
	python3 -m ruff format --check .

format:
	python3 -m ruff format .

test:
	python3 -m unittest discover -s tests -v
