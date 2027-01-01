NATIVE := lunasim/native
PYTHON ?= python3
# trace.dylib on macOS (LS-24). lunasim/native/__init__.py holds the compiler
# flags, so the automatic rebuild on import and `make` build it the same way.
ifeq ($(shell uname -s),Darwin)
LIBRARY := $(NATIVE)/trace.dylib
else
LIBRARY := $(NATIVE)/trace.so
endif

$(LIBRARY): $(wildcard $(NATIVE)/*.cpp $(NATIVE)/*.h)
	$(PYTHON) -m lunasim.native

.PHONY: native test demo live record cpu gpu-test
native: $(LIBRARY)

# Tests run in parallel, JOBS pytest-xdist workers (half the cores by
# default, as the simulator's own threads). Each worker traces on one
# thread, so the workers don't fight for cores. ARGS goes to pytest:
# ARGS=--lf reruns what failed last, ARGS='-k rock' selects by name.
JOBS ?= $(shell $(PYTHON) -c 'import os; print(max(1, (os.cpu_count() or 2) // 2))')
test: $(LIBRARY)
	OPENBLAS_NUM_THREADS=1 LUNASIM_THREADS=1 $(PYTHON) -m pytest -n $(JOBS) --dist loadgroup $(ARGS)

demo live: $(LIBRARY)
	OPENBLAS_NUM_THREADS=1 $(PYTHON) -m lunasim live

OUT ?= runs/recording
record: $(LIBRARY)
	$(PYTHON) -m lunasim run $(OUT) --camera-stride 5
	$(PYTHON) -m lunasim replay $(OUT)

cpu: $(LIBRARY)
	OPENBLAS_NUM_THREADS=1 $(PYTHON) -m lunasim live --cpu
# Skips (exit 0) without a usable GPU unless LUNASIM_REQUIRE_GPU=1.
gpu-test: $(LIBRARY)
	OPENBLAS_NUM_THREADS=1 $(PYTHON) -m tests.gpu_test

# Style (LS-27): ruff for Python, the LANCE .clang-format for C++ and CUDA.
NATIVE_SOURCES := $(wildcard lunasim/native/*.cpp lunasim/native/*.h lunasim/gpu/*.cu)
RUFF ?= ruff
CLANG_FORMAT ?= clang-format
.PHONY: lint format check
lint:
	$(RUFF) format --check .
	$(RUFF) check .
	$(CLANG_FORMAT) --dry-run --Werror $(NATIVE_SOURCES)
# Everything a PR should pass: CI's checks plus the GPU tests where there is a GPU.
check: lint test gpu-test

format:
	$(RUFF) format .
	$(RUFF) check --fix .
	$(CLANG_FORMAT) -i $(NATIVE_SOURCES)
