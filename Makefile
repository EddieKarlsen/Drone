# Entry point for the common tasks. Every target picks its own
# environment (NCS toolchain or Isaac venv), so they never mix.
#
#   make help
#
# Variables can be overridden: make build BUILD_DIR=/tmp/x CONF="-DCONFIG_..."

SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
.DEFAULT_GOAL := help

REPO_DIR   := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
NCS_DIR    ?= $(HOME)/ncs/v3.2.4
ISAAC_PY   ?= $(HOME)/ISAC/.venv/bin/python3
BOARD      := native_sim/native/64
BUILD_DIR  ?= /tmp/drone_fc_build
FC_EXE     := $(BUILD_DIR)/fc/zephyr/zephyr.exe
NCS_ENV    := source $(REPO_DIR)/fc/scripts/ncs_env.sh

# Extra Kconfig/CMake arguments for `make build`, e.g.
#   make build CONF="-DCONFIG_DRONE_ALTITUDE_GROUND_TRUTH=y"
CONF       ?=
# Arguments passed through to the underlying tool (twister, pytest, sims).
ARGS       ?=

.PHONY: help build run test integ check pytest lint format tidy hooks \
        ab-variants fake-sim isaac plot clean

help:  ## Show this help
	@grep -E '^[a-zA-Z_-]+:.*## ' $(MAKEFILE_LIST) | \
		awk 'BEGIN {FS = ":.*## "}; {printf "  \033[36m%-12s\033[0m %s\n", $$1, $$2}'

# --- FC (NCS toolchain) -------------------------------------------------------

build:  ## Build the FC (CONF="-D..." for variants)
	$(NCS_ENV) && cd $(NCS_DIR) && \
		west build -b $(BOARD) $(REPO_DIR)/fc -d $(BUILD_DIR) --pristine -- $(CONF)

run:  ## Run the FC binary, waits for a sim (ARGS="--stop_at=30")
	$(FC_EXE) $(ARGS)

test:  ## FC unit tests, ztest with ASan/UBSan (ARGS="-s drone.fc.pid")
	$(REPO_DIR)/fc/scripts/run_tests.sh $(ARGS)

integ:  ## Integration tests against the real FC (ARGS="-k lockstep")
	$(REPO_DIR)/fc/scripts/run_integration.sh $(ARGS)

check: lint pytest test integ  ## Everything: lint, fast tests, unit and integration tests

ab-variants:  ## Build the A/B variants into /tmp/drone_ab
	$(REPO_DIR)/fc/scripts/build_ab_variants.sh

tidy:  ## clang-tidy on fc/src (needs `make build` first)
	BUILD_DIR=$(BUILD_DIR) $(REPO_DIR)/tools/run-clang-tidy.sh $(ARGS)

# --- Python (Isaac venv) -------------------------------------------------------

pytest:  ## Fast sim tests that do not need the FC binary
	cd $(REPO_DIR)/sim && $(ISAAC_PY) -m pytest -q --deselect tests/test_fc_integration.py tests $(ARGS)

fake-sim:  ## Vertical point-mass sim, no GPU (ARGS="--duration 20")
	cd $(REPO_DIR) && python3 sim/fake_sim.py $(ARGS)

isaac:  ## Isaac Lab sim (ARGS="--headless --max-steps 2200")
	cd $(REPO_DIR) && $(ISAAC_PY) sim/launch_hover_env.py $(ARGS)

plot:  ## Plot a recorded run (ARGS="runs/ab/diag/filter/seed_1")
	cd $(REPO_DIR) && $(ISAAC_PY) sim/plot_run.py $(ARGS)

# --- Code quality --------------------------------------------------------------

lint:  ## All pre-commit hooks on all files (format, lint, fast tests)
	cd $(REPO_DIR) && pre-commit run --all-files

format:  ## Format C/C++ and Python in place
	cd $(REPO_DIR) && git ls-files 'fc/*.c' 'fc/*.h' 'fc/*.cpp' 'fc/*.hpp' | xargs clang-format -i
	cd $(REPO_DIR) && ruff check --fix --quiet . && ruff format --quiet .

hooks:  ## Install the git hooks and blame config (once per clone)
	cd $(REPO_DIR) && pre-commit install
	cd $(REPO_DIR) && git config blame.ignoreRevsFile .git-blame-ignore-revs

clean:  ## Remove the default build directory
	rm -rf $(BUILD_DIR)
