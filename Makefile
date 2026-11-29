# DBW-ECU build entry points (macOS / Linux, GNU make 3.81+).
#   make setup      install toolchain + Python venv (macOS, Homebrew)
#   make test       host unit tests + Python tests (no board needed)
#   make build      compile firmware for the UNO, record flash/RAM usage
#   make flash      upload to the UNO
#   make monitor    live serial monitor
#   make calibrate  two-point pedal calibration -> EEPROM
#   make measure    60 s idle timing measurement -> results/stage2_timing_idle.json
#   make bus        60 s HIL bus test (rates, E2E errors, RTT) -> results/stage2_bus.json
#   make cruise     HIL cruise scenarios flat/hill/setchange -> results/stage2_cruise_*
#   make drive      drive the simulated car with the real pedal and buttons
#   make sil        controller-in-the-loop on the Mac (no board) -> results/stage2_sil.json
#   make dtc        read DTCs (UDS 0x19)      make dtc-clear   clear DTCs (UDS 0x14)
#   make safety     Stage 3 fault-injection check -> results/stage3_safety_check.json
#   make hil        pytest HIL suite on the UNO -> results/stage4_hil_junit.xml
#   make campaign   ~2100 automated fault injections -> results/stage4_campaign.json/.png
#   make physical   manual physical-fault checklist with timing -> results/stage4_physical.json
#   make report     results/*.json -> README results section + resume bullets
#   make sim        run the firmware on the Mac as a simulated ECU (virtual port)

FQBN     ?= arduino:avr:uno
SKETCH   := firmware/dbw_ecu
FW_SRC   := $(SKETCH)/src
BUILD    := build
PORT     ?= $(shell ls /dev/cu.usbmodem* /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -n 1)
PY       ?= $(shell [ -x .venv/bin/python ] && echo .venv/bin/python || echo python3)
DURATION ?= 60
SIM_PORT ?= /tmp/dbw-ecu-sim

SHELL    := /bin/bash
CC       := clang
CXX      := clang++
WARN     := -Wall -Wextra -Werror
SAN      ?= -fsanitize=address,undefined -fno-omit-frame-pointer

LOGIC_C  := $(wildcard $(FW_SRC)/logic/*.c)
TEST_C   := $(wildcard tests/host/*.c)
FW_CPP   := $(wildcard $(FW_SRC)/app/*.cpp) $(wildcard $(FW_SRC)/drivers/*.cpp)
SIM_CPP  := host/sim/sim_hw.cpp host/sim/sim_main.cpp
STAGE    := 4

.PHONY: all setup test test-host test-py avrcheck build flash monitor measure calibrate info sim sim-measure \
        bus cruise drive sil pedal-map dtc dtc-clear diag-state safety safety-sim \
        hil hil-sim campaign campaign-sim physical report clean

all: test

setup:
	bash scripts/setup_mac.sh

# ---- host unit tests (pure logic, clang + sanitizers) ----------------------
$(BUILD)/host/unit_tests: $(LOGIC_C) $(TEST_C) $(wildcard $(FW_SRC)/logic/*.h) tests/host/tinytest.h
	@mkdir -p $(BUILD)/host
	$(CC) -std=c99 $(WARN) -Wconversion -g -O1 $(SAN) -I$(FW_SRC)/logic $(LOGIC_C) $(TEST_C) -o $@

test-host: $(BUILD)/host/unit_tests
	./$(BUILD)/host/unit_tests

# ---- simulated ECU: real firmware + mocked hardware --------------------------
$(BUILD)/host/logic/%.o: $(FW_SRC)/logic/%.c $(wildcard $(FW_SRC)/logic/*.h)
	@mkdir -p $(BUILD)/host/logic
	$(CC) -std=c99 $(WARN) -g -O1 -c $< -o $@

LOGIC_O := $(patsubst $(FW_SRC)/logic/%.c,$(BUILD)/host/logic/%.o,$(LOGIC_C))

$(BUILD)/host/ecu_sim: $(LOGIC_O) $(FW_CPP) $(SIM_CPP) $(wildcard host/sim/*.h) $(wildcard $(FW_SRC)/*/*.h) $(wildcard $(FW_SRC)/*.h)
	$(CXX) -std=gnu++11 $(WARN) -g -O1 -Ihost/sim $(FW_CPP) $(SIM_CPP) $(LOGIC_O) -lm -o $@

sim: $(BUILD)/host/ecu_sim
	./$(BUILD)/host/ecu_sim --pty $(SIM_PORT) --eeprom $(BUILD)/host/eeprom.bin --seed-cal

sim-measure: $(BUILD)/host/ecu_sim
	$(PY) tools/sim_run.py --sim ./$(BUILD)/host/ecu_sim --port $(SIM_PORT) -- \
	    bench bus --duration 10 --out $(BUILD)/host/sim_bus.json

# ---- SIL: firmware control code as a shared library, driven by the Python model --
$(BUILD)/host/libdbw_sil.so: $(LOGIC_C) host/sil/sil_api.c $(wildcard $(FW_SRC)/logic/*.h) $(FW_SRC)/params.h
	@mkdir -p $(BUILD)/host
	$(CC) -std=c99 $(WARN) -O2 -fPIC -shared -I$(FW_SRC)/logic host/sil/sil_api.c $(LOGIC_C) -o $@

$(BUILD)/host/frame_vectors: $(LOGIC_C) host/sil/frame_vectors.c
	$(CC) -std=c99 $(WARN) -O1 -I$(FW_SRC)/logic host/sil/frame_vectors.c $(LOGIC_C) -o $@

sil: $(BUILD)/host/libdbw_sil.so
	$(PY) tools/sil.py --lib $< --scenario all --out results/stage2_sil.json

pedal-map:
	$(PY) tools/gen_pedal_map.py

# ---- AVR compile check with clang's AVR backend (skipped if unavailable) ----
avrcheck:
	@if $(CC) --print-targets 2>/dev/null | grep -q avr; then \
	  bash scripts/avrcheck.sh; \
	else echo "avrcheck: this clang has no AVR backend (normal for Apple clang) - skipped"; fi

test-py: $(BUILD)/host/ecu_sim $(BUILD)/host/libdbw_sil.so $(BUILD)/host/frame_vectors
	$(PY) -m pytest -q tests/py

test: test-host avrcheck test-py

# ---- real UNO -----------------------------------------------------------------
build:
	@mkdir -p $(BUILD)/fw results
	set -o pipefail; arduino-cli compile --fqbn $(FQBN) --warnings all --output-dir $(BUILD)/fw $(SKETCH) 2>&1 | tee results/stage$(STAGE)_build_output.txt
	$(PY) tools/parse_build.py results/stage$(STAGE)_build_output.txt --stage $(STAGE) --out results/stage$(STAGE)_build.json

flash:
	@test -n "$(PORT)" || (echo "No serial port found. Plug in the UNO, then run: arduino-cli board list" && exit 1)
	arduino-cli upload -p $(PORT) --fqbn $(FQBN) --input-dir $(BUILD)/fw $(SKETCH)

monitor:
	$(PY) tools/monitor.py --port "$(PORT)" live

measure:
	$(PY) tools/monitor.py --port "$(PORT)" measure --duration $(DURATION) --out results/stage$(STAGE)_timing_idle.json

calibrate:
	$(PY) tools/monitor.py --port "$(PORT)" calibrate

bus:
	$(PY) tools/bench.py --port "$(PORT)" bus --duration $(DURATION)

cruise:
	$(PY) tools/bench.py --port "$(PORT)" cruise --scenario all --stage $(STAGE)

dtc:
	$(PY) tools/diag.py --port "$(PORT)" dtc

dtc-clear:
	$(PY) tools/diag.py --port "$(PORT)" clear

diag-state:
	$(PY) tools/diag.py --port "$(PORT)" state

safety:
	$(PY) tools/safety_check.py --port "$(PORT)" --out results/stage3_safety_check.json

hil:
	$(PY) -m pytest -v tests/hil --port "$(PORT)" --junitxml=results/stage4_hil_junit.xml

hil-sim: $(BUILD)/host/ecu_sim
	$(PY) -m pytest -q tests/hil --sim-binary ./$(BUILD)/host/ecu_sim

campaign:
	$(PY) tools/campaign.py --port "$(PORT)"

campaign-sim: $(BUILD)/host/ecu_sim
	$(PY) tools/sim_run.py --sim ./$(BUILD)/host/ecu_sim --port $(SIM_PORT) -- \
	    campaign --singles 200 --bursts 14 --out $(BUILD)/host/sim_campaign.json

physical:
	$(PY) tools/physical_check.py --port "$(PORT)"

report:
	$(PY) tools/report.py

safety-sim: $(BUILD)/host/ecu_sim
	$(PY) tools/sim_run.py --sim ./$(BUILD)/host/ecu_sim --port $(SIM_PORT) -- \
	    safety_check --include-destructive --out $(BUILD)/host/sim_safety.json

drive:
	$(PY) tools/bench.py --port "$(PORT)" drive

info:
	$(PY) tools/monitor.py --port "$(PORT)" info

clean:
	rm -rf $(BUILD)
