CC ?= cc
CFLAGS ?= -std=c99 -O2 -g -Wall -Wextra -Wpedantic
CPPFLAGS += -Iinclude

AVR_CC ?= avr-gcc
AVR_SIZE ?= avr-size
AVR_FLAGS = -std=c99 -mmcu=atmega328p -DF_CPU=16000000UL -Os -Wall -Wextra -Iinclude

BUILD := build
SRC := $(wildcard src/*.c)
HDR := $(wildcard include/*.h)
SKETCH := $(BUILD)/arduino/robot

# Sterownik: it2 (domyślnie, interval type-2 Sugeno),
# t1 (te same reguły, type-1) albo crisp (ostre if/else do porównania).
CONTROLLER ?= it2
SIM_BIN ?= $(BUILD)/robot_sim

.PHONY: all sim avr-check arduino clean

all: sim

sim: $(SIM_BIN)

$(SIM_BIN): $(SRC) hal/sim/hal_sim.c $(HDR) | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -DCTRL_$(CONTROLLER) -D_POSIX_C_SOURCE=200809L \
		-o $@ $(SRC) hal/sim/hal_sim.c -lm

# Kompilacja pod AVR (bez HAL) – wcześnie widać błędy na Uno i zużycie RAM (2048 B).
avr-check: $(SRC) $(HDR) | $(BUILD)
	@mkdir -p $(BUILD)/avr
	@for f in $(SRC); do \
		echo "avr-gcc $$f"; \
		$(AVR_CC) $(AVR_FLAGS) -DCTRL_$(CONTROLLER) -c $$f -o $(BUILD)/avr/$$(basename $$f .c).o || exit 1; \
	done
	$(AVR_SIZE) $(BUILD)/avr/*.o

arduino: $(SRC) $(HDR)
	@rm -rf $(SKETCH)
	@mkdir -p $(SKETCH)/src
	cp hal/arduino/robot.ino $(SKETCH)/
	cp $(SRC) $(HDR) hal/arduino/hal_arduino.cpp hal/arduino/hal_arduino_pins.h $(SKETCH)/src/
	@echo "Sketch ready: $(SKETCH)/robot.ino"

$(BUILD):
	@mkdir -p $@

clean:
	rm -rf $(BUILD)
