# Invoke from the physics repository root.
BOX_REV := c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3
HIRSEL ?= hirsel
CPU ?= $(shell awk '/Cpus_allowed_list/{print int($$2)}' /proc/self/status)
ROUNDS ?= 5
OUT ?= box3d.json
PHYSICS_REV ?= $(shell git rev-parse HEAD)
BIN := tools/build/peer
SRC := bench/peer
FLAGS := -O3 -DNDEBUG -std=c17 -ffp-contract=off -g -march=x86-64 -msse2
HFLAGS := build bench --release --entry local/physics_bench@0/peer/main --grant Clock --grant Stdout --grant Stdin
INPUTS := $(shell git -C "$(BOX3D)" ls-files 'src/*.c' 2>/dev/null)
OBJECTS := $(patsubst src/%.c,%.o,$(INPUTS))
BUILD := $(BIN)/$(shell { $(CC) --version; echo "$(CC) $(FLAGS) $(BOX_REV)"; } | sha256sum | cut -c1-16)
INCLUDES := -I$(BOX3D)/src -I$(BOX3D)/include
.PHONY: run verify binaries
run: binaries
	@set -eu; h=$$(readlink -f "$$(command -v "$(HIRSEL)")"); \
	export kit_revision=$$(head -1 "$$(dirname "$$h")/revision") kit_sha256=$$(sha256sum "$$h" | cut -d' ' -f1); \
	export physics_revision="$(PHYSICS_REV)" box3d_revision=$(BOX_REV) hirsel_flags='$(HFLAGS)'; \
	export compiler="$$($(CC) --version | head -1)" c_flags='$(FLAGS) $(INCLUDES) -lm -pthread'; \
	export cpu_model="$$(awk -F': ' '/model name/{print $$2; exit}' /proc/cpuinfo)"; \
	export binary_sha256=$$(sha256sum $(BIN)/hirsel | cut -d' ' -f1); \
	export software_math=$$(readelf -wi $(BIN)/hirsel | awk '/DW_AT_name.*recipe_ops\/(sqrt|floor)32/{print $$NF; s++} END{if (!s) print "none"}' | paste -sd,); \
	export float_arithmetic=$$(objdump -d $(BIN)/hirsel | awk '/[[:space:]]v?(add|mul|div|sub|sqrt)ss /{s++} /[[:space:]]v?(add|mul|div|sub|sqrt)ps /{p++} END{if(s) printf "scalar=%d packed=%d",s,p}'); \
	$(BIN)/run $(CPU) $(ROUNDS) "$(OUT)" $(SCENE)

verify:
	@test -n "$(BOX3D)" && test "$$(git -C "$(BOX3D)" rev-parse HEAD)" = "$(BOX_REV)" && \
	test -z "$$(git -C "$(BOX3D)" status --porcelain -- src include)" || \
	{ echo 'Set BOX3D to a clean erincatto/box3d checkout at $(BOX_REV)' >&2; exit 1; }
	@mkdir -p $(BUILD)/scalar $(BUILD)/simd

$(BUILD)/scalar/%.o: $(BOX3D)/src/%.c | verify
	@$(CC) $(FLAGS) -DBOX3D_DISABLE_SIMD $(INCLUDES) -c $< -o $@

$(BUILD)/simd/%.o: $(BOX3D)/src/%.c | verify
	@$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(BIN)/scalar: $(addprefix $(BUILD)/scalar/,$(OBJECTS))
$(BIN)/scalar: EXTRA := -DBOX3D_DISABLE_SIMD
$(BIN)/simd: $(addprefix $(BUILD)/simd/,$(OBJECTS))
$(BIN)/scalar $(BIN)/simd: $(SRC)/box.c $(SRC)/scene.h verify
	@$(CC) $(FLAGS) $(EXTRA) $(INCLUDES) $(SRC)/box.c $(filter %.o,$^) -lm -pthread -o $@

binaries: $(BIN)/scalar $(BIN)/simd
	$(CC) -O2 -Wall -Wextra $(SRC)/run.c $(SRC)/scenes.c -lm -o $(BIN)/run
	$(HIRSEL) $(HFLAGS) -o $(BIN)/hirsel
