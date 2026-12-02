# ---- toolchain ----
CC      := gcc
CFLAGS  := -std=c99 -Og -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -g3 -Wfloat-equal -Wcast-align=strict -Wswitch-default -Wswitch-enum -Wconversion -Wpedantic -Wstrict-prototypes -Wmissing-prototypes -Wundef
DEPFLAGS := -MMD -MP
INC     := -Isrc -Ithird_party/unity
LDLIBS  := -lm
BUILD   := build

# ---- application sources (linked into main AND every test) ----
APP_SRCS := src/filters/my_mahony/MahonyAHRS.c\
src/zoro/zoro.c\
src/analysis/analysis.c

# ---- main executable ----
MAIN_SRC := src/main.c
MAIN_OBJ := $(MAIN_SRC:%.c=$(BUILD)/%.o)
MAIN_BIN := $(BUILD)/bin/main

# ---- tests to build (add more here as you write them) ----
TESTS   := tests/math/test_vec3.c\
tests/math/test_float.c\
tests/math/test_quaternion.c\
tests/filters/test_mahony_regression.c

# ---- test-only sources ----
TEST_SRCS := third_party/unity/unity.c

# ---- derived paths (mirror source tree under build/) ----
APP_OBJS       := $(APP_SRCS:%.c=$(BUILD)/%.o)
TEST_SRC_OBJS  := $(TEST_SRCS:%.c=$(BUILD)/%.o)
TEST_OBJS      := $(TESTS:%.c=$(BUILD)/%.o)
TEST_BINS      := $(TESTS:%.c=$(BUILD)/bin/%)

.PHONY: all main run test clean clangd
.SECONDARY:            # keep .o files between builds

all: $(MAIN_BIN) $(TEST_BINS)

main: $(MAIN_BIN)

run: $(MAIN_BIN)
	./$(MAIN_BIN)

# link main: explicit rule, takes precedence over the test pattern rule below
$(MAIN_BIN): $(MAIN_OBJ) $(APP_OBJS)
	@mkdir -p $(@D)
	$(CC) $^ $(LDLIBS) -o $@

# link tests: test object + app sources + Unity -> build/bin/tests/math/test_vec3
$(BUILD)/bin/%: $(BUILD)/%.o $(APP_OBJS) $(TEST_SRC_OBJS)
	@mkdir -p $(@D)
	$(CC) $^ $(LDLIBS) -o $@

# compile: foo.c -> build/foo.o (+ build/foo.d for header dependencies)
$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) $(DEPFLAGS) $(INC) -c $< -o $@

# original x-io Mahony uses exact float compares (ax == 0.0f); exempt only that file
$(BUILD)/src/filters/mahony/MahonyAHRS.o: CFLAGS += -Wno-float-equal

# ---- clangd: generate compile_flags.txt from the real build flags ----
# Drop flags that don't make sense in the editor:
#   -Werror              -> warnings would show as errors while typing
#   -Wcast-align=strict  -> GCC-only, clang rejects it
#   -g3                  -> irrelevant for analysis
CLANGD_FLAGS := -xc $(filter-out -Werror -Wcast-align=strict -g3,$(CFLAGS)) $(INC)

clangd:
	$(file >compile_flags.txt)
	$(foreach f,$(CLANGD_FLAGS),$(file >>compile_flags.txt,$(f)))

# build then run every test; stop at first failure
test: $(TEST_BINS)
	@for t in $^; do echo "== $$t"; ./$$t || exit 1; done

clean:
	rm -rf $(BUILD)

-include $(APP_OBJS:.o=.d) $(TEST_SRC_OBJS:.o=.d) $(TEST_OBJS:.o=.d) $(MAIN_OBJ:.o=.d)