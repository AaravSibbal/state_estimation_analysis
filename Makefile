# ---- toolchain ----
CC      := gcc
CFLAGS  := -std=c99 -Og -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -g3 -Wfloat-equal -Wcast-align=strict -Wswitch-default -Wswitch-enum -Wconversion -Wpedantic -Wstrict-prototypes -Wmissing-prototypes -Wundef 
INC     := -Isrc -Ithird_party/unity
LDLIBS  := -lm
BUILD   := build

# ---- tests to build (add more here as you write them) ----
TESTS   := tests/math/test_vec3.c tests/math/test_float.c tests/math/test_quaternion.c

# ---- source files linked into every test ----
# vec3 is header-only, so for now this is just Unity.
# Later: add e.g. src/filters/my_mahony/my_mahony.c
SRCS    := third_party/unity/unity.c

# ---- derived paths (mirror source tree under build/) ----
SRC_OBJS  := $(SRCS:%.c=$(BUILD)/%.o)
TEST_OBJS := $(TESTS:%.c=$(BUILD)/%.o)
TEST_BINS := $(TESTS:%.c=$(BUILD)/bin/%)

.PHONY: all test clean
.SECONDARY:            # keep .o files between builds

all: $(TEST_BINS)

# link: test object + shared sources -> build/bin/tests/math/test_vec3
$(BUILD)/bin/%: $(BUILD)/%.o $(SRC_OBJS)
	@mkdir -p $(@D)
	$(CC) $^ $(LDLIBS) -o $@

# compile: foo.c -> build/foo.o (creates subfolders as needed)
$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) $(INC) -c $< -o $@

# ---- clangd: generate compile_flags.txt from the real build flags ----
# Drop flags that don't make sense in the editor:
#   -Werror              -> warnings would show as errors while typing
#   -Wcast-align=strict  -> GCC-only, clang rejects it
#   -g3                  -> irrelevant for analysis
CLANGD_FLAGS := -xc $(filter-out -Werror -Wcast-align=strict -g3,$(CFLAGS)) $(INC)

.PHONY: clangd
clangd:
	$(file >compile_flags.txt)
	$(foreach f,$(CLANGD_FLAGS),$(file >>compile_flags.txt,$(f)))


# build then run every test; stop at first failure
test: $(TEST_BINS)
	@for t in $^; do echo "== $$t"; ./$$t || exit 1; done

clean:
	rm -rf $(BUILD)

-include $(SRC_OBJS:.o=.d) $(TEST_OBJS:.o=.d)