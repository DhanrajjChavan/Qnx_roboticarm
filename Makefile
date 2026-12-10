# servotest - QNX robotic arm controller
#
#   make                         build for the Pi (aarch64le, debug)
#   make PLATFORM=x86_64         build for an x86_64 QNX target
#   make BUILD_PROFILE=release   optimised build (-O2)
#   make clean | rebuild
#
# Requires the QNX SDP 8.0 environment (qnxsdp-env.bat / qnxsdp-env.sh) so that qcc is on PATH.

ARTIFACT = servotest

# Target architecture: aarch64le (Raspberry Pi 4), x86_64, ...
PLATFORM ?= aarch64le

# Build profile: debug, release, profile, coverage
BUILD_PROFILE ?= debug

CONFIG_NAME ?= $(PLATFORM)-$(BUILD_PROFILE)
OUTPUT_DIR   = build/$(CONFIG_NAME)
TARGET       = $(OUTPUT_DIR)/$(ARTIFACT)

# ---- Toolchain ----
CC  = qcc -Vgcc_nto$(PLATFORM)
CXX = q++ -Vgcc_nto$(PLATFORM)_cxx
LD  = $(CC)

# ---- Libraries ----
LIBS += -lm -lsocket -lhiddi

# ---- Per-profile flags ----
CCFLAGS_release  += -O2
CCFLAGS_debug    += -g -O0 -fno-builtin
CCFLAGS_coverage += -g -O0 -ftest-coverage -fprofile-arcs
LDFLAGS_coverage += -ftest-coverage -fprofile-arcs
CCFLAGS_profile  += -g -O0 -finstrument-functions
LIBS_profile     += -lprofilingS

# ---- Common flags ----
CCFLAGS_all += -Wall -fmessage-length=0
CCFLAGS_all += $(CCFLAGS_$(BUILD_PROFILE))
LDFLAGS_all += $(LDFLAGS_$(BUILD_PROFILE))
LIBS_all    += $(LIBS_$(BUILD_PROFILE))
DEPS = -Wp,-MMD,$(@:%.o=%.d),-MT,$@

# ---- Sources (every .c under src/, recursively) ----
rwildcard = $(wildcard $(addprefix $1/*.,$2)) $(foreach d,$(wildcard $1/*),$(call rwildcard,$d,$2))
SRCS = $(call rwildcard, src, c)
OBJS = $(addprefix $(OUTPUT_DIR)/,$(addsuffix .o, $(basename $(SRCS))))

# ---- Rules ----
.PHONY: all clean rebuild

all: $(TARGET)

$(OUTPUT_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(DEPS) -o $@ $(INCLUDES) $(CCFLAGS_all) $(CCFLAGS) $<

$(TARGET): $(OBJS)
	$(LD) -o $(TARGET) $(LDFLAGS_all) $(LDFLAGS) $(OBJS) $(LIBS_all) $(LIBS)

clean:
	rm -fr $(OUTPUT_DIR)

rebuild: clean all

-include $(OBJS:%.o=%.d)
