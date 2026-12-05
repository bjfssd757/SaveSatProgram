RTEMS_PREFIX ?= $(HOME)/rtems/6
BSP          ?= sparc-rtems6-erc32
TARGET       := build/savesat.exe

export PKG_CONFIG_PATH := $(RTEMS_PREFIX)/lib/pkgconfig

CC      := $(RTEMS_PREFIX)/bin/sparc-rtems6-gcc
CFLAGS  := $(shell pkg-config --cflags $(BSP)) -Iinclude -O2 -g -Wall -Wextra
LDFLAGS := $(shell pkg-config --libs $(BSP))

SRCS := $(shell find src -name '*.c')
OBJS := $(patsubst src/%.c, build/%.o, $(SRCS))
DEPS := $(OBJS:.o=.d)

all: $(TARGET)

$(TARGET): $(OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

build/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

run: $(TARGET)
	sparc-rtems6-sis -erc32 $(TARGET)

debug: $(TARGET)
	sparc-rtems6-sis -erc32 -gdb $(TARGET)

clean:
	rm -rf build

-include $(DEPS)

.PHONY: all run debug clean
