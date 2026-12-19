# Makefile for the LiDAR exercise - FreeRTOS (POSIX port) version
#
#   make             build your program            -> ./build/lidar
#   make run         build and run yours           (no sudo needed)
#   make run SPEED=3 the same at speed 1, 2 or 3
#   make viewer      open the map viewer           (in a second terminal)
#   make clean       remove the build folder

CC                    := gcc
BIN                   := lidar
SPEED                 :=

BUILD_DIR             := ./build

FREERTOS_DIR_REL      ?= ../../FreeRTOS
FREERTOS_DIR          := $(FREERTOS_DIR_REL)

KERNEL_DIR            := ${FREERTOS_DIR}/Source

# FreeRTOSConfig.h, kernel headers and POSIX port headers
INCLUDE_DIRS          := -I.
INCLUDE_DIRS          += -I${KERNEL_DIR}/include
INCLUDE_DIRS          += -I${KERNEL_DIR}/portable/ThirdParty/GCC/Posix
INCLUDE_DIRS          += -I${KERNEL_DIR}/portable/ThirdParty/GCC/Posix/utils

# Application and kernel sources
SOURCE_FILES          := lidar.c lidar_plant.c
SOURCE_FILES          += $(wildcard ${KERNEL_DIR}/*.c)
# Memory manager (uses malloc() / free())
SOURCE_FILES          += ${KERNEL_DIR}/portable/MemMang/heap_3.c
# POSIX port
SOURCE_FILES          += ${KERNEL_DIR}/portable/ThirdParty/GCC/Posix/utils/wait_for_event.c
SOURCE_FILES          += ${KERNEL_DIR}/portable/ThirdParty/GCC/Posix/port.c

CFLAGS                :=    -ggdb3 -O2 -Wall
LDFLAGS               :=    -ggdb3 -pthread
LDLIBS                :=    -lm
CPPFLAGS              :=    $(INCLUDE_DIRS)

OBJ_FILES = $(addprefix $(BUILD_DIR)/,$(notdir $(SOURCE_FILES:.c=.o)))

vpath %.c $(sort $(dir $(SOURCE_FILES)))

DEP_FILE = $(OBJ_FILES:%.o=%.d)

all: ${BIN}

${BIN} : $(BUILD_DIR)/$(BIN)

${BUILD_DIR}/${BIN} : ${OBJ_FILES}
	-mkdir -p ${@D}
	$(CC) $^ ${LDFLAGS} $(LDLIBS) -o $@

-include ${DEP_FILE}

${BUILD_DIR}/%.o : %.c Makefile
	-mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -c $< -o $@

run: ${BIN}
	$(BUILD_DIR)/$(BIN) $(SPEED)

viewer:
	python3 lidar_viewer.py

clean:
	-rm -rf $(BUILD_DIR)

.PHONY: all ${BIN} run viewer clean
