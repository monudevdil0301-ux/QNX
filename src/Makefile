# Makefile for NeuroSurg-RT
# Supports BlackBerry QNX SDP 8.0 cross-compilation (qcc) and Windows/POSIX host builds (gcc)

TARGET = neurosurg_rt
SRCS = main.c resmgr_actuator.c rt_controller.c ai_sentinel.c chaos_injector.c \
       rcm_kinematics.c safety_filters.c safety_supervisor.c cia402.c \
       state_table.c ipc_server.c hal_robot.c
OBJS = $(SRCS:.c=.o)

ifeq ($(shell which qcc 2>/dev/null),)
    CC = gcc
    CFLAGS = -Wall -Wextra -O2 -std=c11 -D_GNU_SOURCE
    ifeq ($(OS),Windows_NT)
        TARGET = neurosurg_rt.exe
        LDFLAGS = -lwinmm -lws2_32 -lpthread -lm
    else
        LDFLAGS = -pthread -lm
    endif
else
    CC = qcc
    ARCH ?= x86_64
    CFLAGS = -Vgcc_nto$(ARCH) -Wall -Wextra -O2 -std=c11
    LDFLAGS = -Vgcc_nto$(ARCH) -lsocket -lm
endif

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $(TARGET) $(LDFLAGS)

%.o: %.c common.h rcm_kinematics.h safety_filters.h safety_supervisor.h cia402.h state_table.h ipc_server.h hal_robot.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) neurosurg_rt neurosurg_rt.exe

.PHONY: all clean
