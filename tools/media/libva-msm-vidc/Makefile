# SPDX-License-Identifier: GPL-2.0-only
#
# VA-API backend for the APQ8064 VIDC decoder.

CC       ?= cc
CFLAGS   ?= -O2 -g
VA_CFLAGS := $(shell pkg-config --cflags libva)
WARN     := -Wall -Wextra -Wno-unused-parameter

TARGET   := msm_drv_video.so

all: $(TARGET)

SRCS     := src/msm_vidc_drv_video.c src/h264_headers.c src/v4l2_session.c

OBJS     := $(SRCS:.c=.o)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -shared -pthread -o $@ $(OBJS)

%.o: %.c src/h264_headers.h src/v4l2_session.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(VA_CFLAGS) $(WARN) -fPIC -fvisibility=hidden -pthread \
		-c -o $@ $<

clean:
	rm -f $(TARGET) $(OBJS)

.PHONY: all clean
