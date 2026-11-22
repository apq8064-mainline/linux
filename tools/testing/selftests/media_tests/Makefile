# SPDX-License-Identifier: GPL-2.0
#
CFLAGS += -I../ $(KHDR_INCLUDES)
TEST_GEN_PROGS := media_device_test media_device_open video_device_test
# Hardware-specific; run explicitly on a device with the msm8960-vidc driver.
TEST_FILES := msm8960_vidc.py msm8960_vidc_decoder.py msm8960_vidc_decode.py
TEST_FILES += msm8960_vidc_decode_gst.py msm8960_vidc_seek_gst.py

include ../lib.mk
