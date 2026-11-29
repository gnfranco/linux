# SPDX-License-Identifier: GPL-2.0-only
CFLAGS += -std=c11 -Wall -Wextra -Werror
TEST_GEN_PROGS := clock-lease cal-lease prepared runtime
include ../lib.mk

$(OUTPUT)/clock-lease: ../../../../drivers/soc/esp32s31-wifi-clock-lease.h
$(OUTPUT)/cal-lease: ../../../../drivers/soc/esp32s31-wifi-cal-lease.h
$(OUTPUT)/prepared: ../../../../drivers/soc/esp32s31-wifi-prepared.h
$(OUTPUT)/runtime: runtime.c $(addprefix ../../../../drivers/soc/esp32s31-wifi-,\
	runtime.h prepared.h cal-lease.h clock-lease.h)
	$(call msg,CC,,$@)
	$(Q)$(LINK.c) $< $(LDLIBS) -o $@
