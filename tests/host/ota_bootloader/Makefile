CC ?= gcc
CFLAGS := -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer \
	-DRCV_OTA_BL_HOST_TEST=1 -DCONFIG_BUILD_OUTPUT_UF2=1 -DCONFIG_SOC_NRF52840=1 \
	-I../../../src

.PHONY: check clean

test_receiver_ota_bl: test_receiver_ota_bl.c ../../../src/receiver_ota_bl.c ../../../src/receiver_ota_bl.h
	$(CC) $(CFLAGS) test_receiver_ota_bl.c ../../../src/receiver_ota_bl.c -o $@

check: test_receiver_ota_bl
	./test_receiver_ota_bl

clean:
	rm -f test_receiver_ota_bl
