CC ?= cc
.PHONY: test
test:
	$(CC) -std=c11 -Wall -Wextra -Werror -I../firmware_c0/App test_light.c ../firmware_c0/App/light_logic.c -o /tmp/lab2-light-test
	/tmp/lab2-light-test
