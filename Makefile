.PHONY: build test check clean

build:
	$(MAKE) -C firmware_c0

test:
	$(MAKE) -C tests test

check:
	sh scripts/check_layers.sh

clean:
	$(MAKE) -C firmware_c0 clean
