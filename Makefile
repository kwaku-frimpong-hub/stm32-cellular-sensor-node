CC ?= cc
CFLAGS ?= -O2
WARN := -std=c11 -Wall -Wextra -Werror -pedantic
.PHONY: test sanitize clean

build/sensor-tests: starter.c test_sensor.c sensor_node.h
	mkdir -p build
	$(CC) $(WARN) $(CFLAGS) starter.c test_sensor.c -o $@

test: build/sensor-tests
	./build/sensor-tests

sanitize:
	mkdir -p build
	$(CC) $(WARN) -g -fsanitize=address,undefined starter.c test_sensor.c -o build/sensor-tests-sanitized
	ASAN_OPTIONS=detect_leaks=0 ./build/sensor-tests-sanitized

clean:
	rm -rf build
