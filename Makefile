CC     = gcc
CFLAGS = -O3 -Wall
LDLIBS = -lm
SDL    = $(shell sdl2-config --cflags --libs)

boids: boids.c
	$(CC) $(CFLAGS) boids.c -o boids $(SDL) $(LDLIBS)

run: boids
	./boids

clean:
	rm -f boids

.PHONY: run clean
