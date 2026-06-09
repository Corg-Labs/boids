# Boids Flocking Simulation in C

A real-time flocking simulation implementing Craig Reynolds' three steering rules — separation, alignment, cohesion — rendered as filled triangles via SDL2.

60 boids roam a toroidal 90 × 44 world, scaled up to a 960 × 640 true-color window. Each boid is drawn as a directional triangle pointing in its velocity vector, with per-boid color variations in the cyan–blue range.

---

# Features

- Reynolds flocking: separation, alignment, cohesion
- Toroidal wraparound on all four edges
- Speed clamping for coherent flock motion
- 60 boids at ~40 fps on modern hardware
- True 24‑bit color pixel rendering via SDL2 framebuffer
- 960 × 640 windowed output
- Each boid rendered as a filled triangle in direction of travel
- Per-boid color gradient (cyan → blue)
- Keyboard and Ctrl-C quit handling
- Written entirely in C

---

# How It Works

Every frame, each boid scans its neighbours within a radius of 10 units, accumulates three steering forces, updates its velocity, clamps speed, and moves. The triangle renderer then draws each boid as a filled triangle using barycentric coordinates directly into the pixel buffer.

---

# Tutorial / Flocking Algorithm

## 1. The Boid Struct

Each agent is a position-velocity pair:

```c
typedef struct { double x, y, vx, vy; } Boid;
```

An array of 60 such structs holds the entire flock. Compact layout keeps the O(n²) neighbour scan cache-friendly.

---

## 2. Initialisation

Boids spawn at random positions inside the 90 × 44 world and receive a random velocity in [−1, 1]:

```c
for (int i = 0; i < N; i++) {
    b[i].x  = rand() % W;
    b[i].y  = rand() % H;
    b[i].vx = (rand() % 200 - 100) / 100.0;
    b[i].vy = (rand() % 200 - 100) / 100.0;
}
```

---

## 3. Neighbourhood Scan

For every boid `i`, the inner loop checks every other boid `j` within squared distance 100 (radius 10):

```c
for (int j = 0; j < N; j++) if (j != i) {
    double dx = b[j].x - b[i].x;
    double dy = b[j].y - b[i].y;
    double d2 = dx * dx + dy * dy;
    if (d2 < 100) {
        ax += b[j].vx; ay += b[j].vy;          /* alignment */
        cx += b[j].x;  cy += b[j].y;           /* cohesion  */
        if (d2 < 9) { sx -= dx; sy -= dy; }    /* separation */
        n++;
    }
}
```

Three accumulators are filled in a single pass:
- **Alignment** — sum of neighbour velocities
- **Cohesion** — sum of neighbour positions
- **Separation** — sum of repulsion vectors from neighbours within radius 3

---

## 4. Steering Forces

After the scan, the three averaged forces are applied to the boid's velocity:

```c
if (n) {
    ax /= n; ay /= n; cx /= n; cy /= n;
    b[i].vx += (ax - b[i].vx) * 0.05    /* align toward avg heading */
             + (cx - b[i].x)  * 0.005   /* cohere toward avg position */
             + sx * 0.05;               /* separate from close neighbours */
    b[i].vy += (ay - b[i].vy) * 0.05
             + (cy - b[i].y)  * 0.005
             + sy * 0.05;
}
```

| Force      | Factor | Effect |
|------------|--------|--------|
| Alignment  | 0.05   | Steer toward average neighbour velocity |
| Cohesion   | 0.005  | Steer toward average neighbour position |
| Separation | 0.05   | Push away from neighbours within radius 3 |

These weights produce stable, organic flocking with realistic swirling and splitting.

---

## 5. Speed Clamping & Toroidal Wrap

Speed is capped at 1.5 to prevent boids from escaping the flock:

```c
double sp = sqrt(b[i].vx * b[i].vx + b[i].vy * b[i].vy);
if (sp > 1.5) {
    b[i].vx = b[i].vx / sp * 1.5;
    b[i].vy = b[i].vy / sp * 1.5;
}
b[i].x += b[i].vx; b[i].y += b[i].vy;
```

Toroidal boundary conditions wrap boids to the opposite edge:

```c
if (b[i].x < 0)  b[i].x += W;
if (b[i].x >= W) b[i].x -= W;
/* same for y */
```

---

## 6. Triangle Rasterisation with Barycentric Coordinates

Each boid is rendered as a filled triangle using barycentric coordinates. Three vertices define the arrowhead:

```
            tip (tx, ty)
              ▲
             / \
            /   \
    (lx,ly) ←───→ (rx,ry)      ← base
```

- **Tip:** 7 pixels forward along the velocity direction
- **Base:** 2 pixels back from centre, ±3 pixels perpendicular

```c
double nx = b[i].vx / sp, ny = b[i].vy / sp;
double px = -ny, py = nx;

int tx = cx + (int)(nx * len);         /* tip */
int bx = cx - (int)(nx * len * 0.25);   /* base centre */
int lx = bx - (int)(px * wid);          /* base left */
int rx = bx + (int)(px * wid);          /* base right */
```

The `fill_tri` function tests every pixel in the bounding box against the triangle using barycentric weights:

```c
double denom = 1.0 / ((y1 - y2)*(x0 - x2) + (x2 - x1)*(y0 - y2));
for (each pixel in bounding box) {
    double w0 = ((y1 - y2)*(x - x2) + (x2 - x1)*(y - y2)) * denom;
    double w1 = ((y2 - y0)*(x - x2) + (x0 - x2)*(y - y2)) * denom;
    double w2 = 1.0 - w0 - w1;
    if (w0 >= -ε && w1 >= -ε && w2 >= -ε)
        pixel = color;
}
```

---

## 7. Color Palette

| Element  | RGB               | Description                 |
|----------|-------------------|-----------------------------|
| Background | 10, 10, 20      | Near-black navy             |
| Boids    | Per-boid gradient | Cyan (30, 180, 200) → blue (80, 180, 255) |

Each boid gets a slightly different shade based on its index, making the flock visually distinguishable without breaking the unified colour impression.

---

## 8. Frame Timing

A 40 fps cap prevents busy-waiting while keeping the simulation smooth:

```c
Uint32 elapsed = SDL_GetTicks() - frame_start;
if (elapsed < 25) SDL_Delay(25 - elapsed);
```

---

# Build

```
git clone <this-repo>
cd boids
make
```

Or manually:

```
gcc boids.c -o boids -lm $(sdl2-config --cflags --libs)
```

**Dependencies:** SDL2 and a C compiler (`gcc`/`clang`).

Install SDL2 via Homebrew:

```
brew install sdl2
```

Or apt:

```
sudo apt install libsdl2-dev
```

---

# Run

```
./boids
```

Controls:
- **ESC** or **Q** — quit
- **Ctrl-C** — quit (fallback)

---

# Customizing

Edit the constants at the top of `boids.c`:

- `W`, `H` — simulation world size
- `N` — number of boids (higher = richer flocking, slower O(n²) scan)
- `WIN_W`, `WIN_H` — window resolution
- Steering weights (the `0.05`, `0.005` factors) — more/less aggressive flocking
- `col_bg` and `col_boid[]` palette — any RGB values
- `len`, `wid` in the triangle render — boid visual size

---

# Concepts Practiced

- Craig Reynolds' flocking: separation, alignment, cohesion
- O(n²) neighbourhood scan with squared-distance early exit
- Multi-accumulator single-pass force computation
- Velocity clamping for coherent group motion
- Toroidal boundary conditions with modular wrap
- Triangle rasterisation via barycentric coordinates
- SDL2 surface/pixel-buffer graphics
- Real-time animation loop with frame-rate capping
- Per-boid colour variation for visual depth

---

# Dependencies

- `SDL.h` — window management and pixel-buffer rendering
- `stdio.h` — `stderr` diagnostics
- `stdlib.h` — `NULL`, `EXIT_*` macros
- `string.h` — `memset`
- `math.h` — `sqrt`, `fabs`, `fmin`, `fmax`
- `time.h` — `time` for RNG seed
- `signal.h` — `SIGINT` handler
