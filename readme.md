# Boids

Boids flocking simulation in the terminal, in C.

A small, self-contained demo written in **pure C** — no external libraries,
just the standard library and POSIX. Part of the [Corg-Labs](https://github.com/Corg-Labs)
collection of single-file C programs.

---

## How It Works

1. Each agent looks at neighbours within a radius
2. Three rules apply: separation, alignment and cohesion
3. Speed is clamped so the flock moves coherently
4. Direction is drawn as an arrow glyph

---

# Tutorial

This tutorial walks through every stage of the simulation as it appears in
`boids.c`, from data layout to terminal rendering.

## 1. The Boid Data Structure

Each agent is represented by a single struct holding position and velocity:

```c
typedef struct { double x,y,vx,vy; } B;
```

An array of `N` (60) such structs holds the entire flock:

```c
B b[N];
```

`x` and `y` are the screen-space coordinates; `vx` and `vy` are the velocity
components.  The compact struct keeps the hot loop cache-friendly.

## 2. Initialisation

At startup, every boid is placed at a random position within the terminal
dimensions (`W=90`, `H=44`) and given a random velocity in `[-1, 1]`:

```c
for (int i=0;i<N;i++){
    b[i].x=rand()%W; b[i].y=rand()%H;
    b[i].vx=(rand()%200-100)/100.0; b[i].vy=(rand()%200-100)/100.0;
}
```

The terminal is then cleared and the cursor hidden once before the main loop
starts:

```c
printf("\033[2J\033[?25l");
```

## 3. Neighbourhood Scan and the Three Flocking Rules

For every boid `i`, the inner loop checks every other boid `j` and acts on
those whose squared distance `d2 = dx²+dy²` is less than `100` (i.e. within
radius 10):

```c
for (int j=0;j<N;j++) if(j!=i){
    double dx=b[j].x-b[i].x, dy=b[j].y-b[i].y;
    double d2=dx*dx+dy*dy;
    if (d2<100){
        ax+=b[j].vx; ay+=b[j].vy;   /* alignment  accumulator */
        cx+=b[j].x;  cy+=b[j].y;    /* cohesion   accumulator */
        if (d2<9){ sx-=dx; sy-=dy; } /* separation (radius 3) */
        n++;
    }
}
```

After the scan the three steering nudges are applied to the velocity:

```c
if (n){
    ax/=n; ay/=n; cx/=n; cy/=n;
    b[i].vx += (ax-b[i].vx)*0.05 + (cx-b[i].x)*0.005 + sx*0.05;
    b[i].vy += (ay-b[i].vy)*0.05 + (cy-b[i].y)*0.005 + sy*0.05;
}
```

- **Alignment** (`ax`, `ay`) — steer towards the average heading of neighbours
  (factor `0.05`).
- **Cohesion** (`cx`, `cy`) — steer towards the average position of neighbours
  (factor `0.005`).
- **Separation** (`sx`, `sy`) — push away from boids that are too close, i.e.
  `d2 < 9` (factor `0.05`).

## 4. Speed Clamping and Wrap-around

After the velocity update, speed is capped at `1.5` to keep the flock coherent:

```c
double sp=sqrt(b[i].vx*b[i].vx+b[i].vy*b[i].vy);
if (sp>1.5){ b[i].vx=b[i].vx/sp*1.5; b[i].vy=b[i].vy/sp*1.5; }
```

The boid is then moved by its velocity, and toroidal (wrap-around) boundary
conditions ensure it re-enters from the opposite edge:

```c
b[i].x+=b[i].vx; b[i].y+=b[i].vy;
if (b[i].x<0) b[i].x+=W; if (b[i].x>=W) b[i].x-=W;
if (b[i].y<0) b[i].y+=H; if (b[i].y>=H) b[i].y-=H;
```

## 5. Rasterising to a Character Buffer

A 2-D character grid is cleared to spaces each frame, then each boid stamps
one arrow glyph at its integer grid position:

```c
for (int y=0;y<H;y++) for (int x=0;x<W;x++) buf[y][x]=' ';
for (int i=0;i<N;i++){
    int x=(int)b[i].x, y=(int)b[i].y;
    if (x>=0&&x<W&&y>=0&&y<H){
        double ang=atan2(b[i].vy,b[i].vx);
        char c='o';
        if (ang>-0.785&&ang<0.785) c='>';
        else if (ang>=0.785&&ang<2.356) c='v';
        else if (ang<=-0.785&&ang>-2.356) c='^';
        else c='<';
        buf[y][x]=c;
    }
}
```

`atan2` converts the velocity vector to an angle in radians.  The four
quadrants map to `>`, `v`, `^`, `<`; the threshold `0.785 ≈ π/4` so each
glyph covers a 90-degree arc.

## 6. Rendering and Frame Rate

The cursor is jumped to the top-left with `\033[H` (no flicker from a full
clear), and each row is written with `fwrite`:

```c
printf("\033[H");
for (int y=0;y<H;y++){ fwrite(buf[y],1,W,stdout); putchar('\n'); }
fflush(stdout);
usleep(40000);
```

`usleep(40000)` gives a ~25 fps target (40 ms per frame).  On exit,
`SIGINT` sets `running = 0` and the cleanup sequence re-shows the cursor and
clears the screen:

```c
printf("\033[0m\033[?25h\033[2J\033[H");
```

---

## Build

```
gcc boids.c -o boids -lm
```

## Run

```
./boids
```

## Controls

Press **Ctrl-C** to quit.
