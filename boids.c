/*
 * boids.c - Boids flocking simulation (SDL2)
 *
 * Reynolds flocking rules: separation, alignment, cohesion.
 * Each boid is rendered as a filled triangle pointing in its
 * direction of travel on a true-color SDL2 framebuffer.
 *
 * Build:
 *   gcc boids.c -o boids -lm $(sdl2-config --cflags --libs)
 * Run:
 *   ./boids
 *
 * Controls:
 *   ESC or Q  - quit
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <SDL.h>

#define W          90
#define H          44
#define N          60
#define WIN_W      960
#define WIN_H      640

#define SCALE_X ((double)WIN_W / W)
#define SCALE_Y ((double)WIN_H / H)

static volatile int running = 1;
static void handle_sigint(int s) { (void)s; running = 0; }

typedef struct { double x, y, vx, vy; } Boid;

static void fill_tri(Uint32 *pixels, int pitch, int sw, int sh,
                     int x0, int y0, int x1, int y1, int x2, int y2,
                     Uint32 color)
{
    int minX = fmin(fmin(x0, x1), x2);
    int maxX = fmax(fmax(x0, x1), x2);
    int minY = fmin(fmin(y0, y1), y2);
    int maxY = fmax(fmax(y0, y1), y2);
    if (minX < 0) minX = 0;
    if (maxX >= sw) maxX = sw - 1;
    if (minY < 0) minY = 0;
    if (maxY >= sh) maxY = sh - 1;

    double denom = (double)((y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2));
    if (fabs(denom) < 1e-12) return;
    denom = 1.0 / denom;

    for (int y = minY; y <= maxY; y++) {
        Uint32 *row = &pixels[y * pitch];
        for (int x = minX; x <= maxX; x++) {
            double w0 = ((y1 - y2) * (x - x2) + (x2 - x1) * (y - y2)) * denom;
            double w1 = ((y2 - y0) * (x - x2) + (x0 - x2) * (y - y2)) * denom;
            double w2 = 1.0 - w0 - w1;
            if (w0 >= -0.001 && w1 >= -0.001 && w2 >= -0.001)
                row[x] = color;
        }
    }
}

int main(void)
{
    signal(SIGINT, handle_sigint);
    srand((unsigned)time(NULL));

    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }

    SDL_Window *win = SDL_CreateWindow(
        "Boids Flocking",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        WIN_W, WIN_H, SDL_WINDOW_SHOWN);
    if (!win) {
        fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    SDL_Surface *surf = SDL_GetWindowSurface(win);
    SDL_PixelFormat *fmt = surf->format;
    int pitch = surf->pitch / 4;

    Boid b[N];
    for (int i = 0; i < N; i++) {
        b[i].x  = rand() % W;
        b[i].y  = rand() % H;
        b[i].vx = (rand() % 200 - 100) / 100.0;
        b[i].vy = (rand() % 200 - 100) / 100.0;
    }

    Uint32 col_bg = SDL_MapRGB(fmt, 10, 10, 20);
    Uint32 col_boid[N];
    for (int i = 0; i < N; i++) {
        float t = (float)i / N;
        col_boid[i] = SDL_MapRGB(fmt,
            30 + (Uint8)(t * 50),
            180 + (Uint8)((1.0f - t) * 60),
            200 + (Uint8)(t * 55));
    }

    while (running) {
        Uint32 frame_start = SDL_GetTicks();

        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT)   running = 0;
            if (ev.type == SDL_KEYDOWN &&
                (ev.key.keysym.sym == SDLK_ESCAPE ||
                 ev.key.keysym.sym == SDLK_q))
                running = 0;
        }

        /* ── physics ── */
        for (int i = 0; i < N; i++) {
            double ax = 0, ay = 0, cx = 0, cy = 0, sx = 0, sy = 0;
            int n = 0;
            for (int j = 0; j < N; j++) if (j != i) {
                double dx = b[j].x - b[i].x;
                double dy = b[j].y - b[i].y;
                double d2 = dx * dx + dy * dy;
                if (d2 < 100) {
                    ax += b[j].vx; ay += b[j].vy;
                    cx += b[j].x;  cy += b[j].y;
                    if (d2 < 9) { sx -= dx; sy -= dy; }
                    n++;
                }
            }
            if (n) {
                ax /= n; ay /= n; cx /= n; cy /= n;
                b[i].vx += (ax - b[i].vx) * 0.05
                         + (cx - b[i].x)  * 0.005
                         + sx * 0.05;
                b[i].vy += (ay - b[i].vy) * 0.05
                         + (cy - b[i].y)  * 0.005
                         + sy * 0.05;
            }
            double sp = sqrt(b[i].vx * b[i].vx + b[i].vy * b[i].vy);
            if (sp > 1.5) {
                b[i].vx = b[i].vx / sp * 1.5;
                b[i].vy = b[i].vy / sp * 1.5;
            }
            b[i].x += b[i].vx;
            b[i].y += b[i].vy;
            if (b[i].x < 0)  b[i].x += W;
            if (b[i].x >= W)  b[i].x -= W;
            if (b[i].y < 0)  b[i].y += H;
            if (b[i].y >= H)  b[i].y -= H;
        }

        /* ── render ── */
        if (SDL_MUSTLOCK(surf))
            SDL_LockSurface(surf);

        Uint32 *pixels = (Uint32 *)surf->pixels;

        for (int y = 0; y < WIN_H; y++) {
            Uint32 *row = &pixels[y * pitch];
            for (int x = 0; x < WIN_W; x++)
                row[x] = col_bg;
        }

        for (int i = 0; i < N; i++) {
            double sp = sqrt(b[i].vx * b[i].vx + b[i].vy * b[i].vy);
            if (sp < 0.001) continue;

            double nx = b[i].vx / sp, ny = b[i].vy / sp;
            double px = -ny, py = nx;

            int cx = (int)(b[i].x * SCALE_X);
            int cy = (int)(b[i].y * SCALE_Y);
            int len = 7, wid = 3;

            int tx = cx + (int)(nx * len);
            int ty = cy + (int)(ny * len);
            int bx = cx - (int)(nx * len * 0.25);
            int by = cy - (int)(ny * len * 0.25);
            int lx = bx - (int)(px * wid);
            int ly = by - (int)(py * wid);
            int rx = bx + (int)(px * wid);
            int ry = by + (int)(py * wid);

            fill_tri(pixels, pitch, WIN_W, WIN_H,
                     tx, ty, lx, ly, rx, ry, col_boid[i]);
        }

        if (SDL_MUSTLOCK(surf))
            SDL_UnlockSurface(surf);

        SDL_UpdateWindowSurface(win);

        Uint32 elapsed = SDL_GetTicks() - frame_start;
        if (elapsed < 25)
            SDL_Delay(25 - elapsed);
    }

    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
