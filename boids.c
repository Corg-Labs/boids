/* boids.c - Boids flocking (separation, alignment, cohesion).
 * Build: gcc boids.c -o boids -lm */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <signal.h>

#define W 90
#define H 44
#define N 60

static volatile int running = 1;
static void stop(int s){ (void)s; running = 0; }

typedef struct { double x,y,vx,vy; } B;

int main(void){
    signal(SIGINT, stop);
    srand((unsigned)time(NULL));
    B b[N];
    for (int i=0;i<N;i++){
        b[i].x=rand()%W; b[i].y=rand()%H;
        b[i].vx=(rand()%200-100)/100.0; b[i].vy=(rand()%200-100)/100.0;
    }
    char buf[H][W];
    printf("\033[2J\033[?25l");
    while (running){
        for (int i=0;i<N;i++){
            double ax=0,ay=0,cx=0,cy=0,sx=0,sy=0; int n=0;
            for (int j=0;j<N;j++) if(j!=i){
                double dx=b[j].x-b[i].x, dy=b[j].y-b[i].y;
                double d2=dx*dx+dy*dy;
                if (d2<100){
                    ax+=b[j].vx; ay+=b[j].vy;
                    cx+=b[j].x;  cy+=b[j].y;
                    if (d2<9){ sx-=dx; sy-=dy; }
                    n++;
                }
            }
            if (n){
                ax/=n; ay/=n; cx/=n; cy/=n;
                b[i].vx += (ax-b[i].vx)*0.05 + (cx-b[i].x)*0.005 + sx*0.05;
                b[i].vy += (ay-b[i].vy)*0.05 + (cy-b[i].y)*0.005 + sy*0.05;
            }
            double sp=sqrt(b[i].vx*b[i].vx+b[i].vy*b[i].vy);
            if (sp>1.5){ b[i].vx=b[i].vx/sp*1.5; b[i].vy=b[i].vy/sp*1.5; }
            b[i].x+=b[i].vx; b[i].y+=b[i].vy;
            if (b[i].x<0) b[i].x+=W; if (b[i].x>=W) b[i].x-=W;
            if (b[i].y<0) b[i].y+=H; if (b[i].y>=H) b[i].y-=H;
        }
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
        printf("\033[H");
        for (int y=0;y<H;y++){ fwrite(buf[y],1,W,stdout); putchar('\n'); }
        fflush(stdout);
        usleep(40000);
    }
    printf("\033[0m\033[?25h\033[2J\033[H");
    return 0;
}
