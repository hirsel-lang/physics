#include "scene.h"
#include <string.h>
#include <stdlib.h>

static int add(Scene *s, Body b) {
    if (s->cfg.bodies == MAX_BODIES) abort();
    unsigned i = s->cfg.bodies++;
    s->body[i] = b;
    return i;
}

static void floor_box(Scene *s, float r) {
    add(s, (Body){BOX, 0, {0,-1,0}, {0}, {r,1,r}});
}

static void connect(Scene *s, int a, int b, float x, float y) {
    if (s->cfg.joints == MAX_JOINTS) abort();
    s->joint[s->cfg.joints++] = (Joint){a,b,{x,y,0}};
}

static void pyramid(Scene *s, int n, float x, float z) {
    for (int i = 0; i < n; i++)
        for (int j = i; j < n; j++)
            add(s, (Body){BOX,1,{x+(i+1-n)*.5f+j-i,i+.5f,z},{0},{.5f,.5f,.5f}});
}

void describe(Scene *s, const char *name) {
    *s = (Scene){.cfg = {
        .warmup = 24, .steps = 120, .warm_start = 1, .continuous = 1, .substeps = 4,
        .dt = 1.f/60, .gravity = -10, .density = 1000, .friction = .6f,
        .hertz = 30, .damping = 10, .push = 3, .threshold = 1, .max_speed = 400, .iterations = 2,
    }};
    if (!strcmp(name, "pyramid") || !strcmp(name, "large_pyramid")) {
        int large = !strcmp(name, "large_pyramid");
        floor_box(s, 400);
        s->cfg.density = 100;
        if (large) {
            s->cfg.warmup = 12;
            s->cfg.steps = 32;
        }
        pyramid(s, large ? 48 : 12, 0, 0);
    } else if (!strcmp(name, "many_pyramids")) {
        floor_box(s, 27.5f);
        s->cfg.density = 100;
        s->cfg.warmup = 12;
        s->cfg.steps = 32;
        for (int z = -2; z <= 2; z++)
            for (int x = -2; x <= 2; x++)
                pyramid(s, 10, 11*x, 13.25f*z);
    } else if (!strcmp(name, "drop")) {
        floor_box(s, 8);
        for (int d = -1; d <= 1; d += 2) {
            add(s, (Body){BOX,0,{3.4f*d,4,0},{0},{.25f,4,4}});
            add(s, (Body){BOX,0,{0,4,3.4f*d},{0},{4,4,.25f}});
        }
        s->cfg.warmup = 36;
        for (int k = 0; k < 5; k++)
            for (int i = 0; i < 36; i++)
                add(s, (Body){SPHERE,1,{i%6-2.5f+.06f*(k%2),1.2f+1.1f*k,i/6-2.5f},
                              {.13f*(i%3-1),0,.09f*(i%5-2)},{.46f}});
    } else if (!strcmp(name, "joint_grid") || !strcmp(name, "large_grid")) {
        s->cfg.warm_start = 0;
        int n = !strcmp(name, "large_grid") ? 32 : 10;
        if (n == 32) {
            s->cfg.warmup = 12;
            s->cfg.steps = 40;
        }
        for (int x = 0; x < n; x++) {
            for (int i = 0; i < n; i++) {
                int b = add(s, (Body){SPHERE,i>0,{x,-i,0},{0},{.4f}});
                if (i) connect(s, b-1, b, 0, -.5f);
                if (i && x) connect(s, b-n, b, .5f, 0);
            }
        }
    } else if (!strcmp(name, "convex") || !strcmp(name, "convex_pile")) {
        floor_box(s, 250);
        float hex[][2] = {{.5f,0},{.25f,.433f},{-.25f,.433f},{-.5f,0},{-.25f,-.433f},{.25f,-.433f}};
        for (int i = 0; i < 12; i++) {
            float *v = s->vertex[s->cfg.vertices++];
            v[0] = hex[i%6][0];
            v[1] = i < 6 ? -.5f : .5f;
            v[2] = hex[i%6][1];
        }
        int layers = !strcmp(name, "convex_pile") ? 16 : 2;
        if (layers == 16) s->cfg.steps = 60;
        for (int k = 0; k < layers; k++)
            for (int i = 0; i < 64; i++)
                add(s, (Body){HULL,1,{1.25f*(i%8-4),.5f+k,1.25f*(i/8-4)},{0},{0}});
    } else if (!strcmp(name, "sparse")) {
        s->cfg.gravity = 0;
        for (int i = 0; i < 512; i++)
            add(s, (Body){SPHERE,1,{2*(i%16),2*(i/16%8),2*(i/128)},
                          {.14f*(i%3-1),0,.06f*(i%5-2)},{.2f}});
    } else if (!strcmp(name, "sleep")) {
        s->cfg.sleep = 1;
        s->cfg.warmup = 90;
        floor_box(s, 40);
        for (int i = 0; i < 225; i++)
            add(s, (Body){SPHERE,1,{2*(i%15-7),.5f,2*(i/15-7)},{0},{.5f}});
        for (int i = 0; i < 4; i++)
            add(s, (Body){SPHERE,1,{18,.5f,2*i},{1,0,0},{.5f}});
    } else if (!strcmp(name, "machines")) {
        floor_box(s, 64);
        for (int i = 0; i < 12; i++)
            add(s, (Body){MACHINE,1,{11.03f*(i%4-1.5f),.5f,15*(i/4-1)},{0,0,2},{.5f,.5f,.5f}});
    } else if (!strcmp(name, "pressed")) {
        s->cfg.friction = .05f;
        add(s, (Body){MACHINE,1,{-5.5f,.5f,-8},{.1f,0,5},{.5f,.5f,.5f}});
        add(s, (Body){MACHINE,1,{5.5f,.5f,-7.5f},{-.1f,0,5},{.5f,.5f,.5f}});
        add(s, (Body){TERRAIN,0,{0,-.5f,0},{0},{32,.5f,32}});
        add(s, (Body){TERRAIN,0,{-12,1.5f,0},{0},{1,1.5f,32}});
        add(s, (Body){TERRAIN,0,{12,1.5f,0},{0},{1,1.5f,32}});
    } else if (!strcmp(name, "large_world")) {
        s->cfg.sleep = 1;
        s->cfg.warmup = 90;
        for (int i = 0; i < 48*48; i++)
            add(s, (Body){BOX,0,{10*(i%48)-235,0,10*(i/48)-235},{0},{5,.25f,5}});
        for (int i = 0; i < 38*38; i++)
            add(s, (Body){SPHERE,1,{10*(i%38)-185,1.5f,10*(i/38)-185},
                          {i<4 ? 1.f : 0,0,0},{.5f}});
    } else if (!strcmp(name, "flyby")) {
        s->cfg.warmup = 4;
        s->cfg.steps = 60;
        s->cfg.gravity = 0;
        for (int i = 0; i < 128; i++) {
            float y = 2*(i%16), z = 2*(i/16);
            add(s, (Body){SPHERE,1,{0,y,z},{60,0,0},{.2f}});
            for (int k = 0; k < 3; k++)
                add(s, (Body){SPHERE,0,{15.5f+20*k,y+.32f,z+.32f},{0},{.2f}});
        }
    } else if (!strcmp(name, "sweep")) {
        s->cfg.warmup = 4;
        s->cfg.steps = 60;
        floor_box(s, 40);
        for (int i = 0; i < 128; i++)
            add(s, (Body){SPHERE,1,{2*(i%16-8),6.2f+.38f*i,2*(i/16-4)},{0,-60,0},{.18f}});
    } else if (!strcmp(name, "pendulums")) {
        s->cfg.warm_start = 0;
        for (int i = 0; i < 100; i++) {
            int a = add(s, (Body){SPHERE,0,{2*(i%10),0,2*(i/10)},{0},{.4f}});
            add(s, (Body){SPHERE,1,{2*(i%10),-1,2*(i/10)},{0,0,.4f},{.4f}});
            connect(s, a, a+1, 0, -.5f);
        }
    } else if (!strcmp(name, "mixed") || !strcmp(name, "capsules")) {
        floor_box(s, 40);
        s->cfg.restitution = .25f;
        for (int i = 0; i < 24; i++) {
            float x = 2*i-23;
            int a = add(s, (Body){SPHERE,0,{x,3,0},{0},{.2f}});
            add(s, (Body){SPHERE,1,{x,2,0},{0,0,.4f},{.3f}});
            connect(s, a, a+1, 0, -.5f);
            add(s, (Body){BOX,1,{x,.5f,3},{0},{.5f,.5f,.5f}});
            add(s, (Body){SPHERE,1,{x,1.4f+.15f*(i%6),-3},{.35f,0,0},{.4f}});
            if (!strcmp(name,"capsules")) add(s, (Body){CAPSULE,1,{x,1.2f,6},{0},{.3f,.25f}});
        }
    }
}
