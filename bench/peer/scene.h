#pragma once
#include <stdint.h>

enum { SPHERE, BOX, HULL, CAPSULE };
enum { MAX_BODIES = 600, MAX_JOINTS = 256, MAX_POINTS = 16, CONTACT_CAP = 2048 };
typedef struct {
    uint32_t shape, dynamic;
    float p[3], v[3], size[3];
} Body;
typedef struct {
    uint32_t a, b;
    float anchor[3];
} Joint;
typedef struct {
    uint32_t bodies, joints, vertices, warmup, steps, sleep, warm_start, continuous, substeps;
    float dt, gravity, density, friction, restitution, hertz, damping, push, threshold, max_speed;
    uint32_t iterations;
} Settings;
typedef struct {
    Settings cfg;
    Body body[MAX_BODIES];
    Joint joint[MAX_JOINTS];
    float vertex[MAX_POINTS][3];
} Scene;

typedef struct {
    uint32_t bodies, joints, awake, contacts, points, dormant, dormant_points;
} Counts;
typedef struct {
    float mass, p[3], q[4], v[3], w[3];
    uint32_t awake;
} State;
typedef struct {
    Counts counts;
    State state[MAX_BODIES];
} Snapshot;

void describe(Scene *s, const char *name);
