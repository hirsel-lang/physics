#define _POSIX_C_SOURCE 200809L
#include "scene.h"
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "physics_world.h"
#include "contact.h"
#include "simd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if !defined(NDEBUG) || defined(B3_ENABLE_ASSERT) || defined(BOX3D_VALIDATE) || B3_ENABLE_VALIDATION
#error "Only uninstrumented release Box3D builds are comparable"
#endif

static Scene scene;
static b3BodyId ids[MAX_BODIES];
static b3WorldId id;
static b3World *world;

static uint64_t ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return 1000000000ull * t.tv_sec + t.tv_nsec;
}

static void setup(Settings c) {
    b3WorldDef d = b3DefaultWorldDef();
    d.workerCount = 1;
    d.gravity.y = c.gravity;
    d.enableSleep = c.sleep;
    d.enableContinuous = c.continuous;
    d.contactHertz = c.hertz;
    d.contactDampingRatio = c.damping;
    d.contactSpeed = c.push;
    d.restitutionThreshold = c.threshold;
    d.restitutionIterations = c.iterations;
    d.maximumLinearSpeed = c.max_speed;
    id = b3CreateWorld(&d);
    world = b3GetWorldFromId(id);
    b3World_EnableWarmStarting(id, c.warm_start);
    for (unsigned i = 0; i < c.bodies; i++) {
        Body b = scene.body[i];
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b.dynamic ? b3_dynamicBody : b3_staticBody;
        def.position = (b3Pos){b.p[0], b.p[1], b.p[2]};
        def.linearVelocity = (b3Vec3){b.v[0], b.v[1], b.v[2]};
        def.enableSleep = c.sleep;
        ids[i] = b3CreateBody(id, &def);
        b3ShapeDef s = b3DefaultShapeDef();
        s.density = b.dynamic ? c.density : 1;
        s.baseMaterial.friction = b.shape == TERRAIN ? .7f : c.friction;
        s.baseMaterial.restitution = c.restitution;
        float x = b.size[0], y = b.size[1];
        if (b.shape == MACHINE) {
            for (int k = 0; k < 121; k++) {
                int dx = k%11-5, dz = k/11-5;
                int foot = abs(dx) == 5 && abs(dz) == 5;
                b3Vec3 center = {dx, foot ? 0 : 1, dz};
                b3BoxHull child = b3MakeOffsetBoxHull(x, y, b.size[2], center);
                b3CreateHullShape(ids[i], &s, &child.base);
            }
        } else if (b.shape == BOX || b.shape == TERRAIN) {
            b3BoxHull box = b3MakeBoxHull(x, y, b.size[2]);
            b3CreateHullShape(ids[i], &s, &box.base);
        } else if (b.shape == SPHERE) {
            b3Sphere sphere = {{0}, x};
            b3CreateSphereShape(ids[i], &s, &sphere);
        } else if (b.shape == CAPSULE) {
            b3Capsule capsule = {{0,-y,0}, {0,y,0}, x};
            b3CreateCapsuleShape(ids[i], &s, &capsule);
        } else {
            b3Vec3 vertices[MAX_POINTS];
            memcpy(vertices, scene.vertex, c.vertices * sizeof(b3Vec3));
            b3HullData *hull = b3CreateHull(vertices, c.vertices, MAX_POINTS);
            if (!hull) exit(3);
            b3CreateHullShape(ids[i], &s, hull);
            b3DestroyHull(hull);
        }
    }
    for (unsigned i = 0; i < c.joints; i++) {
        Joint j = scene.joint[i];
        b3SphericalJointDef def = b3DefaultSphericalJointDef();
        def.base.bodyIdA = ids[j.a];
        def.base.bodyIdB = ids[j.b];
        def.base.constraintHertz = c.hertz;
        def.base.constraintDampingRatio = c.damping;
        def.base.localFrameA.p = (b3Vec3){j.anchor[0],j.anchor[1],j.anchor[2]};
        def.base.localFrameB.p = (b3Vec3){-j.anchor[0],-j.anchor[1],-j.anchor[2]};
        b3CreateSphericalJoint(id, &def);
    }
}

static Counts touching(void) {
    Counts c = {0};
    for (int i = 0; i < world->contacts.count; i++) {
        b3Contact *p = world->contacts.data + i;
        if (p->setIndex < 0 || !(p->flags & b3_contactTouchingFlag)) continue;
        if (p->manifoldCount != 1) exit(4);
        if (p->setIndex == b3_awakeSet) {
            c.contacts++;
            c.points += p->manifolds[0].pointCount;
        } else {
            c.dormant++;
            c.dormant_points += p->manifolds[0].pointCount;
        }
    }
    return c;
}

static void checkpoint(void) {
    Counts c = touching();
    b3Counters counters = b3World_GetCounters(id);
    c.bodies = counters.bodyCount;
    c.joints = counters.jointCount;
    c.awake = b3World_GetAwakeBodyCount(id);
    fwrite(&c, sizeof c, 1, stdout);
    for (unsigned i = 0; i < scene.cfg.bodies; i++) {
        b3BodyId b = ids[i];
        b3Pos p = b3Body_GetPosition(b);
        b3Quat q = b3Body_GetRotation(b);
        b3Vec3 v = b3Body_GetLinearVelocity(b), w = b3Body_GetAngularVelocity(b);
        State s = {b3Body_GetMass(b), {p.x,p.y,p.z}, {q.v.x,q.v.y,q.v.z,q.s},
                   {v.x,v.y,v.z}, {w.x,w.y,w.z}, b3Body_IsAwake(b)};
        fwrite(&s, sizeof s, 1, stdout);
    }
    fflush(stdout);
}

static void send64(uint64_t n) {
    fwrite(&n, sizeof n, 1, stdout);
    fflush(stdout);
}

int main(int argc, char **argv) {
    if (argc < 2) return 2;
    Settings *c = &scene.cfg;
    if (!fread(c, sizeof *c, 1, stdin) || c->bodies > MAX_BODIES ||
        c->vertices > MAX_POINTS || c->joints > MAX_JOINTS ||
        fread(scene.vertex, sizeof *scene.vertex, c->vertices, stdin) != c->vertices ||
        fread(scene.body, sizeof(Body), c->bodies, stdin) != c->bodies ||
        fread(scene.joint, sizeof(Joint), c->joints, stdin) != c->joints) return 2;
    int width = atoi(argv[1]);
#ifdef B3_SIMD_NONE
    if (width != 1) return 3;
#else
    if (width == 4) b3SetSIMDWidth(4);
    if (width != 4 && width != 8) return 3;
#endif
    uint64_t t0 = ns();
    setup(*c);
    uint64_t t1 = ns();
    if (world->workerCount != 1 || world->simdWidth != (width == 1 ? 4 : width)) return 3;
    for (unsigned i = 0; i < c->warmup; i++) b3World_Step(id, c->dt, c->substeps);
    uint64_t t2 = ns();
    send64(t1-t0);
    send64(t2-t1);
    checkpoint();
    uint64_t contacts = 0;
    double sums[sizeof(b3Profile)/sizeof(float)] = {0};
    for (int half = 0; half < 2; half++) {
        if (getchar() == EOF) return 2;
        uint64_t start = ns();
        if (argc > 2) {
            for (unsigned i = 0; i < c->steps/2; i++) {
                b3World_Step(id, c->dt, c->substeps);
                contacts += touching().contacts;
                b3Profile p = b3World_GetProfile(id);
                float fields[sizeof p/sizeof(float)];
                memcpy(fields, &p, sizeof p);
                for (unsigned k = 0; k < sizeof fields/sizeof(float); k++) sums[k] += fields[k];
            }
        } else {
            for (unsigned i = 0; i < c->steps/2; i++) b3World_Step(id, c->dt, c->substeps);
        }
        send64(ns()-start);
        if (getchar() == EOF) return 2;
        checkpoint();
    }
    send64(contacts);
    if (argc > 2) fwrite(sums, sizeof sums, 1, stdout);
    b3DestroyWorld(id);
}
