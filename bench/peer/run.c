#define _GNU_SOURCE
#include "scene.h"

#include <inttypes.h>
#include <linux/perf_event.h>
#include <math.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

#define BIN "tools/build/peer/"
#define LEN(a) (sizeof(a)/sizeof((a)[0]))
_Static_assert(sizeof(Settings)==80 && sizeof(Body)==44 && sizeof(Joint)==20 &&
               sizeof(Counts)==28 && sizeof(State)==60, "unexpected wire layout");
static const char *names[] = {"hirsel","scalar","sse2","avx2"};
static const char *images[] = {BIN "hirsel",BIN "scalar",BIN "simd",BIN "simd"};
static const char *width[] = {NULL,"1","4","8"};
static const char *phases[] = {
    "step","pairs","collide","solve","solverSetup","constraints","prepareConstraints",
    "integrateVelocities","warmStart","solveImpulses","integratePositions","relaxImpulses",
    "restitution","storeImpulses","splitIslands","transforms","sensorHits","jointEvents",
    "hitEvents","refit","bullets","sleepIslands","sensors"
};

enum { MAX_ROUNDS = 31 };
typedef struct {
    double ns[MAX_ROUNDS], cycles[MAX_ROUNDS], instructions[MAX_ROUNDS];
    double setup[MAX_ROUNDS], warmup[MAX_ROUNDS], profile[LEN(phases)];
    Snapshot proof[3];
    uint64_t digest[3], contacts;
    int stable;
} Results;
static Results results[4];

static void require(int ok, const char *what) {
    if (!ok) {
        fprintf(stderr, "peer: %s\n", what);
        exit(2);
    }
}

static int counter(pid_t child, int event, int group) {
    struct perf_event_attr a = {
        .size = sizeof a, .type = PERF_TYPE_HARDWARE, .config = event,
        .disabled = 1, .exclude_kernel = 1, .exclude_hv = 1,
        .read_format = PERF_FORMAT_GROUP | PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING,
    };
    return syscall(SYS_perf_event_open, &a, child, -1, group, 0);
}

static uint64_t digest(const void *p, size_t n) {
    const unsigned char *b = p;
    uint64_t h = 14695981039346656037ull;
    for (size_t i = 0; i < n; i++) h = (h ^ b[i])*1099511628211ull;
    return h;
}

static void receive(FILE *f, void *p, size_t size) {
    require(fread(p, 1, size, f) == size, "short worker response");
}

static void signal_step(FILE *f) {
    require(fputc(1, f) != EOF && !fflush(f), "worker input");
}

static void measure(const Scene *s, int mode, int round) {
    int to[2], from[2];
    require(!pipe(to) && !pipe(from), "pipe");
    Settings c = s->cfg;
    size_t bytes = sizeof c + c.vertices*sizeof *s->vertex + c.bodies*sizeof(Body) + c.joints*sizeof(Joint);
    pid_t child = fork();
    require(child >= 0, "fork");
    if (!child) {
        char size[32];
        snprintf(size, sizeof size, "%zu", bytes);
        dup2(to[0], 0);
        dup2(from[1], 1);
        close(to[0]); close(to[1]); close(from[0]); close(from[1]);
        execl(images[mode], images[mode], mode ? width[mode] : size, round < 0 ? "proof" : NULL, NULL);
        _exit(127);
    }
    close(to[0]); close(from[1]);
    FILE *in = fdopen(to[1], "wb"), *out = fdopen(from[0], "rb");
    require(in && out, "fdopen");
    fwrite(&c, sizeof c, 1, in);
    fwrite(s->vertex, sizeof *s->vertex, c.vertices, in);
    fwrite(s->body, sizeof(Body), c.bodies, in);
    fwrite(s->joint, sizeof(Joint), c.joints, in);
    fflush(in);
    Results *r = results + mode;
    uint64_t setup, warmup, contacts, elapsed = 0;
    receive(out, &setup, 8);
    receive(out, &warmup, 8);
    int group = counter(child, PERF_COUNT_HW_CPU_CYCLES, -1);
    int inst = group < 0 ? -1 : counter(child, PERF_COUNT_HW_INSTRUCTIONS, group);
    for (int i = 0; i < 3; i++) {
        if (i) {
            uint64_t ns;
            if (inst >= 0) require(!ioctl(group, PERF_EVENT_IOC_ENABLE, PERF_IOC_FLAG_GROUP), "PMU enable");
            signal_step(in);
            receive(out, &ns, 8);
            if (inst >= 0) require(!ioctl(group, PERF_EVENT_IOC_DISABLE, PERF_IOC_FLAG_GROUP), "PMU disable");
            signal_step(in);
            elapsed += ns;
        }
        Snapshot snap;
        size_t size = sizeof(Counts) + c.bodies*sizeof(State);
        receive(out, &snap, size);
        uint64_t h = digest(&snap, size);
        if (round < 0) {
            memcpy(&r->proof[i], &snap, size);
            r->digest[i] = h;
            r->stable = 1;
        } else if (r->digest[i] != h) r->stable = 0;
    }
    receive(out, &contacts, 8);
    if (round < 0) {
        r->contacts = contacts;
        if (mode) receive(out, r->profile, sizeof r->profile);
    } else {
        r->setup[round] = setup;
        r->warmup[round] = warmup;
        r->ns[round] = (double)elapsed/c.steps;
        uint64_t pmu[5];
        if (inst >= 0 && read(group, pmu, sizeof pmu) == sizeof pmu && pmu[0] == 2 &&
            pmu[2] && pmu[1] == pmu[2]) {
            r->cycles[round] = (double)pmu[3]/c.steps;
            r->instructions[round] = (double)pmu[4]/c.steps;
        }
    }
    if (inst >= 0) close(inst);
    if (group >= 0) close(group);
    fclose(in); fclose(out);
    int status;
    require(waitpid(child, &status, 0) == child && status == 0, "worker failed");
}

typedef struct {
    double top, bottom, kinetic, error;
    int valid;
} Check;

static int near(double a, double b, double fraction) {
    return fabs(a-b) <= fraction * fmax(a,b);
}

typedef enum { POSITIONS, DROP, CONVEX_PILE } Comparison;

static Check inspect(const Scene *s, const Snapshot *p, const Snapshot *h, Comparison pile) {
    Check x = {.top=-INFINITY, .bottom=INFINITY, .valid=1};
    Counts c = p->counts;
    x.valid = c.bodies == s->cfg.bodies && c.joints == s->cfg.joints &&
              c.contacts < contact_cap(c.bodies) && c.points >= c.contacts && c.points <= 4*c.contacts;
    unsigned awake = 0;
    for (unsigned j = 0; j < s->cfg.bodies; j++) {
        const State *b = p->state+j, *a = h->state+j;
        double d = 0;
        x.valid &= isfinite(b->mass) && near(a->mass,b->mass,.00001) &&
                   (s->body[j].dynamic ? b->mass > 0 : b->mass == 0) && a->awake == b->awake;
        awake += b->awake;
        for (int k = 0; k < 4; k++) x.valid &= isfinite(b->q[k]);
        for (int k = 0; k < 3; k++) {
            x.valid &= isfinite(b->p[k]) && isfinite(b->v[k]) && isfinite(b->w[k]);
            d += (b->p[k]-a->p[k])*(b->p[k]-a->p[k]);
            x.kinetic += .5*b->mass*b->v[k]*b->v[k];
        }
        x.error = fmax(x.error,sqrt(d));
        if (!s->body[j].dynamic) continue;
        x.top = fmax(x.top,b->p[1]);
        x.bottom = fmin(x.bottom,b->p[1]);
        if (pile == DROP)
            x.valid &= fabs(b->p[0]) <= 2.75 && fabs(b->p[2]) <= 2.75 &&
                       b->p[1] >= .40 && b->p[1] <= 6;
        if (pile == CONVEX_PILE)
            x.valid &= fabs(b->p[0]) <= 7 && fabs(b->p[2]) <= 7 &&
                       b->p[1] >= .40 && b->p[1] <= 16;
    }
    x.valid &= isfinite(x.bottom) && isfinite(x.top) && isfinite(x.kinetic) && isfinite(x.error);
    x.valid &= awake == c.awake && awake == h->counts.awake;
    if (s->cfg.sleep) x.valid &= awake == 4;
    return x;
}

static int equivalent(const Scene *s, int m, Comparison pile, double distance, Check checks[3]) {
    const Results *r = results+m, *h = results;
    int pass = r->stable && near(r->contacts,h->contacts,pile ? .10 : .01);
    for (int i = 0; i < 3; i++) {
        const Snapshot *a = &h->proof[i], *b = &r->proof[i];
        Check x = inspect(s,b,a,pile);
        checks[i] = x;
        pass &= x.valid && near(a->counts.contacts,b->counts.contacts,pile ? .10 : 0) &&
                near(a->counts.points,b->counts.points,pile ? .10 : 0);
        if (pile) {
            Check y = inspect(s,a,a,pile);
            pass &= fabs(x.top-y.top) <= .15 && fabs(x.kinetic-y.kinetic) <=
                    500 + .30*fmax(x.kinetic,y.kinetic);
        } else pass &= x.error <= distance;
    }
    return pass;
}

static int compare(const void *p, const void *q) {
    double a = *(const double *)p, b = *(const double *)q;
    return (a>b)-(a<b);
}

static double summary(FILE *out, const char *name, double *a, int n) {
    double ordered[MAX_ROUNDS];
    fprintf(out,"\"%s\":",name);
    memcpy(ordered,a,n*sizeof(double));
    qsort(ordered,n,sizeof(double),compare);
    if (!ordered[0]) {
        fprintf(out,"null");
        return 0;
    }
    double median = (ordered[n/2]+ordered[(n-1)/2])/2;
    fprintf(out,"{\"median\":%.3f,\"min\":%.3f,\"max\":%.3f,\"rounds\":[",median,ordered[0],ordered[n-1]);
    for (int i=0;i<n;i++) fprintf(out,"%s%.3f",i?",":"",a[i]);
    fprintf(out,"]}");
    return median;
}

static void number(FILE *out, const char *key, double value) {
    fprintf(out,",\"%s\":",key);
    if (isfinite(value)) fprintf(out,"%.8g",value);
    else fprintf(out,"null");
}

static int report(FILE *out, const Scene *s, const char *name, int n) {
    Settings c = s->cfg;
    Comparison pile = !strcmp(name,"convex_pile") ? CONVEX_PILE :
                      !strcmp(name,"drop") ? DROP : POSITIONS;
    double distance = !strcmp(name,"pressed") ? .10 : .01;
    int pass[4], ok = 1;
    Check checks[4][3];
    for (int m=0;m<4;m++) ok &= pass[m] = equivalent(s,m,pile,distance,checks[m]);
    fprintf(out,"{\"scene\":\"%s\",\"comparison\":\"%s\",\"equivalent\":%s,"
            "\"bodies\":%u,\"joints\":%u,\"hull_vertices\":%u,\"warmup_steps\":%u,\"steps\":%u,"
            "\"sleep\":%u,\"warm_start\":%u,\"continuous\":%u,\"substeps\":%u,\"dt\":%.9g,"
            "\"gravity_y\":%g,\"density\":%g,\"friction\":%g,\"restitution\":%g,"
            "\"hertz\":%g,\"damping_ratio\":%g,\"push_speed\":%g,\"restitution_threshold\":%g,"
            "\"max_speed\":%g,\"restitution_iterations\":%u,\"engines\":{",
            name,pile?"aggregate":"positions",ok?"true":"false",c.bodies,c.joints,c.vertices,
            c.warmup,c.steps,c.sleep,c.warm_start,c.continuous,c.substeps,c.dt,c.gravity,c.density,
            c.friction,c.restitution,c.hertz,c.damping,c.push,c.threshold,c.max_speed,c.iterations);
    double hirsel = 0;
    for (int m=0;m<4;m++) {
        Results *r = results+m;
        fprintf(out,"%s\"%s\":{\"equivalent\":%s,\"repeatable\":%s,\"contacts_per_step\":%.6f,",
                m?",":"",names[m],pass[m]?"true":"false",r->stable?"true":"false",(double)r->contacts/c.steps);
        double time = summary(out,"ns_per_step",r->ns,n);
        if (!m) hirsel = time;
        if (m && ok) fprintf(out,",\"hirsel_over_c\":%.6f",hirsel/time);
        fprintf(out,","); summary(out,"cycles_per_step",r->cycles,n);
        fprintf(out,","); summary(out,"instructions_per_step",r->instructions,n);
        fprintf(out,","); summary(out,"setup_ns",r->setup,n);
        fprintf(out,","); summary(out,"warmup_ns",r->warmup,n);
        if (m) {
            fprintf(out,",\"profile_ns_per_step\":{");
            for (unsigned i=0;i<LEN(phases);i++)
                fprintf(out,"%s\"%s\":%.3f",i?",":"",phases[i],r->profile[i]*1e6/c.steps);
            fprintf(out,"}");
        }
        fprintf(out,",\"checkpoints\":[");
        for (int i=0;i<3;i++) {
            Counts a = r->proof[i].counts;
            Check x = checks[m][i];
            fprintf(out,"%s{\"step\":%u,\"digest\":\"%016" PRIx64 "\",\"bodies\":%u,\"joints\":%u,"
                    "\"awake\":%u,\"touching\":%u,\"points\":%u,\"dormant\":%u,\"dormant_points\":%u",
                    i?",":"",c.warmup+i*c.steps/2,r->digest[i],a.bodies,a.joints,a.awake,a.contacts,
                    a.points,a.dormant,a.dormant_points);
            number(out,"min_y",x.bottom);
            number(out,"max_y",x.top);
            number(out,"linear_kinetic_j",x.kinetic);
            number(out,"max_error_m",x.error);
            fprintf(out,"}");
        }
        fprintf(out,"]}");
    }
    fprintf(out,"}}");
    if (!ok) fprintf(stderr,"peer: %s failed equivalence or repeatability\n",name);
    return ok;
}

static void field(FILE *out, const char *key, const char *value) {
    require(value && *value,"missing build metadata");
    fprintf(out,"\"%s\":\"",key);
    for (;*value && *value!='\n';value++) {
        if (*value == '"' || *value == '\\') fputc('\\',out);
        if (*value >= ' ') fputc(*value,out);
    }
    fprintf(out,"\",");
}

int main(int argc, char **argv) {
    require(argc==4 || argc==5,"expected CPU ROUNDS OUT [SCENE]");
    require(strspn(argv[1],"0123456789")==strlen(argv[1]) && *argv[1],"invalid CPU");
    int cpu=atoi(argv[1]), n=atoi(argv[2]);
    require(cpu>=0 && cpu<CPU_SETSIZE && n>=2 && n<=MAX_ROUNDS,"invalid CPU or rounds");
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu,&set);
    require(!sched_setaffinity(0,sizeof set,&set),"CPU outside allowed affinity");
    FILE *out=fopen(argv[3],"w");
    require(out!=NULL,"open output");
    double load;
    require(getloadavg(&load,1)==1,"load average");
    fprintf(out,"{\"schema_version\":1,\"cpu\":%d,\"threads\":1,\"load1_start\":%.2f,\"rounds\":%d,",cpu,load,n);
    const char *keys[] = {"cpu_model","physics_revision","box3d_revision","kit_revision","kit_sha256",
        "binary_sha256","compiler","c_flags","hirsel_flags","software_math","float_arithmetic"};
    for (unsigned i=0;i<LEN(keys);i++) field(out,keys[i],getenv(keys[i]));
    fprintf(out,"\"hirsel_float_width\":%s,",strstr(getenv("float_arithmetic")," packed=0") ? "1" : "null");
    fprintf(out,"\"c_modes\":{\"scalar\":\"-DBOX3D_DISABLE_SIMD (scalar, groups of 4)\","
            "\"sse2\":\"b3SetSIMDWidth(4)\",\"avx2\":\"runtime detected 8\"},"
            "\"tolerance\":{\"position_m\":0.01,\"pressed_position_m\":0.1,\"mass_fraction\":0.00001,\"contact_sum_fraction\":0.01,"
            "\"drop\":{\"contact_fraction\":0.10,\"height_m\":0.15,\"kinetic_fraction\":0.30,"
            "\"kinetic_floor_j\":500,\"min_y\":0.4,\"max_y\":6,\"max_abs_xz\":2.75},"
            "\"convex_pile\":{\"contact_fraction\":0.10,\"height_m\":0.15,\"kinetic_fraction\":0.30,"
            "\"kinetic_floor_j\":500,\"min_y\":0.4,\"max_y\":16,\"max_abs_xz\":7}},\"scenes\":[");
    const char *scenes[]={"pyramid","drop","pendulums","convex","sparse","sleep","mixed","flyby","sweep","joint_grid","capsules",
                          "large_pyramid","many_pyramids","convex_pile","large_grid","large_world","machines","pressed"};
    int ok=1;
    for (unsigned i=0;i<(argc==5?1:LEN(scenes));i++) {
        const char *name=argc==5 ? argv[4] : scenes[i];
        Scene s;
        describe(&s,name);
        require(s.cfg.bodies && s.cfg.steps%2==0,"invalid scene");
        memset(results,0,sizeof results);
        for (int round=-1;round<n;round++)
            for (int m=0;m<4;m++) measure(&s,(m+round+4)%4,round);
        if (i) fprintf(out,",");
        ok &= report(out,&s,name,n);
        fflush(out);
    }
    require(getloadavg(&load,1)==1,"load average");
    fprintf(out,"],\"load1_end\":%.2f}\n",load);
    require(!ferror(out) && !fclose(out),"write result");
    return !ok;
}
