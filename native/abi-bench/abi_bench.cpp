// Havok ABI bench: scenes built through the Havok.dll C ABI the way the game builds them,
// run on the real Havok (linux-native-wrappers' libHavok.so and the game's Havok.dll) or
// on havok-shim (its libHavok.so first on LD_LIBRARY_PATH), to compare the two.
//
// usage: abi_bench Havok.dll sidecar [--seconds S] [--trace PREFIX] [SCENE...]
//
// Scenes (SE1-0292):
//   ugrid_api           HkUniformGridShape semantics: missing, hit and invalidated cells,
//                       child bookkeeping, the blocking shape request; prints a log
//   voxel_drop_small    3x3x3 small grid dropped 5 m onto flat voxel ground
//   voxel_drop_large    3x2x3 large grid dropped 5 m onto flat voxel ground
//   voxel_inside_small/large/deep  a grid spawned with its center 0.3 m (deep: 7 m) under
//                       flat voxel ground
//   voxel_slope15/30    small grid released on a 15 or 30 degree voxel slope
//   voxel_slab          a 50 x 10 x 50 m large grid spawned partly inside a 15 degree slope
//   voxel_slide         large grid pushed at 10 m/s over bumpy voxel ground
//   flat_slide_small/large  3x1x3 grid resting on flat voxel ground pushed to 10 m/s
//   grid_slide          small grid on a static large grid floor pushed to 10 m/s
//   voxel_invalidate    the cells under a resting grid invalidated and rebuilt
//   contact_api         the contact and collision events of a box dropped on a floor
//   character           the astronaut's HkCharacterRigidBody (MyCharacterProxy's settings)
//                       on a floor, driven like MyCharacter.UpdateMovement: stand, walk,
//                       jump, strafe, walk off the edge; prints state and motion per step
//   breakable           a breakable fixed constraint under a growing force: when it breaks
//   malleable           a malleable fixed (or prismatic) constraint pulling a box from 1 m
//                       off at strengths from 1e-5 to 1
//   rotor               a rotor top on a limited hinge with a velocity motor: turns,
//                       limits, braking torque; prints the angle the game reads
//   wheels              a chassis on four custom wheel constraints: settle, drive, coast,
//                       brake, steer; prints the chassis motion and the suspension
//   ball                a free sphere at rest on a floor tilted by BALL_SLOPE degrees;
//                       prints its motion (Havok holds it on a gentle slope, #1153)
//   restitution         small block boxes meeting head on, and hitting a fixed large block,
//                       at speeds from 0.5 to 20 m/s and restitutions 0 to 1, no gravity;
//                       prints the effective restitution (separation / approach speed)
//   masschanger         a box with HkMassChangerUtil (MyCharacter's: the other body's inverse
//                       mass zeroed for layer 16) runs into a box on layer 16, and into one
//                       on layer 15; prints their velocities after
//   queries             penetrations (shape, box, shape against shape) and shape casts
//                       against a box on a floor; prints what each reports
//   detector            a connector's detector: a 1 kg dynamic body with only a phantom
//                       bounding volume, on a fixed constraint 1.32 m off an 8 t grid resting
//                       on a floor (MyShipConnector); prints the grid's drift
//   phantom             a fixed phantom (bounding volume sphere around a phantom callback
//                       shape) two grids fall through, one filtered out by its system group;
//                       the phantom moved onto a sleeping box and removed; prints the enters
//                       and leaves
// Voxel ground is an HkUniformGridShape of 8 m cells (MyVoxelPhysicsBody's arguments) whose
// cells are BvCompressedMesh tiles of a height field, delivered lazily through the blocking
// shape request handler, as the game does when its prefetch hasn't caught up.

#include "havok_abi.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

static Vector3 v(double x, double y, double z) { return {float(x), float(y), float(z)}; }
static double len(Vector3 a) { return std::sqrt(double(a.X) * a.X + double(a.Y) * a.Y + double(a.Z) * a.Z); }
static Matrix translation(Vector3 p)
{
    Matrix m{};
    m.M[0] = m.M[5] = m.M[10] = m.M[15] = 1;
    m.M[12] = p.X;
    m.M[13] = p.Y;
    m.M[14] = p.Z;
    return m;
}

static const double L = 2.5, S = 0.5;
static const Vector3 G = {0.f, -9.81f, 0.f};
static const int VOXEL_LAYER = 28, GRID_LAYER = 15;

// ---- voxel ground

struct Terrain {
    Vector3 origin;                       // world position of the body (cell 0,0,0 corner)
    std::function<double(double, double)> height; // world x, z -> world y
    int requests = 0, requested_cells = 0;
    std::map<std::thread::id, int> threads;
};

static std::mutex g_terrain_mutex;
static std::map<void *, Terrain *> g_terrains;
static bool g_log_requests = false;
static const int CELLS_X = 16, CELLS_Y = 8, CELLS_Z = 16;
static const float CELL = 8.f;

// Mesh of the height field inside cell (cx, cy, cz), vertices in body space, or null if empty
static void *cell_mesh(Terrain &t, int cx, int cy, int cz)
{
    std::vector<Vector3> verts;
    std::vector<int32_t> idx;
    double y0 = cy * CELL - 0.5, y1 = (cy + 1) * CELL + 0.5;
    auto local_h = [&](int x, int z) { return t.height(x + t.origin.X, z + t.origin.Z) - t.origin.Y; };
    for (int x = cx * 8; x < cx * 8 + 8; ++x)
        for (int z = cz * 8; z < cz * 8 + 8; ++z) {
            double h[4] = {local_h(x, z), local_h(x, z + 1), local_h(x + 1, z), local_h(x + 1, z + 1)};
            double lo = *std::min_element(h, h + 4), hi = *std::max_element(h, h + 4);
            if (hi < y0 || lo > y1)
                continue;
            int b = int(verts.size());
            verts.push_back(v(x, h[0], z));
            verts.push_back(v(x, h[1], z + 1));
            verts.push_back(v(x + 1, h[2], z));
            verts.push_back(v(x + 1, h[3], z + 1));
            // (a, +z, +x) faces up
            for (int i : {b, b + 1, b + 2, b + 2, b + 1, b + 3})
                idx.push_back(i);
        }
    if (idx.empty())
        return nullptr;
    std::vector<uint8_t> mat(idx.size() / 3, 0);
    void *m = HkBvCompressedMeshShape_CreateUnsafe(verts.data(), int(verts.size()), idx.data(), int(idx.size()), mat.data(), int(mat.size()),
                                                   0 /* None */, 0.05f /* MyPerGameSettings.PhysicsConvexRadius */);
    HkShape_SetUserData(m, 0);
    return m;
}

static void request_handler(void *shape, int32_t batch)
{
    Terrain *t;
    {
        std::lock_guard<std::mutex> g(g_terrain_mutex);
        t = g_terrains[shape];
    }
    int n = HkShapeBatch_GetCount(batch);
    std::vector<Vector3I> cells(n);
    for (int i = 0; i < n; ++i) {
        HkShapeBatch_GetInfo(batch, i, &cells[i]);
        HkShapeBatch_SetResult(batch, i, cell_mesh(*t, cells[i].X, cells[i].Y, cells[i].Z));
    }
    std::lock_guard<std::mutex> g(g_terrain_mutex);
    t->requests++;
    t->requested_cells += n;
    t->threads[std::this_thread::get_id()]++;
    if (g_log_requests) {
        std::printf("  request: %d cells:", n);
        for (auto &c : cells)
            std::printf(" (%d,%d,%d)", c.X, c.Y, c.Z);
        std::printf("\n");
    }
}

static void *voxel_shape(Terrain *t)
{
    void *shape = HkUniformGridShape_Create({CELLS_X, CELLS_Y, CELLS_Z, CELL, 0.5f, 1.f});
    {
        std::lock_guard<std::mutex> g(g_terrain_mutex);
        g_terrains[shape] = t;
    }
    HkUniformGridShape_SetShapeRequestHandler(shape, reinterpret_cast<void *>(&request_handler));
    return shape;
}

// ---- scenes

struct Scene {
    void *world = nullptr;
    std::vector<void *> tracked; // bodies whose height goes to the trace
    std::function<void(double)> drive;
    std::function<std::string()> check;
    Terrain terrain;
    void *voxel = nullptr, *voxel_shape_ptr = nullptr;
    std::map<void *, Vector3> center;
    float grid_friction = 0.5f;

    void add_voxels(Vector3 origin, std::function<double(double, double)> h, float friction = 0.5f)
    {
        terrain.origin = origin;
        terrain.height = std::move(h);
        voxel_shape_ptr = voxel_shape(&terrain);
        void *ci = HkRigidBodyCinfo_Create();
        HkRigidBodyCinfo_SetShape(ci, voxel_shape_ptr);
        HkRigidBodyCinfo_SetMotionType(ci, 5);  // Fixed
        HkRigidBodyCinfo_SetQualityType(ci, 0); // Fixed
        HkRigidBodyCinfo_SetPosition(ci, origin);
        HkRigidBodyCinfo_SetFriction(ci, friction);
        voxel = HkRigidBody_CreateWithCustomVelocity(ci);
        HkRigidBodyCinfo_Release(ci);
        HkRigidBody_SetLayer(voxel, VOXEL_LAYER);
        HkWorld_AddEntity(world, voxel);
    }

    // A grid of boxes of edge `edge` (HkGridShape of translated boxes with the 0.05 m convex
    // radius, as MyCubeBlockCollector builds them); `pos` is its center.
    void *grid(Vector3 pos, int nx, int ny, int nz, double edge, double mass, bool fixed = false, int delay = -1)
    {
        void *shape = HkGridShape_Create(float(edge), 1);
        const float r = 0.05f;
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < ny; ++j)
                for (int k = 0; k < nz; ++k) {
                    void *box = HkBoxShape_CreateWithConvexRadius(v(edge / 2 - r, edge / 2 - r, edge / 2 - r), r - 0.001f);
                    void *child = HkConvexTranslateShape_CreateWithChild(box, v(i * edge, j * edge, k * edge), 0);
                    Vector3S cell{int16_t(i), int16_t(j), int16_t(k)};
                    HkGridShape_AddShapes(shape, &child, 1, cell, cell);
                }
        Vector3 off = v((nx - 1) * edge / 2, (ny - 1) * edge / 2, (nz - 1) * edge / 2);
        void *ci = HkRigidBodyCinfo_Create();
        HkRigidBodyCinfo_SetShape(ci, shape);
        HkRigidBodyCinfo_SetPosition(ci, v(pos.X - off.X, pos.Y - off.Y, pos.Z - off.Z));
        HkRigidBodyCinfo_SetLinearDamping(ci, 0);
        HkRigidBodyCinfo_SetAngularDamping(ci, 0.1f);
        HkRigidBodyCinfo_SetFriction(ci, grid_friction);
        HkRigidBodyCinfo_SetMaxLinearVelocity(ci, 1000);
        HkRigidBodyCinfo_SetMaxAngularVelocity(ci, 100);
        if (fixed) {
            HkRigidBodyCinfo_SetMotionType(ci, 5);  // Fixed
            HkRigidBodyCinfo_SetQualityType(ci, 0); // Fixed
        } else {
            HkMassProperties mp{};
            HkInertiaTensorComputer_ComputeBoxVolumeMassProperties(v(nx * edge / 2, ny * edge / 2, nz * edge / 2), float(mass), &mp);
            mp.CenterOfMass = off;
            HkRigidBodyCinfo_SetMassProperties(ci, mp);
            HkRigidBodyCinfo_SetMotionType(ci, 1);  // Dynamic
            HkRigidBodyCinfo_SetQualityType(ci, 4); // Moving
        }
        if (delay >= 0) // MyGridPhysics: ContactPointDelay = 0
            HkRigidBodyCinfo_SetContactPointCallbackDelay(ci, uint16_t(delay));
        void *body = HkRigidBody_CreateWithCustomVelocity(ci);
        HkRigidBodyCinfo_Release(ci);
        HkRigidBody_SetLayer(body, fixed ? 13 : GRID_LAYER);
        if (!fixed)
            HkRigidBody_SetEnableDeactivation(body, false);
        HkWorld_AddEntity(world, body);
        center[body] = off;
        if (!fixed)
            tracked.push_back(body);
        return body;
    }
};

static double flat(double, double) { return 0.0; }

static void step(Scene &s, void *queue, void *pool, double dt)
{
    // MyPhysics.StepWorldsParallel
    HkJobQueue_SetWaitPolicy(queue, 1);
    HkJobThreadPool_ExecuteJobQueue(pool, queue);
    HkWorld_ExecutePendingCriticalOperations(s.world);
    HkWorld_UnmarkForWrite(s.world);
    HkWorld_InitMtStep(s.world, queue, float(dt));
    HkJobQueue_SetWaitPolicy(queue, 0);
    HkJobQueue_ProcessAllJobs(queue);
    HkJobThreadPool_WaitForCompletion(pool);
    HkWorld_FinishMtStep(s.world, queue, pool);
    HkWorld_MarkForWrite(s.world);
}

static std::string cells_str(const std::vector<Vector3I> &c, int n)
{
    std::string r = std::to_string(n) + ":";
    for (int i = 0; i < n && i < int(c.size()); ++i)
        r += " (" + std::to_string(c[i].X) + "," + std::to_string(c[i].Y) + "," + std::to_string(c[i].Z) + ")";
    return r;
}

// Prints what the uniform grid's bookkeeping functions return, step by step.
static void ugrid_api(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(G);
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    s.add_voxels(v(-64, -32, -64), flat);
    void *u = s.voxel_shape_ptr;
    std::vector<Vector3I> buf(64);
    auto missing = [&](Vector3 a, Vector3 b, int size = 64) {
        return cells_str(buf, HkUniformGridShape_GetMissingCellsInRange(u, a, b, size, buf.data()));
    };
    std::printf("type %d convex %d shapes %d\n", HkShape_GetShapeType(u), HkShape_IsConvex(u) & 0xff, HkUniformGridShape_GetShapeCount(u));
    std::printf("grid shape type %d\n", HkShape_GetShapeType(HkGridShape_Create(0.5f, 1)));
    std::printf("missing 0..1: %s\n", missing(v(0, 0, 0), v(1, 1, 1)).c_str());
    std::printf("missing 0..1 buffer 3: %s\n", missing(v(0, 0, 0), v(1, 1, 1), 3).c_str());
    std::printf("missing -1..0: %s\n", missing(v(-1, -1, -1), v(0, 0, 0)).c_str());
    std::printf("missing 15..16 (cells 16 8 16): %s\n", missing(v(15, 7, 15), v(16, 8, 16)).c_str());
    void *m = cell_mesh(s.terrain, 8, 4, 8);
    std::printf("mesh type %d convex %d\n", HkShape_GetShapeType(m), HkShape_IsConvex(m) & 0xff);
    HkUniformGridShape_SetChild(u, 0, 0, 0, m, 0 /* None */);
    HkUniformGridShape_SetChild(u, 1, 0, 0, nullptr, 1 /* TakeOwnership */);
    std::printf("after SetChild(0,0,0 mesh) SetChild(1,0,0 empty): shapes %d missing 0..1: %s child000 %d child100 %d\n",
                HkUniformGridShape_GetShapeCount(u), missing(v(0, 0, 0), v(1, 1, 1)).c_str(),
                HkUniformGridShape_GetChild(u, 0, 0, 0) == m, HkUniformGridShape_GetChild(u, 1, 0, 0) != nullptr);
    std::printf("hit cells (-4,4,4)->(20,4,4): %s\n",
                cells_str(buf, HkUniformGridShape_GetHitCellsInRange(u, v(-4, 4, 4), v(20, 4, 4), 64, buf.data())).c_str());
    std::printf("hit cells (4,4,4)->(4,4,4): %s\n",
                cells_str(buf, HkUniformGridShape_GetHitCellsInRange(u, v(4, 4, 4), v(4, 4, 4), 64, buf.data())).c_str());
    std::printf("hit cells (1,1,1)->(30,30,1): %s\n",
                cells_str(buf, HkUniformGridShape_GetHitCellsInRange(u, v(1, 1, 1), v(30, 30, 1), 64, buf.data())).c_str());
    std::printf("invalidate 0..1: %s\n", cells_str(buf, HkUniformGridShape_InvalidateRange(u, v(0, 0, 0), v(1, 0, 0), 64, buf.data())).c_str());
    std::printf("after invalidate: shapes %d missing 0..1: %s child000 %d\n", HkUniformGridShape_GetShapeCount(u),
                missing(v(0, 0, 0), v(1, 1, 1)).c_str(), HkUniformGridShape_GetChild(u, 0, 0, 0) != nullptr);
    void *m2 = cell_mesh(s.terrain, 8, 4, 8);
    HkUniformGridShape_SetChild(u, 0, 0, 0, m2, 0);
    std::printf("SetChild again: shapes %d invalidate 0..2 (none set at 1,2): %s\n", HkUniformGridShape_GetShapeCount(u),
                cells_str(buf, HkUniformGridShape_InvalidateRange(u, v(0, 0, 0), v(2, 0, 0), 64, buf.data())).c_str());
    HkUniformGridShape_SetChild(u, 0, 0, 0, cell_mesh(s.terrain, 8, 4, 8), 0);
    Vector3I a{0, 0, 0}, b{0, 0, 0};
    HkUniformGridShape_InvalidateRangeImmediate(u, a, b);
    std::printf("after InvalidateRangeImmediate 0: shapes %d missing 0..0: %s\n", HkUniformGridShape_GetShapeCount(u),
                missing(v(0, 0, 0), v(0, 0, 0)).c_str());
    HkUniformGridShape_SetChild(u, 0, 0, 0, cell_mesh(s.terrain, 8, 4, 8), 0);
    HkUniformGridShape_RemoveChild(u, 0, 0, 0);
    std::printf("after RemoveChild 0: shapes %d missing 0..0: %s\n", HkUniformGridShape_GetShapeCount(u), missing(v(0, 0, 0), v(0, 0, 0)).c_str());

    // A grid falling onto cell (8,4,8): ground at local y 32, i.e. world 0
    std::printf("hits before: %d\n", HkUniformGridShape_GetHitsAndClear(u));
    g_log_requests = true;
    void *box = s.grid(v(4, 3, 4), 2, 2, 2, S, 200);
    for (int i = 0; i < 120; ++i) {
        step(s, queue, pool, 1.0 / 60);
        if (i == 0 || i == 30 || i == 60 || i == 119) {
            Vector3 p = HkRigidBody_GetCenterOfMassWorld(box);
            std::printf("step %d: box y %.3f shapes %d hits %d\n", i, p.Y, HkUniformGridShape_GetShapeCount(u), HkUniformGridShape_GetHitsAndClear(u));
        }
    }
    std::printf("requests %d cells %d threads %zu\n", s.terrain.requests, s.terrain.requested_cells, s.terrain.threads.size());
    std::printf("missing 7..9,3..5,7..9: %s\n", missing(v(7, 3, 7), v(9, 5, 9)).c_str());
    std::printf("invalidate under the box (8,4,8): %s\n", cells_str(buf, HkUniformGridShape_InvalidateRange(u, v(8, 4, 8), v(8, 4, 8), 64, buf.data())).c_str());
    for (int i = 0; i < 30; ++i)
        step(s, queue, pool, 1.0 / 60);
    std::printf("30 steps later: box y %.3f shapes %d requests %d\n", HkRigidBody_GetCenterOfMassWorld(box).Y, HkUniformGridShape_GetShapeCount(u),
                s.terrain.requests);
    HkUniformGridShape_DiscardLargeData(u);
    std::printf("after DiscardLargeData: shapes %d missing 8..8,4..4,8..8: %s\n", HkUniformGridShape_GetShapeCount(u),
                missing(v(8, 4, 8), v(8, 4, 8)).c_str());
    for (int i = 0; i < 30; ++i)
        step(s, queue, pool, 1.0 / 60);
    std::printf("30 steps later: box y %.3f shapes %d requests %d\n", HkRigidBody_GetCenterOfMassWorld(box).Y, HkUniformGridShape_GetShapeCount(u),
                s.terrain.requests);
    void *mesh = HkUniformGridShape_GetChild(u, 8, 4, 8);
    Vector3 lo{}, hi{};
    if (mesh) {
        HkShape_GetLocalAABB(mesh, 0, &lo, &hi);
        std::printf("cell 8,4,8 mesh aabb (%.2f %.2f %.2f) (%.2f %.2f %.2f) refs %d\n", lo.X, lo.Y, lo.Z, hi.X, hi.Y, hi.Z,
                    HkShape_GetReferenceCount(mesh));
    }
    g_log_requests = false;
}

// ---- contact events (scene contact_api)

static int g_step = 0, g_events = 0, g_logged = 0, g_sounds = 0, g_added = 0, g_removed = 0, g_logic = 0, g_parts = 0;
static int g_off_sep, g_off_type, g_off_props, g_off_cp, g_off_firing, g_off_first, g_off_last, g_off_user, g_off_bodies;
static std::map<void *, const char *> g_names;
static std::map<int, int> g_events_per_step, g_new_per_step;
static std::map<int, std::map<int, int>> g_types_per_step;

static const char *bname(void *b) { return g_names.count(b) ? g_names[b] : "?"; }

static void print_event(const char *what, void *listener, void *ev)
{
    void **bodies = (void **)((char *)ev + g_off_bodies);
    void *props = *(void **)((char *)ev + g_off_props);
    float *cp = *(float **)((char *)ev + g_off_cp);
    float *sep = *(float **)((char *)ev + g_off_sep);
    std::printf("  %s step %d listener %p source %d A %s B %s type %d sep %.3f (ptr %s) id %u keysA %x %x keysB %x %x "
                "pos (%.3f %.3f %.3f) n (%.3f %.3f %.3f) d %.3f friction %.3f restitution %.3f maxImp %.1f maxImpStep %.1f impulse %.2f "
                "new %d disabled %d used %d potential %d firing %d first %d last %d user %x\n",
                what, g_step, listener, HkCollisionEvent_GetSource(ev), bname(bodies[0]), bname(bodies[1]), *(int *)((char *)ev + g_off_type),
                HkContactPointEvent_GetSeparatingVelocity(ev), sep ? "set" : "null", HkContactPointEvent_GetContactPointId(ev),
                HkContactPointEvent_GetShapeKeyWithShapeID(ev, 0, 0), HkContactPointEvent_GetShapeKeyWithShapeID(ev, 0, 1),
                HkContactPointEvent_GetShapeKeyWithShapeID(ev, 1, 0), HkContactPointEvent_GetShapeKeyWithShapeID(ev, 1, 1), cp[0], cp[1], cp[2], cp[4],
                cp[5], cp[6], cp[7], HkContactPointProperties_GetFriction(props), HkContactPointProperties_GetRestitution(props),
                HkContactPointProperties_GetMaxImpulse(props), HkContactPointProperties_GetMaxImpulsePerStep(props),
                HkContactPointProperties_GetImpulseApplied(props), HkContactPointProperties_GetIsNew(props) & 1,
                HkContactPointProperties_GetIsDisabled(props) & 1, HkContactPointProperties_WasUsed(props) & 1,
                HkContactPointProperties_IsPotential(props) & 1, *((char *)ev + g_off_firing) & 1, *((char *)ev + g_off_first) & 1,
                *((char *)ev + g_off_last) & 1, *(uint32_t *)((char *)props + g_off_user));
}

static void cb_point(void *listener, void *ev)
{
    g_events++;
    g_events_per_step[g_step]++;
    g_types_per_step[g_step][*(int *)((char *)ev + g_off_type)]++;
    void *props = *(void **)((char *)ev + g_off_props);
    if (HkContactPointProperties_GetIsNew(props) & 1)
        g_new_per_step[g_step]++;
    if (g_logged++ < 16)
        print_event("point", listener, ev);
    // mark the point as seen, as MyGridContactInfo does with its flags
    *(uint32_t *)((char *)props + g_off_user) |= 0x100;
}

static void cb_sound(void *listener, void *ev)
{
    if (g_sounds++ < 4)
        print_event("sound", listener, ev);
}

static void print_collision(const char *what, void *listener, void *ev)
{
    void **bodies = (void **)((char *)ev + g_off_bodies);
    std::printf("  %s step %d listener %p source %d A %s B %s points %d\n", what, g_step, listener, HkCollisionEvent_GetSource(ev), bname(bodies[0]),
                bname(bodies[1]), HkCollisionEvent_GetContactPointCount(ev));
}

static void cb_added(void *listener, void *ev)
{
    if (g_added++ < 6)
        print_collision("added", listener, ev);
}

static void cb_removed(void *listener, void *ev)
{
    if (g_removed++ < 6)
        print_collision("removed", listener, ev);
}

static int32_t cb_logic(void *body, void *other, uint32_t key, float *max_impulse)
{
    if (g_logic++ < 6)
        std::printf("  break logic step %d body %s other %s key %x maxImpulse %.1f\n", g_step, bname(body), bname(other), key, *max_impulse);
    return 3; // UseLimit, what MyGridPhysics returns for grids
}

struct BreakOffPoint {
    void *body, *cp, *props;
    float impulse, direction;
    uint32_t key;
    bool contact;
};

static bool cb_parts(void *body, void *points)
{
    int n = HkBreakOffPoints_Count(points);
    if (g_parts++ < 6) {
        std::printf("  break parts step %d body %s points %d\n", g_step, bname(body), n);
        for (int i = 0; i < n && i < 4; ++i) {
            BreakOffPoint p{};
            HkBreakOffPoints_Get(points, i, &p);
            float *cp = (float *)p.cp;
            std::printf("    point %d other %s impulse %.1f direction %.1f key %x contact %d pos (%.3f %.3f %.3f) n (%.3f %.3f %.3f)\n", i,
                        bname(p.body), p.impulse, p.direction, p.key, p.contact & 1, cp[0], cp[1], cp[2], cp[4], cp[5], cp[6]);
        }
    }
    return false;
}

static void contact_api(void *queue, void *pool)
{
    int32_t off[7];
    HkContactPointEvent_GetFieldOffsets(&off[0], &off[1], &off[2], &off[3], &off[4], &off[5], &off[6]);
    g_off_sep = off[0], g_off_type = off[1], g_off_props = off[2], g_off_cp = off[3], g_off_firing = off[4], g_off_first = off[5], g_off_last = off[6];
    HkContactPointProperties_GetFieldOffsets(&g_off_user);
    HkCollisionEvent_GetOffsets(&g_off_bodies);
    Scene s;
    WorldCInfo ci = game_world_cinfo(G);
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    void *util = HkBreakOffPartsUtil_Create((void *)&cb_logic, (void *)&cb_parts);
    HkWorld_AddWorldExtension(s.world, util);
    void *listener = HkContactListener_Create((void *)&cb_point, (void *)&cb_added, (void *)&cb_removed, 0);
    void *sound = HkContactSoundListener_Create((void *)&cb_sound);
    void *floor = s.grid(v(0, -1.25, 0), 4, 1, 4, L, 0, true);
    g_names[floor] = "floor";
    void *box = s.grid(v(0, 0.75, 0), 2, 2, 2, S, 200, false, 0);
    g_names[box] = "box";
    for (void *b : {floor, box}) {
        HkEntity_SetContactListener(b, listener, true);
        HkEntity_SetContactListener(b, sound, true);
        HkRigidBody_SetNumShapeKeysInContactPointProperties(b, 4);
    }
    HkBreakOffPartsUtil_MarkEntityBreakable(util, box, 1000.f);
    std::printf("offsets sep %d type %d props %d cp %d firing %d first %d last %d user %d bodies %d\n", off[0], off[1], off[2], off[3], off[4],
                off[5], off[6], g_off_user, g_off_bodies);
    for (g_step = 0; g_step < 90; ++g_step) {
        if (g_step == 60) // a hard hit: 60 m/s down
            HkRigidBody_SetLinearVelocity(box, v(0, -60, 0));
        step(s, queue, pool, 1.0 / 60);
    }
    std::printf("events %d sounds %d added %d removed %d logic %d parts %d\n", g_events, g_sounds, g_added, g_removed, g_logic, g_parts);
    std::printf("events per step:");
    for (auto &e : g_events_per_step)
        std::printf(" %d:%d/%d", e.first, e.second, g_new_per_step[e.first]);
    std::printf("\n");
    for (int st : {10, 11, 12, 13, 30, 60, 61, 62})
        for (auto &t : g_types_per_step[st])
            std::printf("step %d type %d: %d\n", st, t.first, t.second);
    Vector3S m{};
    HkGridShape_GetShapeMin(HkRigidBody_GetShape(box), 0, &m);
    std::printf("box y %.3f, grid key 0 min (%d %d %d)\n", HkRigidBody_GetCenterOfMassWorld(box).Y, m.X, m.Y, m.Z);
    // the box flies off: removed events
    HkRigidBody_SetLinearVelocity(box, v(0, 20, 0));
    for (int i = 0; i < 30; ++i, ++g_step)
        step(s, queue, pool, 1.0 / 60);
    std::printf("after lift-off: added %d removed %d\n", g_added, g_removed);
}

// ---- character (scene character)

// MyCharacterProxy.CreateCharacterShape for the astronaut (CharacterCollisionWidth 1,
// height 1.8, head 0.4 at 0.25): a capsule and a sphere for the head in a list
static void *character_shape()
{
    const float height = 0.8f, width = 1.0f, head_height = 0.8f + 0.25f, head = 0.4f, up_offset = -1.5f * 0.05f;
    void *capsule = HkCapsuleShape_Create(v(0, height / 2, 0), v(0, -(height - up_offset) / 2, 0), width / 2);
    void *sphere = HkSphereShape_Create(head);
    void *children[2] = {capsule, HkConvexTranslateShape_CreateWithChild(sphere, v(0, head_height / 2, 0), 1)};
    return HkListShape_Create(children, 2, 1);
}

struct CharInput {
    float pos_x = 0, pos_y = 0, speed = 0;
    bool jump = false;
};

static void character(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(v(0, 0, 0)); // SE worlds have no gravity of their own
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    s.grid(v(0, -1.25, 0), 8, 1, 8, L, 0, true); // floor: 20 x 20 m, top at y = 0
    void *shape = character_shape();
    void *ci2 = HkCharacterRigidBodyCinfo_Create();
    HkCharacterRigidBodyCinfo_SetShape(ci2, shape);
    HkCharacterRigidBodyCinfo_SetPosition(ci2, v(0, 1.0, 0));
    HkCharacterRigidBodyCinfo_SetFriction(ci2, 0);
    HkCharacterRigidBodyCinfo_SetMaxSlope(ci2, float(70 * M_PI / 180));
    HkCharacterRigidBodyCinfo_SetUp(ci2, v(0, 1, 0));
    HkCharacterRigidBodyCinfo_SetMass(ci2, 100);
    HkCharacterRigidBodyCinfo_SetCollisionFilterInfo(ci2, 18);
    HkCharacterRigidBodyCinfo_SetMaxLinearVelocity(ci2, 1e6f);
    HkCharacterRigidBodyCinfo_SetMaxForce(ci2, 100000);
    HkCharacterRigidBodyCinfo_SetAllowedPenetrationDepth(ci2, 0.1f);
    const float max_speed = 110, jump_height = 0.8f;
    void *ch = HkCharacterRigidBody_Create(ci2, max_speed);
    HkCharacterRigidBody_SetWalkingState(ch, shape, jump_height, 1, max_speed);
    void *body = HkCharacterRigidBody_GetCharacterRigidbody(ch);
    Matrix inertia = HkRigidBody_GetInertiaTensor(body);
    inertia.M[0] = inertia.M[5] = inertia.M[10] = 1000;
    HkRigidBody_SetInertiaTensor(body, inertia);
    HkWorld_AddEntity(s.world, body);
    const Vector3 gravity = v(0, -9.81, 0), up = v(0, 1, 0), fwd = v(0, 0, -1), zero = v(0, 0, 0);
    std::printf("step\tt\tinput\tstate\tsupported\tx\ty\tz\tvx\tvy\tvz\tnormal_y\n");
    const double dt = 1.0 / 60;
    for (int i = 0; i < 9 * 60; ++i) {
        double t = i * dt;
        CharInput in;
        const char *what = "stand";
        if (t >= 1 && t < 3) // walk forward (MyCharacter: PosY = moveIndicator.Z = -1)
            in.pos_y = -1, in.speed = 3, what = "walk";
        else if (t >= 3 && t < 3 + dt) // jump while walking
            in.pos_y = -1, in.speed = 3, in.jump = true, what = "jump";
        else if (t >= 3 && t < 4)
            in.pos_y = -1, in.speed = 3, what = "walk";
        else if (t >= 5 && t < 6) // strafe (PosX = -moveIndicator.X)
            in.pos_x = -1, in.speed = 3, what = "strafe";
        else if (t >= 6.5) // sprint forward off the floor edge
            in.pos_y = -1, in.speed = 8, what = "run";
        // MyCharacter: no support distance for the 0.55 s of a jump, then 0.1 m again
        if (t >= 3 && t < 3.55)
            HkCharacterRigidBody_SetSupportDistance(ch, 0);
        else if (t >= 3.55 && t < 3.55 + dt)
            HkCharacterRigidBody_SetSupportDistance(ch, 0.1f);
        // CHAR_IMPULSE=<n>: an upward ApplyLinearImpulse of n at step 3 (the jetpack's way)
        if (i == 3 && std::getenv("CHAR_IMPULSE"))
            HkCharacterRigidBody_ApplyLinearImpulse(ch, v(0, std::atof(std::getenv("CHAR_IMPULSE")), 0));
        Vector3 ang{};
        HkCharacterRigidBody_StepSimulation(ch, float(dt), in.jump, in.jump, false, in.pos_x, in.pos_y, in.speed, 0, up, fwd, zero, zero, gravity,
                                            jump_height, &ang);
        bool supported = HkCharacterRigidBody_IsSupported(ch);
        HkCharacterRigidBody_UpdateVelocity(ch, float(dt), supported, ang, Quaternion{0, 0, 0, 1});
        step(s, queue, pool, dt);
        Vector3 p = HkCharacterRigidBody_GetPosition(ch), vel = HkCharacterRigidBody_GetLinearVelocity(ch);
        Vector3 n = HkCharacterRigidBody_GetSupportNormal(ch);
        if (std::getenv("CHAR_ALL") || i % 3 == 0 || in.jump)
            std::printf("%d\t%.3f\t%s\t%d\t%d\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.2f\n", i, t, what, HkCharacterRigidBody_GetState(ch), supported, p.X,
                        p.Y, p.Z, vel.X, vel.Y, vel.Z, n.Y);
    }
}

// ---- wheels (scene wheels)

// A body of one cylinder along X (a wheel), radius r, width w, mass m, at pos; a sphere
// of radius r with the cylinder's mass properties when `sphere` (the game's wheels)
static void *wheel_body(Scene &s, Vector3 pos, double r, double w, double m, float friction, bool sphere = false)
{
    Vector3 a = v(-w / 2, 0, 0), b = v(w / 2, 0, 0);
    void *shape = sphere ? HkSphereShape_Create(float(r)) : HkCylinderShape_Create(a, b, float(r));
    const char *e = std::getenv("WHEEL_GRIDSHAPE");
    if (sphere && e && std::atoi(e)) { // the game's wheel: the sphere in its grid's HkGridShape
        void *child = HkConvexTranslateShape_CreateWithChild(shape, v(0, 0, 0), 0);
        shape = HkGridShape_Create(2.5f, 1);
        Vector3S cell{0, 0, 0};
        HkGridShape_AddShapes(shape, &child, 1, cell, cell);
    }
    HkMassProperties mp{};
    HkInertiaTensorComputer_ComputeCylinderVolumeMassProperties(a, b, float(r), float(m), &mp);
    void *ci = HkRigidBodyCinfo_Create();
    HkRigidBodyCinfo_SetShape(ci, shape);
    HkRigidBodyCinfo_SetPosition(ci, pos);
    HkRigidBodyCinfo_SetMassProperties(ci, mp);
    HkRigidBodyCinfo_SetMotionType(ci, 1);  // Dynamic
    HkRigidBodyCinfo_SetQualityType(ci, 4); // Moving
    HkRigidBodyCinfo_SetFriction(ci, friction);
    HkRigidBodyCinfo_SetRestitution(ci, 0.5f); // MyMotorSuspension sets 0.5
    HkRigidBodyCinfo_SetLinearDamping(ci, 0);
    HkRigidBodyCinfo_SetAngularDamping(ci, 0.1f);
    HkRigidBodyCinfo_SetMaxLinearVelocity(ci, 1000);
    HkRigidBodyCinfo_SetMaxAngularVelocity(ci, 1e6f); // float.MaxValue in the game
    void *body = HkRigidBody_CreateWithCustomVelocity(ci);
    HkRigidBodyCinfo_Release(ci);
    HkRigidBody_SetLayer(body, GRID_LAYER);
    HkWorld_AddEntity(s.world, body);
    return body;
}

// A 3x1x4 large grid chassis on four 1.25 m wheels on custom wheel constraints (the way
// MyMotorSuspension.FillConstraintData sets them up), on a static large grid floor:
// settle, drive (angular impulses on the wheels like MyMotorSuspension.Accelerate), coast
// on the axle friction, brake (the wheels' angular damping, and the parking brake's angle
// limits once slow), then drive with the front wheels steered. It lands from 3 m/s
// first. WHEEL_STRENGTH (0.5) and WHEEL_DAMPING (0.7) set the suspension,
// WHEEL_AXLE_FRICTION (2000) the axle friction torque, WHEEL_STEER (0.3 rad) and
// WHEEL_STEER_AT (11 s) the steering. WHEEL_SLOPE (degrees) tilts gravity along the
// vehicle, and WHEEL_PARK=1 keeps it parked (settling, axle friction on) for the 15 s: a
// parked vehicle on a slope should stop and stay put. WHEEL_CHASSIS_MASS (6000 kg) and
// WHEEL_MASS (500 kg) set the masses, WHEEL_PIVOT_IN (0 m) moves the pivots inward along
// the axle (the game's large wheels have theirs 1.9 m in from the wheel's center), and
// WHEEL_SPHERE (m) makes the wheels spheres of that radius, as the game's large wheels
// (1.1 m) are. For #1153: WHEEL_SEGMENTS sets Havok's cylinder side segments (the game sets
// 32), WHEEL_BODY_FRICTION the wheels' friction (0.8), WHEEL_VOXEL=1 puts the vehicle on flat
// voxel ground, WHEEL_NO_SLEEP=1 keeps it from deactivating, WHEEL_GRIDSHAPE=1 puts a sphere
// wheel in an HkGridShape as the game's is, and WHEEL_SPIN_AXES=1 prints each wheel's spin
// against the chassis in chassis axes every second.
static void wheels(void *queue, void *pool)
{
    Scene s;
    const char *e;
    const double slope = (e = std::getenv("WHEEL_SLOPE")) ? std::atof(e) * M_PI / 180 : 0;
    const bool park = (e = std::getenv("WHEEL_PARK")) && std::atoi(e);
    WorldCInfo ci = game_world_cinfo(v(0, -9.81 * std::cos(slope), -9.81 * std::sin(slope)));
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    // WHEEL_VOXEL=1: flat voxel ground (128 x 128 m, top at y = 0) instead of the grid floor
    if ((e = std::getenv("WHEEL_VOXEL")) && std::atoi(e))
        s.add_voxels(v(-64, -32, -64), flat);
    else
        s.grid(v(0, -1.25, 20), 8, 1, 40, L, 0, true); // 20 x 100 m, top at y = 0
    const double sphere = (e = std::getenv("WHEEL_SPHERE")) ? std::atof(e) : 0;
    const float wheel_friction = (e = std::getenv("WHEEL_BODY_FRICTION")) ? float(std::atof(e)) : 0.8f;
    const double R = sphere > 0 ? sphere : 1.25, W = 1.0, wheel_x = 3 * L / 2 + 1.2, wheel_z = 3.75, z0 = -20;
    Vector3 c0 = v(0, 2.25, z0);
    const double chassis_mass = (e = std::getenv("WHEEL_CHASSIS_MASS")) ? std::atof(e) : 6000;
    const double wheel_mass = (e = std::getenv("WHEEL_MASS")) ? std::atof(e) : 500;
    const double pivot_in = (e = std::getenv("WHEEL_PIVOT_IN")) ? std::atof(e) : 0;
    if ((e = std::getenv("WHEEL_SEGMENTS")))
        HkCylinderShape_SetNumberOfVirtualSideSegments(std::atoi(e));
    void *chassis = s.grid(c0, 3, 1, 4, L, chassis_mass);
    Vector3 origin = HkRigidBody_GetPosition(chassis); // body space origin
    float strength = (e = std::getenv("WHEEL_STRENGTH")) ? float(std::atof(e)) : 0.5f;
    float damping = (e = std::getenv("WHEEL_DAMPING")) ? float(std::atof(e)) : 0.7f;
    struct Wheel {
        void *body, *data, *c;
        bool front, friction = true;
        float damping = 0, steer = 0;
    };
    std::vector<Wheel> ws;
    for (int side : {-1, 1})
        for (int end : {-1, 1}) {
            Vector3 p = v(side * wheel_x, R, z0 + end * wheel_z);
            void *wb = wheel_body(s, p, R, W, wheel_mass, wheel_friction, sphere > 0);
            void *d = HkCustomWheelConstraintData_Create();
            // pivot A: the wheel center in wheel space; pivot B: where the suspension holds it
            Vector3 pb = v(p.X - side * pivot_in - origin.X, p.Y - origin.Y, p.Z - origin.Z);
            HkCustomWheelConstraintData_SetInBodySpaceInternal(d, v(-side * pivot_in, 0, 0), pb, v(1, 0, 0), v(1, 0, 0), v(0, -1, 0), v(0, -1, 0));
            HkCustomWheelConstraintData_SetSteeringAngle(d, 0);
            HkCustomWheelConstraintData_SetSuspensionDamping(d, damping);
            HkCustomWheelConstraintData_SetSuspensionStrength(d, strength);
            HkCustomWheelConstraintData_SetSuspensionMinLimit(d, -1.5f);
            HkCustomWheelConstraintData_SetSuspensionMaxLimit(d, 1.3f);
            HkCustomWheelConstraintData_SetFrictionEnabled(d, true);
            float axle_friction = (e = std::getenv("WHEEL_AXLE_FRICTION")) ? float(std::atof(e)) : 2000.f;
            HkCustomWheelConstraintData_SetMaxFrictionTorque(d, axle_friction);
            void *c = HkConstraint_Create(wb, chassis, d, 0);
            HkConstraint_SetWantRuntime(c, true);
            HkWorld_AddConstraint(s.world, c);
            HkConstraint_SetEnabled(c, true);
            // MyMotorSuspension: OnAddedToWorldCallback sets the angle it had before removal,
            // and BreakingConstraintChanged disables the angle limits (on by default, -pi to pi)
            HkCustomWheelConstraintData_SetCurrentAngle(c, 0);
            HkCustomWheelConstraintData_DisableLimits(d);
            ws.push_back({wb, d, c, end == 1});
        }
    const double dt = 1.0 / 60, limit = 10; // m/s at the rim
    const double steer_at = (e = std::getenv("WHEEL_STEER_AT")) ? std::atof(e) : 11;
    const float steer_angle = (e = std::getenv("WHEEL_STEER")) ? float(std::atof(e)) : 0.3f;
    double brake_z = 0, drive_end_v = 0;
    HkRigidBody_SetLinearVelocity(chassis, v(0, -3, 0));
    for (auto &w : ws)
        HkRigidBody_SetLinearVelocity(w.body, v(0, -3, 0));
    if ((e = std::getenv("WHEEL_NO_SLEEP")) && std::atoi(e)) {
        HkRigidBody_SetEnableDeactivation(chassis, false);
        for (auto &w : ws)
            HkRigidBody_SetEnableDeactivation(w.body, false);
    }
    double min_y = 1e9, y0 = HkRigidBody_GetCenterOfMassWorld(chassis).Y, w0y = HkRigidBody_GetPosition(ws[0].body).Y;
    bool locked = false;
    std::printf("t\tphase\tchassis_y\tchassis_z\tchassis_vz\tchassis_x\tyaw_deg\tsusp_m\twheel_w\tangle\n");
    for (int i = 0; i < 15 * 60; ++i) {
        double t = i * dt;
        const char *phase = park ? "settle" : t < 3 ? "settle" : t < 8 ? "drive" : t < 9 ? "coast" : t < 11 ? "brake" : "steer";
        bool drive = !park && ((t >= 3 && t < 8) || t >= 11);
        // MyMotorSuspension: the parking brake locks the wheel angle below 1 m/s
        bool lock = t >= 9 && t < 11 && len(HkRigidBody_GetLinearVelocity(chassis)) < 1;
        for (auto &w : ws) {
            if (lock && !locked) {
                float a = HkCustomWheelConstraintData_GetCurrentAngle(w.c);
                HkCustomWheelConstraintData_SetAngleLimits(w.data, a, a);
            } else if (!lock && locked)
                HkCustomWheelConstraintData_DisableLimits(w.data);
            // the game sets these when they change
            bool friction = !drive;
            float damping = t >= 9 && t < 11 ? 1000.f : 0.1f, steer = t >= steer_at && w.front ? steer_angle : 0.f;
            if (i == 0 || friction != w.friction)
                HkCustomWheelConstraintData_SetFrictionEnabled(w.data, friction);
            if (i == 0 || damping != w.damping)
                HkRigidBody_SetAngularDamping(w.body, damping);
            if (i == 0 || steer != w.steer)
                HkCustomWheelConstraintData_SetSteeringAngle(w.data, steer);
            w.friction = friction, w.damping = damping, w.steer = steer;
            if (drive && HkRigidBody_GetAngularVelocity(w.body).X * R < limit) {
                Quaternion q = HkRigidBody_GetRotation(w.body);
                // the wheel's own X axis in world space
                Vector3 ax = v(1 - 2 * (q.Y * q.Y + q.Z * q.Z), 2 * (q.X * q.Y + q.W * q.Z), 2 * (q.X * q.Z - q.W * q.Y));
                HkRigidBody_ApplyAngularImpulse(w.body, v(ax.X * 300, ax.Y * 300, ax.Z * 300));
            }
        }
        if (lock != locked)
            std::printf("# %.2f parking brake %s\n", t, lock ? "on" : "off");
        locked = lock;
        step(s, queue, pool, dt);
        Vector3 p = HkRigidBody_GetCenterOfMassWorld(chassis), vel = HkRigidBody_GetLinearVelocity(chassis);
        if (t < 3)
            min_y = std::min(min_y, double(p.Y));
        if (std::fabs(t - 3) < dt / 2)
            std::printf("# landing: lowest %.3f m, rest %.3f m (start %.3f)\n", min_y, p.Y, y0);
        if (std::fabs(t - 9) < dt / 2) {
            brake_z = p.Z;
            drive_end_v = vel.Z;
        }
        if (i % 15 == 14) {
            Quaternion q = HkRigidBody_GetRotation(chassis);
            double yaw = std::atan2(2 * (q.W * q.Y + q.X * q.Z), 1 - 2 * (q.Y * q.Y + q.X * q.X)) * 180 / M_PI;
            Vector3 w0 = HkRigidBody_GetPosition(ws[0].body);
            std::printf("%.2f\t%s\t%.3f\t%.3f\t%.3f\t%.3f\t%.2f\t%.3f\t%.2f\t%.2f\n", t + dt, phase, p.Y, p.Z, vel.Z, p.X, yaw, (w0.Y - w0y) - (p.Y - y0),
                        HkRigidBody_GetAngularVelocity(ws[0].body).X, HkCustomWheelConstraintData_GetCurrentAngle(ws[0].c));
        }
        if (std::fabs(t - 11) < dt / 2)
            std::printf("# speed at brake %.3f m/s, stopped after %.3f m\n", drive_end_v, p.Z - brake_z);
        // WHEEL_SPIN_AXES=1: each wheel's spin against the chassis, in chassis axes, each second
        if ((e = std::getenv("WHEEL_SPIN_AXES")) && std::atoi(e) && i % 60 == 59) {
            Quaternion q = HkRigidBody_GetRotation(chassis);
            Vector3 wc = HkRigidBody_GetAngularVelocity(chassis);
            std::printf("# %.0f s spin axes", t + dt);
            for (auto &w : ws) {
                Vector3 ww = HkRigidBody_GetAngularVelocity(w.body);
                double r[3] = {ww.X - wc.X, ww.Y - wc.Y, ww.Z - wc.Z};
                // rotate by the chassis' inverse rotation
                double qx = -q.X, qy = -q.Y, qz = -q.Z, qw = q.W;
                double tx = 2 * (qy * r[2] - qz * r[1]), ty = 2 * (qz * r[0] - qx * r[2]), tz = 2 * (qx * r[1] - qy * r[0]);
                std::printf(" (%.3f,%.3f,%.3f)", r[0] + qw * tx + (qy * tz - qz * ty), r[1] + qw * ty + (qz * tx - qx * tz),
                            r[2] + qw * tz + (qx * ty - qy * tx));
            }
            std::printf("\n");
        }
    }
}

// A free sphere (BALL_RADIUS 1.1 m, BALL_MASS 5000 kg) dropped onto the static large grid
// floor (BALL_VOXEL=1: flat voxel ground) mid-block, gravity tilted by BALL_SLOPE degrees;
// BALL_NO_SLEEP=1 keeps it from deactivating. Prints its motion like wheels' settle phase.
static void ball(void *queue, void *pool)
{
    Scene s;
    const char *e;
    const double slope = (e = std::getenv("BALL_SLOPE")) ? std::atof(e) * M_PI / 180 : 0;
    const double r = (e = std::getenv("BALL_RADIUS")) ? std::atof(e) : 1.1;
    const double m = (e = std::getenv("BALL_MASS")) ? std::atof(e) : 5000;
    WorldCInfo ci = game_world_cinfo(v(0, -9.81 * std::cos(slope), -9.81 * std::sin(slope)));
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    if ((e = std::getenv("BALL_VOXEL")) && std::atoi(e))
        s.add_voxels(v(-64, -32, -64), flat);
    else
        s.grid(v(0, -1.25, 20), 8, 1, 40, L, 0, true);
    void *b = wheel_body(s, v(0, r + 0.05, -21.25), r, 1.0, m, 0.8f, true); // mid-block
    if ((e = std::getenv("BALL_NO_SLEEP")) && std::atoi(e))
        HkRigidBody_SetEnableDeactivation(b, false);
    std::printf("t\tphase\ty\tz\tvz\n");
    for (int i = 0; i < 15 * 60; ++i) {
        step(s, queue, pool, 1.0 / 60);
        if (i % 15 == 14) {
            Vector3 p = HkRigidBody_GetPosition(b), vel = HkRigidBody_GetLinearVelocity(b);
            std::printf("%.2f\tsettle\t%.3f\t%.3f\t%.3f\n", (i + 1) / 60.0, p.Y, p.Z, vel.Z);
        }
    }
}

// ---- rotor (scene rotor)

// A 1x1x1 large grid rotor top on a limited hinge about Y (MyMotorStator's constraint)
// to a fixed base, its velocity motor at 1 rad/s and 1e6 max torque: free turns, then
// limits of -1 and 2 rad, back at -1 rad/s, limits off and a 3 rad/s spin braked by the
// friction torque (MyMotorStator's braking torque) with the motor off. Prints the angle
// the game reads (GetCurrentAngle) and the top's spin.
static void rotor(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(v(0, 0, 0));
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    void *base = s.grid(v(0, 0, 0), 1, 1, 1, L, 0, true);
    void *top = s.grid(v(0, L, 0), 1, 1, 1, L, 500);
    HkRigidBody_SetEnableDeactivation(top, false);
    void *d = HkLimitedHingeConstraintData_Create();
    std::printf("# limits after Create: %.3g %.3g\n", HkLimitedHingeConstraintData_GetMinAngularLimit(d),
                HkLimitedHingeConstraintData_GetMaxAngularLimit(d));
    // pivots in body space: the top's bottom face center and the base's top face center
    HkLimitedHingeConstraintData_SetInBodySpaceInternal(d, v(0, L / 2, 0), v(0, -L / 2, 0), v(0, 1, 0), v(0, 1, 0), v(1, 0, 0), v(1, 0, 0));
    void *motor = HkVelocityConstraintMotor_Create(1, 1e6f);
    HkLimitedHingeConstraintData_SetMotor(d, motor);
    void *c = HkConstraint_Create(base, top, d, 0);
    HkWorld_AddConstraint(s.world, c);
    HkLimitedHingeConstraintData_SetMotorEnabled(d, c, true);
    HkLimitedHingeConstraintData_DisableLimits(d);
    std::printf("# limits after DisableLimits: %.3g %.3g\n", HkLimitedHingeConstraintData_GetMinAngularLimit(d),
                HkLimitedHingeConstraintData_GetMaxAngularLimit(d));
    const double dt = 1.0 / 60;
    std::printf("t\tphase\tangle\tspin\n");
    for (int i = 0; i < 40 * 60; ++i) {
        double t = i * dt;
        const char *phase = t < 10 ? "free" : t < 20 ? "limits" : t < 26 ? "back" : t < 30 ? "spin" : "brake";
        if (i == 10 * 60) {
            HkLimitedHingeConstraintData_SetMinAngularLimit(d, -1);
            HkLimitedHingeConstraintData_SetMaxAngularLimit(d, 2);
        }
        if (i == 20 * 60)
            HkVelocityConstraintMotor_SetVelocityTarget(motor, -1);
        if (i == 26 * 60) {
            HkLimitedHingeConstraintData_DisableLimits(d);
            HkVelocityConstraintMotor_SetVelocityTarget(motor, 3);
        }
        if (i == 30 * 60) {
            HkLimitedHingeConstraintData_SetMotorEnabled(d, c, false);
            HkLimitedHingeConstraintData_SetMaxFrictionTorque(d, 500);
        }
        step(s, queue, pool, dt);
        if (i % 30 == 29)
            std::printf("%.2f\t%s\t%.3f\t%.3f\n", t + dt, phase, HkLimitedHingeConstraintData_GetCurrentAngle(c),
                        HkRigidBody_GetAngularVelocity(top).Y);
    }
}

// ---- phantom (scene phantom)

static double g_time;

static void phantom_event(const char *what, void *shape, void *body)
{
    std::printf("%.3f\t%s\t%s\t%s\n", g_time, what, bname(body), bname(shape));
}
static void phantom_enter(void *shape, void *body) { phantom_event("enter", shape, body); }
static void phantom_leave(void *shape, void *body) { phantom_event("leave", shape, body); }

// A fixed body on layer 24 whose shape is a 2 m bounding volume sphere around a phantom
// callback shape (MyShipConnector's detector), in system group 7 (sub system 1, not
// colliding with sub system 1). A grid A of two small blocks stacked falls through it from
// 4 m; box B beside it is in system group 7 with sub system 1, so the group filter keeps it
// out. Box C rests on the floor 4 m off and falls asleep; at 6 s the phantom is moved onto
// it, at 7 s back up and down again at 7.5 s, at 8 s C is woken (pushed up at 1 m/s), at
// 8.5 s the phantom is removed from the world. The world has the game's group filter.
static void phantom(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(G);
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    HkGroupFilter_Create(s.world);
    void *floor = s.grid(v(0, -6 - L / 2, 0), 12, 1, 12, L, 0, true);
    void *a = s.grid(v(-0.6, 4, 0), 1, 2, 1, S, 20);
    void *b = s.grid(v(0.6, 4, 0), 1, 1, 1, S, 20);
    void *c = s.grid(v(4, -6 + S / 2 + 0.01, 4), 1, 1, 1, S, 20);
    // the filter of a body in the world needs a refresh, so B goes out and back in
    HkWorld_RemoveEntity(s.world, b);
    HkRigidBody_SetCollisionFilterInfo(b, HkGroupFilter_CalcFilterInfo(GRID_LAYER, 7, 1, 0));
    HkWorld_AddEntity(s.world, b);
    for (void *x : {a, b, c})
        HkRigidBody_SetEnableDeactivation(x, true);
    g_names = {{floor, "floor"}, {a, "A"}, {b, "B"}, {c, "C"}};
    void *cb = HkPhantomCallbackShape_Create(reinterpret_cast<void *>(&phantom_enter), reinterpret_cast<void *>(&phantom_leave), nullptr);
    g_names[cb] = "phantom";
    void *bv = HkBvShape_Create(HkSphereShape_Create(2), cb);
    void *pci = HkRigidBodyCinfo_Create();
    HkRigidBodyCinfo_SetShape(pci, bv);
    HkRigidBodyCinfo_SetMotionType(pci, 5);  // Fixed
    HkRigidBodyCinfo_SetQualityType(pci, 0); // Fixed
    void *ph = HkRigidBody_CreateWithCustomVelocity(pci);
    HkRigidBodyCinfo_Release(pci);
    HkRigidBody_SetCollisionFilterInfo(ph, HkGroupFilter_CalcFilterInfo(24, 7, 1, 1));
    HkWorld_AddEntity(s.world, ph);
    std::printf("t\tevent\tbody\tphantom\n");
    const double dt = 1.0 / 60;
    for (int i = 0; i < 9 * 60; ++i) {
        g_time = i * dt;
        if (i == 6 * 60 || i == 450)
            HkRigidBody_SetWorldMatrix(ph, translation(v(4, -6, 4)));
        if (i == 7 * 60)
            HkRigidBody_SetWorldMatrix(ph, translation(v(0, 0, 0)));
        if (i == 8 * 60)
            HkRigidBody_SetLinearVelocity(c, v(0, 1, 0));
        if (i == 510) {
            std::printf("%.3f\tremove\t-\n", g_time);
            HkWorld_RemoveEntity(s.world, ph);
        }
        step(s, queue, pool, dt);
        if (i % 60 == 59) {
            Vector3 pa = HkRigidBody_GetCenterOfMassWorld(a), pc = HkRigidBody_GetCenterOfMassWorld(c);
            std::printf("# %.0f s: A at %.2f %.2f %.2f%s, C at %.2f %.2f %.2f%s\n", g_time + dt, pa.X, pa.Y, pa.Z,
                        HkRigidBody_GetIsActive(a) ? "" : " asleep", pc.X, pc.Y, pc.Z, HkRigidBody_GetIsActive(c) ? "" : " asleep");
        }
    }
}

// ---- restitution (scene restitution)

// No gravity, no friction effects: pairs of 20 kg small block boxes, A moving at v into
// B at rest, both with restitution e (Havok combines the two as their geometric mean);
// and A moving into a fixed large block. Each case runs at four hit phases (A starts a
// quarter step's travel further back each time) and prints the mean and the spread; the
// cases sit 6 m apart.
static void restitution(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(v(0, 0, 0));
    // RESTING=v: the world's contact resting velocity (the game's is float max)
    if (const char *r = std::getenv("RESTING"))
        ci.ContactRestingVelocity = float(std::atof(r));
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    HkGroupFilter_Create(s.world);
    struct Case {
        double e, v;
        bool fixed;
        int phase;
        void *a, *b;
    };
    std::vector<Case> cases;
    for (bool fixed : {false, true})
        for (double e : {0.0, 0.2, 0.4, 0.7, 1.0})
            for (double sp : {0.5, 1.0, 2.0, 5.0, 10.0, 20.0})
                for (int ph = 0; ph < 4; ++ph)
                    cases.push_back({e, sp, fixed, ph, nullptr, nullptr});
    for (size_t i = 0; i < cases.size(); ++i) {
        auto &c = cases[i];
        double z = 6.0 * i;
        c.a = s.grid(v(-1 - c.phase * c.v / 240, 0, z), 1, 1, 1, S, 20);
        c.b = c.fixed ? s.grid(v(L / 2 + 0.1, 0, z), 1, 1, 1, L, 0, true) : s.grid(v(0, 0, z), 1, 1, 1, S, 20);
        for (void *x : {c.a, c.b})
            HkRigidBody_SetRestitution(x, float(c.e));
        HkRigidBody_SetLinearVelocity(c.a, v(c.v, 0, 0));
    }
    // 2.5 s: the slowest reaches its partner after 1.5 s
    for (int i = 0; i < 150; ++i)
        step(s, queue, pool, 1.0 / 60);
    std::printf("target\te\tv\teffective\tmin\tmax\n");
    for (size_t i = 0; i < cases.size(); i += 4) {
        double sum = 0, lo = 1e9, hi = -1e9;
        for (size_t k = i; k < i + 4; ++k) {
            auto &c = cases[k];
            double va = HkRigidBody_GetLinearVelocity(c.a).X;
            double vb = c.fixed ? 0 : HkRigidBody_GetLinearVelocity(c.b).X;
            double eff = (vb - va) / c.v;
            sum += eff;
            lo = std::min(lo, eff);
            hi = std::max(hi, eff);
        }
        auto &c = cases[i];
        std::printf("%s\t%.1f\t%.1f\t%.3f\t%.3f\t%.3f\n", c.fixed ? "fixed" : "box", c.e, c.v, sum / 4, lo, hi);
    }
}

// ---- mass changer (scene masschanger)

// No gravity. Box A (small block, 20 kg) on the character layer 18 with MyCharacter's mass
// changer (layer 16's inverse mass scaled to 0 in its contacts) moves at 2 m/s into box B
// (20 kg) on layer 16; box C does the same into box D on layer 15. MASS_CHANGER_OFF=1: no
// mass changer.
static void masschanger(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(v(0, 0, 0));
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    HkGroupFilter_Create(s.world);
    // the bodies with the changer fire contact point callbacks (MyCharacter's, like
    // MyFloatingObject's, have a delay of 0)
    void *a = s.grid(v(-2, 0, 0), 1, 1, 1, S, 20, false, 0);
    void *b = s.grid(v(0, 0, 0), 1, 1, 1, S, 20);
    void *c = s.grid(v(-2, 0, 5), 1, 1, 1, S, 20, false, 0);
    void *d = s.grid(v(0, 0, 5), 1, 1, 1, S, 20);
    g_names = {{a, "A"}, {b, "B"}, {c, "C"}, {d, "D"}};
    for (auto [x, layer] : {std::pair{a, 18}, std::pair{b, 16}, std::pair{c, 18}, std::pair{d, 15}}) {
        HkWorld_RemoveEntity(s.world, x);
        HkRigidBody_SetLayer(x, layer);
        HkWorld_AddEntity(s.world, x);
    }
    // MyFloatingObject and the dead MyCharacter set property 255 first
    if (std::getenv("PROPERTY_255"))
        for (void *x : {a, c})
            HkEntity_SetProperty(x, 255, 0);
    if (!std::getenv("MASS_CHANGER_OFF"))
        for (void *x : {a, c})
            HkMassChangerUtil_Create(x, 1 << 16, 1, 0);
    HkRigidBody_SetLinearVelocity(a, v(2, 0, 0));
    HkRigidBody_SetLinearVelocity(c, v(2, 0, 0));
    for (int i = 0; i < 120; ++i)
        step(s, queue, pool, 1.0 / 60);
    for (void *x : {a, b, c, d})
        std::printf("%s\tvx %.3f\tx %.3f\n", bname(x), HkRigidBody_GetLinearVelocity(x).X, HkRigidBody_GetCenterOfMassWorld(x).X);
}

// ---- queries (scene queries)

static const char *key_str(uint32_t k)
{
    static char b[4][16];
    static int i;
    i = (i + 1) % 4;
    if (k == 0xFFFFFFFFu)
        return "-";
    std::snprintf(b[i], sizeof b[i], "%u", k);
    return b[i];
}

static void print_hit(const char *what, const HitInfo &h)
{
    std::printf("%s\t%s key %s (%d keys) at %.3f %.3f %.3f normal %.3f %.3f %.3f fraction %.4f\n", what, bname(h.Body), key_str(h.Keys[0]), h.KeyCount,
                h.Position.X, h.Position.Y, h.Position.Z, h.Normal.X, h.Normal.Y, h.Normal.Z, h.Fraction);
}

// A 1 m static floor of 4x1x4 large blocks (top at y 0), a large block box resting on it
// at the origin and a 3x1x1 small block bar beside it at x 4; the world's queries as the
// game makes them (MyPhysics), on the real world and on shapes alone.
static void queries(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(G);
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    HkGroupFilter_Create(s.world);
    void *pairs = HkWorld_CreateBodyPairCollection();
    void *floor = s.grid(v(0, -L / 2, 0), 4, 1, 4, L, 0, true);
    void *box = s.grid(v(0, L / 2, 0), 1, 1, 1, L, 1000);
    void *bar = s.grid(v(4, S / 2, 0), 3, 1, 1, S, 30);
    g_names = {{floor, "floor"}, {box, "box"}, {bar, "bar"}};
    for (int i = 0; i < 30; ++i)
        step(s, queue, pool, 1.0 / 60);
    std::vector<uint8_t> mem(1 << 16);
    IntermediateBuffer buf{};
    auto reset = [&] { buf = {mem.data(), int32_t(mem.size()), 0, 0}; };
    Quaternion id{0, 0, 0, 1};
    auto penetrations = [&](const char *what) {
        auto *c = reinterpret_cast<BodyCollision *>(buf.Buffer);
        std::printf("%s\t", what);
        for (int i = 0; i < buf.Size / int(sizeof(BodyCollision)); ++i)
            std::printf(" %s:%s", bname(c[i].Body), key_str(c[i].ShapeKey));
        std::printf("\n");
    };
    // penetrations: the box's top corner region, a sphere over the floor and the bar's middle
    reset();
    HkWorld_GetPenetrationsBox(s.world, pairs, v(0.5, 0.5, 0.5), v(1, 2.5, 1), id, GRID_LAYER, &buf);
    penetrations("box at the box's top corner");
    reset();
    HkWorld_GetPenetrationsShape(s.world, pairs, HkSphereShape_Create(3), v(-3, 0, -3), id, GRID_LAYER, &buf);
    penetrations("sphere r3 over the floor");
    reset();
    HkWorld_GetPenetrationsShape(s.world, pairs, HkSphereShape_Create(0.2f), v(4, 0.5, 0), id, GRID_LAYER, &buf);
    penetrations("sphere r0.2 on the bar's middle");
    for (double gap : {0.0, 0.02, 0.04, 0.06, 0.09, 0.11}) {
        reset();
        HkWorld_GetPenetrationsBox(s.world, pairs, v(0.5, 0.5, 0.5), v(0, L + 0.5 + gap, 0), id, GRID_LAYER, &buf);
        char what[64];
        std::snprintf(what, sizeof what, "box %.2f m over the box", gap);
        penetrations(what);
    }
    // shape against shape: an explosion sphere against the floor's shape
    reset();
    HkWorld_GetPenetrationsShapeShape(s.world, pairs, HkSphereShape_Create(3), v(-3, 0, -3), id, HkRigidBody_GetShape(floor),
                                      HkRigidBody_GetCenterOfMassWorld(floor), id, &buf);
    {
        auto *c = reinterpret_cast<ShapeCollision *>(buf.Buffer);
        std::printf("sphere r3 against the floor's shape\t");
        for (int i = 0; i < buf.Size / int(sizeof(ShapeCollision)); ++i)
            std::printf(" %s(%u)", key_str(c[i].Keys[0]), c[i].KeyCount);
        std::printf("\n");
    }
    for (double gap : {0.02, 0.06, 0.09, 0.11}) {
        reset();
        HkWorld_GetPenetrationsShapeShape(s.world, pairs, HkSphereShape_Create(1), v(1.25, 1 + gap, 1.25), id, HkRigidBody_GetShape(floor),
                                          HkRigidBody_GetCenterOfMassWorld(floor), id, &buf);
        std::printf("sphere r1 %.2f m over the floor's shape\t%d hits\n", gap, buf.Size / int(sizeof(ShapeCollision)));
    }
    void *unit = HkBoxShape_CreateWithConvexRadius(v(0.5, 0.5, 0.5), 0);
    for (double d : {0.9, 1.0, 1.02, 1.05, 1.08, 1.099, 1.1})
        std::printf("unit boxes %.2f apart penetrate\t%d\n", d,
                    HkWorld_IsPenetratingShapeShape(s.world, unit, v(0, 0, 0), id, unit, v(d, 0, 0), id));
    std::printf("unit box against sphere r1 at 1.45 (transforms)\t%d\n",
                HkWorld_IsPenetratingShapeShapeTransform(s.world, unit, translation(v(0, 0, 0)), HkSphereShape_Create(1), translation(v(1.45, 0, 0))));
    // shape casts: a 0.5 m sphere down onto the box from 10 m, and along the floor into the bar
    void *ball = HkSphereShape_Create(0.5f);
    uint32_t info = HkGroupFilter_CalcFilterInfo(GRID_LAYER, 0, 0, 0);
    float f = -1;
    bool hit = HkWorld_CastShape(s.world, v(0, -10, 0), ball, translation(v(0, 10, 0)), GRID_LAYER, 0, &f);
    std::printf("cast down onto the box\t%d fraction %.4f\n", hit, f);
    Vector3 p{};
    hit = HkWorld_CastShapeReturnPoint(s.world, v(0, -10, 0), ball, translation(v(0, 10, 0)), GRID_LAYER, 0, &p);
    std::printf("cast down, point\t%d at %.3f %.3f %.3f\n", hit, p.X, p.Y, p.Z);
    Vector3 n{};
    hit = HkWorld_CastShapeReturnContactData(s.world, v(0, -10, 0), ball, translation(v(0, 10, 0)), info, 0, &p, &n, &f);
    std::printf("cast down, contact data\t%d at %.3f %.3f %.3f normal %.3f %.3f %.3f distance %.4f\n", hit, p.X, p.Y, p.Z, n.X, n.Y, n.Z, f);
    HitInfo h{};
    hit = HkWorld_CastShapeReturnContactBodyData(s.world, v(-10, 0.5, 0), ball, translation(v(10, 0.6, 0)), info, 0, &h);
    std::printf("cast -x at 0.6 m: %d\n", hit);
    print_hit("  first", h);
    reset();
    hit = HkWorld_CastShapeReturnContactBodyDatas(s.world, v(-10, 0.6, 0), ball, translation(v(10, 0.6, 0)), info, 0, &buf);
    std::printf("cast -x at 0.6 m, all: %d\n", hit);
    for (int i = 0; i < buf.Size / int(sizeof(HitInfo)); ++i)
        print_hit("  hit", reinterpret_cast<HitInfo *>(buf.Buffer)[i]);
    reset();
    hit = HkWorld_CastShapeReturnContactBodyDatas(s.world, v(4, -3, 0.2), ball, translation(v(4, 3, 0.2)), info, 0, &buf);
    std::printf("cast down onto the bar's middle, all: %d\n", hit);
    for (int i = 0; i < buf.Size / int(sizeof(HitInfo)); ++i)
        print_hit("  hit", reinterpret_cast<HitInfo *>(buf.Buffer)[i]);
    for (double to : {3.0, 2.0}) {
        reset();
        hit = HkWorld_CastShapeReturnContactBodyDatas(s.world, v(0, to, 0), ball, translation(v(0, 2.7, 0)), info, 0, &buf);
        std::printf("cast starting 0.3 m inside the box's top to y %.0f, all: %d\n", to, hit);
        for (int i = 0; i < buf.Size / int(sizeof(HitInfo)); ++i)
            print_hit("  hit", reinterpret_cast<HitInfo *>(buf.Buffer)[i]);
    }
    for (double y : {3.05, 3.02}) {
        f = -1;
        hit = HkWorld_CastShape(s.world, v(0, y + 1, 0), ball, translation(v(0, y, 0)), GRID_LAYER, 0, &f);
        std::printf("cast up from %.2f m over the box\t%d fraction %.4f\n", y - 3, hit, f);
    }
}

// ---- connector detector (scene detector)

// MyShipConnector's detector and ejector bodies: dynamic, no mass properties (Havok's
// default of 1 kg), a phantom bounding volume for a shape, held by fixed constraints to
// the grid. An 8 t large grid of 2x1x1 blocks rests on a fixed floor with two of them at
// its front; the grid should not move.
static void detector(void *queue, void *pool)
{
    Scene s;
    WorldCInfo ci = game_world_cinfo(G);
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    HkGroupFilter_Create(s.world);
    g_names[s.grid(v(0, -L / 2, 0), 4, 1, 4, L, 0, true)] = "floor";
    void *grid = s.grid(v(0, L / 2 + 0.01, 0), 2, 1, 1, L, 8000);
    g_names[grid] = "grid";
    HkRigidBody_SetEnableDeactivation(grid, true);
    Vector3 front = v(L, L / 2, 0); // the grid's +x face, from its center
    for (int k = 0; k < 2; ++k) {
        void *cb = HkPhantomCallbackShape_Create(reinterpret_cast<void *>(&phantom_enter), reinterpret_cast<void *>(&phantom_leave), nullptr);
        g_names[cb] = k ? "sphere's phantom" : "box's phantom";
        void *bv = HkBvShape_Create(k ? HkSphereShape_Create(1.3f) : HkBoxShape_CreateWithConvexRadius(v(0.5, 0.5, 0.5), 0), cb);
        void *bci = HkRigidBodyCinfo_Create();
        HkRigidBodyCinfo_SetShape(bci, bv);
        HkRigidBodyCinfo_SetMotionType(bci, 1);  // Dynamic
        HkRigidBodyCinfo_SetQualityType(bci, 4); // Moving
        HkRigidBodyCinfo_SetPosition(bci, v(front.X + 1.32, front.Y, front.Z));
        void *body = HkRigidBody_CreateWithCustomVelocity(bci);
        HkRigidBodyCinfo_Release(bci);
        HkRigidBody_SetLayer(body, 24 + 2 * k);
        g_names[body] = k ? "sphere" : "box";
        HkWorld_AddEntity(s.world, body);
        void *d = HkFixedConstraintData_Create();
        // the grid's frame at its front face; the detector's 1.32 m behind its center
        Vector3 off = s.center[grid];
        HkFixedConstraintData_SetInBodySpaceInternal(d, translation(v(front.X + off.X, front.Y + off.Y - L / 2, front.Z + off.Z)),
                                                     translation(v(-1.32, 0, 0)));
        HkWorld_AddConstraint(s.world, HkConstraint_Create(grid, body, d, 0));
    }
    std::printf("t\tx\ty\tz\tspeed\tspin\n");
    const double dt = 1.0 / 60;
    for (int i = 0; i < 20 * 60; ++i) {
        g_time = i * dt;
        step(s, queue, pool, dt);
        if (i % 60 == 59) {
            Vector3 p = HkRigidBody_GetCenterOfMassWorld(grid);
            std::printf("%.0f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f%s\n", g_time + dt, p.X, p.Y, p.Z, len(HkRigidBody_GetLinearVelocity(grid)),
                        len(HkRigidBody_GetAngularVelocity(grid)), HkRigidBody_GetIsActive(grid) ? "" : " asleep");
        }
    }
}

// ---- breakable and malleable constraints (scenes breakable, malleable)

// A 1 t box of large blocks hanging on a fixed constraint from a fixed block, no
// gravity: a breakable one (landing gear) under a force growing by 1000 N per second
// (BREAK_THRESHOLD, 5000); prints when and at what force it broke.
static void breakable(void *queue, void *pool)
{
    Scene s;
    // BREAK_GRAVITY=1: under gravity as well
    WorldCInfo ci = game_world_cinfo(std::getenv("BREAK_GRAVITY") ? G : v(0, 0, 0));
    s.world = HkWorld_CreateCInfo(&ci, nullptr);
    HkWorld_MarkForWrite(s.world);
    HkWorld_RegisterWithJobQueue(s.world, queue);
    void *base = s.grid(v(0, 0, 0), 1, 1, 1, L, 0, true);
    void *box = s.grid(v(0, -L, 0), 1, 1, 1, L, 1000);
    HkRigidBody_SetEnableDeactivation(box, false);
    void *fixed = HkFixedConstraintData_Create();
    HkFixedConstraintData_SetInBodySpaceInternal(fixed, translation(v(0, -L / 2, 0)), translation(v(0, L / 2, 0)));
    void *d = HkBreakableConstraintData_Create(fixed);
    const char *e = std::getenv("BREAK_THRESHOLD");
    float threshold = e ? float(std::atof(e)) : 5000;
    HkBreakableConstraintData_SetThreshold(d, threshold);
    // BREAK_KEEP=1: the broken constraint stays in the world, without the velocity reapplied
    bool keep = std::getenv("BREAK_KEEP") != nullptr;
    HkBreakableConstraintData_SetRemoveFromWorldOnBrake(d, !keep);
    HkBreakableConstraintData_SetReapplyVelocityOnBreak(d, !keep);
    void *c = HkConstraint_Create(base, box, d, 0);
    HkWorld_AddConstraint(s.world, c);
    const double dt = 1.0 / 60;
    for (int i = 0; i < 60 * 60; ++i) {
        double t = i * dt, f = 1000 * t;
        HkRigidBody_ApplyForce(box, float(dt), v(0, -f, 0));
        step(s, queue, pool, dt);
        if (HkBreakableConstraintData_GetIsBroken(d, c) || !HkConstraint_IsInWorld(c)) {
            Vector3 vel = HkRigidBody_GetLinearVelocity(box);
            std::printf("threshold %.0f: broke at t %.3f force %.0f N (in world %d, box speed %.3f)\n", threshold, t, f, HkConstraint_IsInWorld(c),
                        vel.Y);
            return;
        }
    }
    std::printf("threshold %.0f: held to %.0f N\n", threshold, 1000 * 60.0);
}

// The same box 1 m below where a malleable fixed constraint (MALLEABLE_KIND=prismatic:
// a malleable prismatic along X, 1 m off along X and 1 m along Y; hinge: a hinge about
// X) wants it, under gravity; prints the distance to the pivot along Y and X over time for each strength.
static void malleable(void *queue, void *pool)
{
    std::string kind = std::getenv("MALLEABLE_KIND") ? std::getenv("MALLEABLE_KIND") : "fixed";
    bool prismatic = kind == "prismatic";
    for (float strength : {1e-5f, 1e-3f, 0.01f, 0.1f, 1.f}) {
        Scene s;
        WorldCInfo ci = game_world_cinfo(G);
        s.world = HkWorld_CreateCInfo(&ci, nullptr);
        HkWorld_MarkForWrite(s.world);
        HkWorld_RegisterWithJobQueue(s.world, queue);
        void *base = s.grid(v(0, 0, 0), 1, 1, 1, L, 0, true);
        void *box = s.grid(v(prismatic ? 1 : 0, -L - 1, 0), 1, 1, 1, L, 1000);
        HkRigidBody_SetEnableDeactivation(box, false);
        void *inner;
        if (kind == "hinge") {
            // a hinge about X (MyShipConnector's magnet): the box swings, 1 m off its pivot
            inner = HkHingeConstraintData_Create();
            HkHingeConstraintData_SetInBodySpaceInternal(inner, v(0, -L / 2, 0), v(0, L / 2, 0), v(1, 0, 0), v(1, 0, 0));
        } else if (prismatic) {
            inner = HkPrismaticConstraintData_Create();
            HkPrismaticConstraintData_SetInBodySpaceInternal(inner, v(0, -L / 2, 0), v(0, L / 2, 0), v(1, 0, 0), v(1, 0, 0), v(0, 1, 0), v(0, 1, 0));
        } else {
            inner = HkFixedConstraintData_Create();
            HkFixedConstraintData_SetInBodySpaceInternal(inner, translation(v(0, -L / 2, 0)), translation(v(0, L / 2, 0)));
        }
        void *d = HkMalleableConstraintData_Create(inner);
        HkMalleableConstraintData_SetStrength(d, strength);
        HkWorld_AddConstraint(s.world, HkConstraint_Create(base, box, d, 0));
        std::printf("strength %g:", strength);
        const double dt = 1.0 / 60;
        for (int i = 1; i <= 8 * 60; ++i) {
            step(s, queue, pool, dt);
            if (i == 15 || i == 30 || i == 60 || i == 120 || i == 240 || i == 480) {
                Vector3 p = HkRigidBody_GetPosition(box);
                std::printf(" %.2fs y %.3f x %.3f", i * dt, -(p.Y + L), p.X);
            }
        }
        std::printf("\n");
    }
}

// BENCH_FRICTION sets the friction of both bodies (default 0.5, Havok's default)
static float bench_friction()
{
    const char *fr = std::getenv("BENCH_FRICTION");
    return fr ? float(std::atof(fr)) : 0.5f;
}

static double slope(double deg) { return std::tan(deg * M_PI / 180); }

static void build(const std::string &name, Scene &s)
{
    Vector3 origin = v(-64, -32, -64);
    if (name == "voxel_drop_small") {
        s.add_voxels(origin, flat);
        s.grid(v(0.25, 5.75, 0.25), 3, 3, 3, S, 3 * 3 * 3 * 25);
    } else if (name == "voxel_inside_small" || name == "voxel_inside_large" || name == "voxel_inside_deep") {
        // a grid spawned with its center 0.3 m (deep: 7 m) under flat voxel ground: does it
        // come out (center above ground) or fall through? (penetration recovery)
        s.add_voxels(origin, flat);
        bool large = name == "voxel_inside_large";
        double depth = name == "voxel_inside_deep" ? 7 : 0.3;
        if (large)
            s.grid(v(1.25, -depth, 1.25), 2, 2, 2, L, 2 * 2 * 2 * 500);
        else
            s.grid(v(0.25, -depth, 0.25), 3, 3, 3, S, 3 * 3 * 3 * 25);
    } else if (name == "gravity_action") {
        // free fall under a per-body gravity action, as the game applies planet gravity
        void *g = s.grid(v(0, 100, 0), 3, 3, 3, S, 3 * 3 * 3 * 25);
        void *a = HkRigidBody_GetGravityAction(g, nullptr, v(0, -9.81, 0));
        HkRigidBody_AddGravityAction(g, a);
    } else if (name == "voxel_drop_large") {
        s.add_voxels(origin, flat);
        s.grid(v(1.25, 7.5, 1.25), 3, 2, 3, L, 3 * 2 * 3 * 500);
    } else if (name == "voxel_slab") {
        // the in-game probe's bigship: a level 20x4x20 large grid (50 x 10 x 50 m, 800 t)
        // with its center 8 m over a 15 degree slope, so its uphill side starts up to 3.7 m
        // inside the terrain (penetration recovery of a big body)
        double k = slope(15);
        s.add_voxels(origin, [k](double x, double) { return -k * x; });
        s.grid(v(0, 8, 0), 20, 4, 20, L, 800000);
    } else if (name.rfind("voxel_slope", 0) == 0) {
        // voxel_slope<degrees>; BENCH_FRICTION sets the friction of both bodies
        double k = slope(std::atof(name.c_str() + 11));
        const char *fr = std::getenv("BENCH_FRICTION");
        float f = fr ? float(std::atof(fr)) : 0.5f;
        s.add_voxels(origin, [k](double x, double) { return -k * x; }, f);
        s.grid_friction = f;
        double c = std::cos(std::atan(k)), sn = std::sin(std::atan(k));
        void *g = s.grid(v(0.75 * sn, 0.76 * c, 0.25), 3, 3, 3, S, 3 * 3 * 3 * 25);
        // rotate the grid onto the slope: about Z by -atan(k)
        double a = -std::atan(k);
        Matrix m = translation(HkRigidBody_GetPosition(g));
        m.M[0] = float(std::cos(a));
        m.M[1] = float(std::sin(a));
        m.M[4] = float(-std::sin(a));
        m.M[5] = float(std::cos(a));
        Vector3 off = s.center[g];
        // keep the grid center where it was
        double cx = 0.75 * sn - (off.X * m.M[0] + off.Y * m.M[4]), cy = 0.76 * c - (off.X * m.M[1] + off.Y * m.M[5]);
        m.M[12] = float(cx);
        m.M[13] = float(cy);
        m.M[14] = float(0.25 - off.Z);
        HkRigidBody_SetWorldMatrix(g, m);
        s.check = [g]() {
            char b[64];
            Vector3 p = HkRigidBody_GetCenterOfMassWorld(g);
            std::snprintf(b, sizeof b, "center at x %.3f y %.3f", p.X, p.Y);
            return std::string(b);
        };
    } else if (name == "flat_slide_small" || name == "flat_slide_large") {
        // a grid resting on flat voxel ground, pushed to 10 m/s along x
        bool large = name == "flat_slide_large";
        s.add_voxels(origin, flat, bench_friction());
        s.grid_friction = bench_friction();
        double e = large ? L : S;
        // BENCH_X0 moves the start (the voxel cell borders are at multiples of 8 m)
        const char *x0 = std::getenv("BENCH_X0");
        void *g = s.grid(v(x0 ? std::atof(x0) : -40, e * 0.5 + 0.005, 0), 3, 1, 3, e, 3 * 3 * (large ? 500 : 25));
        s.drive = [g](double t) {
            if (t < 0.3)
                return;
            static void *pushed = nullptr;
            if (pushed != g) {
                pushed = g;
                HkRigidBody_SetLinearVelocity(g, v(10, 0, 0));
            }
        };
    } else if (name == "grid_slide" || name == "grid_slide_large") {
        // a small (3x3x3) or large (3x1x3) grid on a static large grid floor, pushed to 10 m/s
        s.grid_friction = bench_friction();
        s.grid(v(0, -1.25, 0), 16, 1, 4, L, 0, true);
        bool large = name == "grid_slide_large";
        void *g = large ? s.grid(v(-15, 1.25 + 0.005, 0), 3, 1, 3, L, 3 * 3 * 500) : s.grid(v(-15, 0.75 + 0.005, 0), 3, 3, 3, S, 3 * 3 * 3 * 25);
        s.drive = [g](double t) {
            static void *pushed = nullptr;
            if (t >= 0.3 && pushed != g) {
                pushed = g;
                HkRigidBody_SetLinearVelocity(g, v(10, 0, 0));
            }
        };
    } else if (name == "voxel_slide") {
        s.add_voxels(origin, [](double x, double z) { return 0.4 * std::sin(x * 0.4) * std::cos(z * 0.3); });
        void *g = s.grid(v(-40, 2.0, 0), 3, 1, 5, L, 3 * 5 * 500);
        HkRigidBody_SetLinearVelocity(g, v(10, 0, 0));
    } else if (name == "voxel_invalidate") {
        s.add_voxels(origin, flat);
        void *g = s.grid(v(4.25, 0.76, 4.25), 3, 3, 3, S, 3 * 3 * 3 * 25);
        void *u = s.voxel_shape_ptr;
        s.drive = [u](double t) {
            static std::vector<Vector3I> buf(64);
            if (std::fabs(t - 3.0) < 1e-6 || std::fabs(t - 4.0) < 1e-6) {
                int n = HkUniformGridShape_InvalidateRange(u, v(8, 4, 8), v(8, 4, 8), 64, buf.data());
                std::fprintf(stderr, "t %.2f invalidated %d\n", t, n);
            }
        };
        (void)g;
    } else {
        std::fprintf(stderr, "unknown scene %s\n", name.c_str());
        std::exit(2);
    }
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s Havok.dll sidecar [--seconds S] [--trace PREFIX] [SCENE...]\n", argv[0]);
        return 2;
    }
    double seconds = 10;
    std::string trace;
    std::vector<std::string> names;
    for (int i = 3; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (a == "--trace" && i + 1 < argc) trace = argv[++i];
        else names.push_back(a);
    }
    if (names.empty())
        names = {"voxel_drop_small", "voxel_drop_large", "voxel_slope15", "voxel_slope30", "voxel_slide", "voxel_invalidate"};

    Init(argv[1], argv[2]);
    HkBaseSystem_Init(64 * 1024 * 1024, nullptr, false);
    void *pool = HkJobThreadPool_CreateWithNumThreads(1);
    void *queue = HkJobQueue_CreateWithNumThreads(2);
    const double dt = 1.0 / 60;
    std::printf("scene\tbody\tt_peak2_s\tpeak2_m\trest_y_m\trest_x_m\tspeed_end\tmin_y_m\trequests\tcells\tthreads\tnotes\n");
    for (auto &name : names) {
        if (name == "ugrid_api") {
            ugrid_api(queue, pool);
            continue;
        }
        if (name == "contact_api") {
            contact_api(queue, pool);
            continue;
        }
        if (name == "character") {
            character(queue, pool);
            continue;
        }
        if (name == "breakable") {
            breakable(queue, pool);
            continue;
        }
        if (name == "malleable") {
            malleable(queue, pool);
            continue;
        }
        if (name == "rotor") {
            rotor(queue, pool);
            continue;
        }
        if (name == "restitution") {
            restitution(queue, pool);
            continue;
        }
        if (name == "masschanger") {
            masschanger(queue, pool);
            continue;
        }
        if (name == "queries") {
            queries(queue, pool);
            continue;
        }
        if (name == "detector") {
            detector(queue, pool);
            continue;
        }
        if (name == "phantom") {
            phantom(queue, pool);
            continue;
        }
        if (name == "ball") {
            ball(queue, pool);
            continue;
        }
        if (name == "wheels") {
            wheels(queue, pool);
            continue;
        }
        Scene s;
        WorldCInfo ci = game_world_cinfo(name == "gravity_action" ? v(0, 0, 0) : G);
        s.world = HkWorld_CreateCInfo(&ci, nullptr);
        HkWorld_MarkForWrite(s.world);
        HkWorld_RegisterWithJobQueue(s.world, queue);
        build(name, s);
        FILE *tr = trace.empty() ? nullptr : std::fopen((trace + name + ".tsv").c_str(), "w");
        if (tr)
            std::fprintf(tr, "t_s\tx\ty\tz\tspeed\tvx\tvy\tvz\n");
        std::vector<double> min_y(s.tracked.size(), 1e9), last_y(s.tracked.size()), peak(s.tracked.size(), -1e9), tpeak(s.tracked.size());
        std::vector<int> rising(s.tracked.size()), bounces(s.tracked.size());
        long steps = std::lround(seconds / dt);
        for (long i = 0; i < steps; ++i) {
            double t = i * dt;
            if (s.drive)
                s.drive(t);
            step(s, queue, pool, dt);
            for (size_t k = 0; k < s.tracked.size(); ++k) {
                Vector3 p = HkRigidBody_GetCenterOfMassWorld(s.tracked[k]);
                Vector3 vel = HkRigidBody_GetLinearVelocity(s.tracked[k]);
                min_y[k] = std::min(min_y[k], double(p.Y));
                // second local maximum of the height = the first bounce's top
                if (i > 0 && p.Y > last_y[k] + 1e-4)
                    rising[k] = 1;
                else if (rising[k] && p.Y < last_y[k] - 1e-4) {
                    rising[k] = 0;
                    if (++bounces[k] == 1) {
                        peak[k] = last_y[k];
                        tpeak[k] = t;
                    }
                }
                last_y[k] = p.Y;
                if (tr && i % 6 == 5)
                    std::fprintf(tr, "%.2f\t%.4f\t%.4f\t%.4f\t%.4f\t%.4f\t%.4f\t%.4f\n", t + dt, p.X, p.Y, p.Z, len(vel), vel.X, vel.Y, vel.Z);
            }
        }
        for (size_t k = 0; k < s.tracked.size(); ++k) {
            Vector3 p = HkRigidBody_GetCenterOfMassWorld(s.tracked[k]);
            std::printf("%s\t%zu\t%.2f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%zu\t%s\n", name.c_str(), k, bounces[k] ? tpeak[k] : -1, bounces[k] ? peak[k] : 0,
                        p.Y, p.X, len(HkRigidBody_GetLinearVelocity(s.tracked[k])), min_y[k], s.terrain.requests, s.terrain.requested_cells,
                        s.terrain.threads.size(), s.check ? s.check().c_str() : "");
        }
        std::fflush(stdout);
        if (tr)
            std::fclose(tr);
        // ponytail: worlds are leaked, one process runs a handful of scenes
    }
    return 0;
}
