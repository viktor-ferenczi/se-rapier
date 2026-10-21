using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using HarmonyLib;
using Sandbox.Common.ObjectBuilders;
using Sandbox.Engine.Voxels;
using Sandbox.Game;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Blocks;
using Sandbox.Game.Entities.Character;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.Entities.Planet;
using Sandbox.Game.World;
using Sandbox.ModAPI;
using VRage;
using VRage.Game;
using VRage.Game.Components;
using VRage.Game.Entity;
using VRage.ObjectBuilders;
using VRage.Plugins;
using VRage.Utils;
using VRageMath;

namespace RapierProbe;

// Test-only plugin for SE1-0292: runs physics scenarios once a world is loaded and logs
// what happens, so the same world can be compared between the game's Havok and havok-shim.
//
// RAPIER_PROBE_SCENARIOS  comma separated scenario names (see Scenarios below)
// RAPIER_PROBE_OUT        folder for probe.tsv and probe.log
//
// Every scenario gets its own spot on the planet surface, 80 m apart along a line that
// starts 100 m from the world's biggest static grid, so runs with either engine use the
// same terrain. Rows of probe.tsv: scenario, time, height of the grid center above the
// terrain (or above the asteroid center), speed, angular speed, distance moved along the
// surface.
public class Plugin : IPlugin
{
    private static string outDir;
    private static readonly Queue<string> Pending = new();
    private static Scenario current;
    private static int spot;
    private static double readyAt = -1;
    private static bool done;

    public void Init(object gameInstance)
    {
        outDir = Environment.GetEnvironmentVariable("RAPIER_PROBE_OUT") ?? MyFileSystemPath();
        Directory.CreateDirectory(outDir);
        foreach (
            var s in (Environment.GetEnvironmentVariable("RAPIER_PROBE_SCENARIOS") ?? "").Split(',')
        )
            if (s.Trim().Length > 0)
                Pending.Enqueue(s.Trim());
        // RAPIER_PROBE_FIRST_SPOT: start at another spot along the line (80 m apart)
        int.TryParse(Environment.GetEnvironmentVariable("RAPIER_PROBE_FIRST_SPOT"), out spot);
        new Harmony("rapier-probe").PatchAll(typeof(Plugin).Assembly);
        Log($"loaded, scenarios: {string.Join(",", Pending)}");
    }

    private static string MyFileSystemPath() => VRage.FileSystem.MyFileSystem.UserDataPath;

    public static void Log(string message)
    {
        File.AppendAllText(
            Path.Combine(outDir, "probe.log"),
            $"{DateTime.Now:HH:mm:ss.fff} {message}\n"
        );
        MyLog.Default.WriteLine("RapierProbe: " + message);
    }

    public static void Row(string row) =>
        File.AppendAllText(Path.Combine(outDir, "probe.tsv"), row + "\n");

    public static double Now => MySession.Static.ElapsedGameTime.TotalSeconds;

    public void Update()
    {
        if (done || MySession.Static == null || !MySession.Static.Ready)
            return;
        try
        {
            if (readyAt < 0)
            {
                readyAt = Now;
                Log("session ready");
                Row("scenario\tt_s\theight_m\tspeed_mps\tangular_rps\tmoved_m");
                Log($"planet {MyPlanets.GetPlanets().OrderBy(pl => pl.EntityId).Count()} known");
            }
            if (Now - readyAt < 10) // let the planet and the station settle
                return;
            // A dedicated server runs its scenarios once a client plays (multiplayer rig)
            if (
                current == null
                && Sandbox.Engine.Platform.Game.IsDedicated
                && !Sandbox
                    .Game.Multiplayer.Sync.Players.GetOnlinePlayers()
                    .Any(p => p.Character != null && !p.Character.IsDead)
            )
                return;
            // A client joining a server respawns (the rig clicks it) before it can play
            if (
                current == null
                && !Sandbox.Game.Multiplayer.Sync.IsServer
                && (
                    MySession.Static.LocalCharacter == null
                    || MySession.Static.LocalCharacter.IsDead
                )
            )
                return;
            if (current == null)
            {
                if (Pending.Count == 0)
                {
                    Log("DONE");
                    done = true;
                    return;
                }
                var name = Pending.Dequeue();
                current = Scenarios.Create(name);
                if (current == null)
                {
                    Log($"unknown scenario {name}");
                    return;
                }
                current.Name = name;
                current.Begin(spot++);
                Log($"start {name}");
            }
            if (!current.Tick())
            {
                Log($"end {current.Name}: {current.Summary()}");
                current.Cleanup();
                current = null;
            }
        }
        catch (Exception e)
        {
            Log("ERROR " + e);
            current = null;
        }
    }

    public void Dispose() { }
}

// The game's physics step time: MyPhysics.StepWorldsInternal steps every cluster's world,
// the engine's step and the contact callbacks it runs, on the update thread.
[HarmonyPatch(typeof(Sandbox.Engine.Physics.MyPhysics), "StepWorldsInternal")]
public static class StepTimer
{
    private static readonly System.Diagnostics.Stopwatch Watch = new();
    private static readonly List<double> Samples = new();

    public static void Prefix() => Watch.Restart();

    public static void Postfix() => Samples.Add(Watch.Elapsed.TotalMilliseconds);

    public static void Clear() => Samples.Clear();

    /// Mean, median, 95th percentile and maximum step time in ms since index `from`
    public static string Stats(int from)
    {
        var s = Samples.Skip(from).OrderBy(x => x).ToList();
        if (s.Count == 0)
            return "no steps";
        return $"{s.Count} steps mean {s.Average():F2} p50 {s[s.Count / 2]:F2} p95 {s[(int)(s.Count * 0.95)]:F2} max {s[^1]:F2} ms";
    }

    public static int Count => Samples.Count;
}

// The game's calls into HkRigidBody, HkConstraint and HkCustomWheelConstraintData methods
// and property setters on the bodies and constraints in `Watched`, counted by method
// (rover_park with RAPIER_PROBE_CENSUS=1: the rover's first 10 s, #1153)
[HarmonyPatch]
public static class Census
{
    public static readonly HashSet<object> Watched = new();
    public static readonly Dictionary<string, int> Counts = new();

    static IEnumerable<System.Reflection.MethodBase> TargetMethods() =>
        new[]
        {
            typeof(Havok.HkRigidBody),
            typeof(Havok.HkConstraint),
            typeof(Havok.HkCustomWheelConstraintData),
        }
            .SelectMany(t =>
                t.GetMethods(
                    System.Reflection.BindingFlags.Instance
                        | System.Reflection.BindingFlags.Public
                        | System.Reflection.BindingFlags.DeclaredOnly
                )
            )
            .Where(m => !m.IsAbstract && !m.ContainsGenericParameters && !m.Name.StartsWith("get_"))
            .Where(m => m.Name != "Equals" && m.Name != "GetHashCode" && m.Name != "ToString");

    public static void Prefix(object __instance, System.Reflection.MethodBase __originalMethod)
    {
        if (__instance == null || Watched.Count == 0 || !Watched.Contains(__instance))
            return;
        var k = __originalMethod.DeclaringType.Name + "." + __originalMethod.Name;
        lock (Counts)
            Counts[k] = Counts.TryGetValue(k, out var n) ? n + 1 : 1;
    }
}

// Parts of the game's wheel logic switched off, to see what a difference depends on (#1153):
// RAPIER_PROBE_NO_WHEEL_CONTACT=1 skips MyWheel's contact point callback (friction and
// restitution per contact), RAPIER_PROBE_NO_WHEEL_STEERING=1 its lateral slip correction
// impulses
[HarmonyPatch(typeof(MyWheel), nameof(MyWheel.ContactPointCallback))]
public static class NoWheelContact
{
    private static readonly bool Off =
        Environment.GetEnvironmentVariable("RAPIER_PROBE_NO_WHEEL_CONTACT") == "1";

    public static bool Prefix() => !Off;
}

[HarmonyPatch(typeof(MyWheel), "SteeringLogic")]
public static class NoWheelSteering
{
    private static readonly bool Off =
        Environment.GetEnvironmentVariable("RAPIER_PROBE_NO_WHEEL_STEERING") == "1";

    public static bool Prefix(ref bool __result)
    {
        if (!Off)
            return true;
        __result = false;
        return false;
    }
}

// Client prediction corrections (step 8). A client predicts what it controls, its character
// and the grid it pilots (MyPredictedSnapshotSync), and pulls the prediction towards the
// server's snapshots: the position correction of each frame goes into AverageCorrection,
// and a prediction too far off is reset to the server's (MySnapshotCache.Add with reset).
// Engines that disagree mean more and bigger corrections.
[HarmonyPatch]
public static class Corrections
{
    private class Stat
    {
        public int Frames,
            Corrected,
            Resets;
        public double Sum,
            Max;
    }

    private static readonly Dictionary<long, Stat> Stats = new();
    private static Sandbox.Game.Replication.History.MyPredictedSnapshotSync current;
    private static readonly System.Reflection.FieldInfo EntityField = AccessTools.Field(
        typeof(Sandbox.Game.Replication.History.MyPredictedSnapshotSync),
        "m_entity"
    );

    /// A correction smaller than this (m per frame) is noise
    private const double Threshold = 0.001;

    private static Stat Of(long id)
    {
        if (!Stats.TryGetValue(id, out var stat))
            Stats[id] = stat = new Stat();
        return stat;
    }

    [HarmonyPatch(
        typeof(Sandbox.Game.Replication.History.MyPredictedSnapshotSync),
        "UpdatePrediction"
    )]
    [HarmonyPrefix]
    public static void Begin(Sandbox.Game.Replication.History.MyPredictedSnapshotSync __instance) =>
        current = __instance;

    [HarmonyPatch(
        typeof(Sandbox.Game.Replication.History.MyPredictedSnapshotSync),
        "UpdatePrediction"
    )]
    [HarmonyPostfix]
    public static void End() => current = null;

    [HarmonyPatch(typeof(MyMovingAverage), nameof(MyMovingAverage.Enqueue))]
    [HarmonyPostfix]
    public static void Correction(MyMovingAverage __instance, float value)
    {
        var sync = current;
        if (sync == null || !ReferenceEquals(sync.AverageCorrection, __instance))
            return;
        var stat = Of(((MyEntity)EntityField.GetValue(sync)).EntityId);
        stat.Frames++;
        if (value > Threshold)
            stat.Corrected++;
        stat.Sum += value;
        stat.Max = Math.Max(stat.Max, value);
    }

    [HarmonyPatch(
        typeof(Sandbox.Game.Replication.History.MySnapshotCache),
        nameof(Sandbox.Game.Replication.History.MySnapshotCache.Add)
    )]
    [HarmonyPostfix]
    public static void Cached(MyEntity entity, bool reset)
    {
        if (reset && entity != null)
            Of(entity.EntityId).Resets++;
    }

    public static void Clear() => Stats.Clear();

    /// The corrections of all grids since the last Clear
    public static string ReportGrids()
    {
        var grids = Stats
            .Where(kv =>
                MyEntities.GetEntityById(kv.Key) is MyCubeGrid || !MyEntities.EntityExists(kv.Key)
            )
            .Select(kv => kv.Value)
            .ToList();
        var frames = grids.Sum(g => g.Frames);
        if (frames == 0)
            return "grid corrections none";
        var corrected = grids.Sum(g => g.Corrected);
        return $"grid corrections {corrected}/{frames} frames of {grids.Count} entities ({corrected / (frames / 3600.0):F0}/min) sum {grids.Sum(g => g.Sum):F3} m max {grids.Max(g => g.Max):F3} m resets {grids.Sum(g => g.Resets)}";
    }

    /// The corrections of an entity since the last Clear, per minute of predicted frames
    public static string Report(MyEntity e)
    {
        if (e == null || !Stats.TryGetValue(e.EntityId, out var s) || s.Frames == 0)
            return "corrections none";
        var minutes = s.Frames / 3600.0;
        return $"corrections {s.Corrected}/{s.Frames} frames ({s.Corrected / minutes:F0}/min) sum {s.Sum:F3} m max {s.Max:F3} m resets {s.Resets}";
    }
}

// The server's snapshots of an interpolated grid as a client receives them (step 8): how
// many arrived, the last one's server time and speed, and the client time the grid is
// shown at (MyAnimatedSnapshotSync shows the history 64 ms behind it).
[HarmonyPatch(typeof(Sandbox.Game.Replication.History.MyAnimatedSnapshotSync))]
public static class SnapshotTrace
{
    public static long EntityId;
    public static int Reads,
        AllReads;
    public static double ServerMs,
        ServerSpeed,
        ClientMs;
    private static readonly System.Reflection.FieldInfo EntityField = AccessTools.Field(
        typeof(Sandbox.Game.Replication.History.MyAnimatedSnapshotSync),
        "m_entity"
    );

    private static bool Traced(object sync) =>
        EntityId != 0 && ((MyEntity)EntityField.GetValue(sync)).EntityId == EntityId;

    [HarmonyPatch(nameof(Sandbox.Game.Replication.History.MyAnimatedSnapshotSync.Read))]
    [HarmonyPostfix]
    public static void Read(
        Sandbox.Game.Replication.History.MyAnimatedSnapshotSync __instance,
        ref Sandbox.Game.Replication.History.MySnapshot item,
        VRage.Library.Utils.MyTimeSpan timeStamp
    )
    {
        AllReads++;
        if (!Traced(__instance))
            return;
        Reads++;
        ServerMs = timeStamp.Milliseconds;
        ServerSpeed = item.LinearVelocity.Length();
    }

    [HarmonyPatch(nameof(Sandbox.Game.Replication.History.MyAnimatedSnapshotSync.Update))]
    [HarmonyPostfix]
    public static void Update(
        Sandbox.Game.Replication.History.MyAnimatedSnapshotSync __instance,
        VRage.Library.Utils.MyTimeSpan clientTimestamp
    )
    {
        if (Traced(__instance))
            ClientMs = clientTimestamp.Milliseconds;
    }
}

// RAPIER_PROBE_WAKE_STACKS=<n>: logs the stack of the first n Activate calls on a sleeping
// grid body a minute or more into the session, to find what keeps waking grids that Havok
// leaves asleep (step 8)
[HarmonyPatch(typeof(Havok.HkEntity), nameof(Havok.HkEntity.Activate))]
public static class WakeStacks
{
    private static int left = int.TryParse(
        Environment.GetEnvironmentVariable("RAPIER_PROBE_WAKE_STACKS"),
        out var n
    )
        ? n
        : 0;

    public static void Prefix(Havok.HkEntity __instance)
    {
        if (left <= 0 || __instance is not Havok.HkRigidBody rb || rb.IsActive)
            return;
        // Not the wakes while the world loads
        if (MySession.Static == null || MySession.Static.ElapsedPlayTime.TotalSeconds < 60)
            return;
        if (rb.UserObject is not Sandbox.Engine.Physics.MyPhysicsBody { Entity: MyCubeGrid g })
            return;
        left--;
        Plugin.Log($"wake {g.DisplayName}:\n{Environment.StackTrace}");
    }
}

// The player's input handler calls MoveAndRotate every frame with no input, which would
// cancel a scenario's movement, so a scenario's movement replaces the input.
[HarmonyPatch(typeof(MyCharacter), nameof(MyCharacter.MoveAndRotate))]
public static class MovePatch
{
    public static Vector3? Forced;

    public static void Prefix(ref Vector3 moveIndicator)
    {
        if (Forced is Vector3 m)
            moveIndicator = m;
    }
}

// The same for a cockpit the client sits in (mp_drive)
[HarmonyPatch(
    typeof(MyShipController),
    nameof(MyShipController.MoveAndRotate),
    new[] { typeof(Vector3), typeof(Vector2), typeof(float) }
)]
public static class ShipMovePatch
{
    public static Vector3? Forced;

    public static void Prefix(ref Vector3 moveIndicator)
    {
        if (Forced is Vector3 m)
            moveIndicator = m;
    }
}

public abstract class Scenario
{
    public string Name;
    protected MyPlanet Planet;
    protected Vector3D Surface,
        Up,
        Tangent;
    protected double Start;
    protected readonly List<MyCubeGrid> Grids = new();
    protected virtual double Duration => 15;
    private double nextRow;
    private Vector3D startPos;
    private double lastHeight,
        lastSpeed;

    public void Begin(int index)
    {
        var station = MyEntities
            .GetEntities()
            .OfType<MyCubeGrid>()
            .Where(g => g.IsStatic)
            .OrderByDescending(g => g.BlocksCount)
            .FirstOrDefault();
        var reference =
            station?.PositionComp.GetPosition()
            ?? MySession.Static.LocalCharacter.PositionComp.GetPosition();
        // The planet the station stands on; GetPlanets' order depends on the parallel world load
        Planet = MyPlanets
            .GetPlanets()
            .OrderBy(pl =>
                Vector3D.Distance(pl.PositionComp.GetPosition(), reference) - pl.AverageRadius
            )
            .First();
        var center = Planet.PositionComp.GetPosition();
        var up = Vector3D.Normalize(reference - center);
        var tangent = Vector3D.Normalize(
            Vector3D.Cross(up, Vector3D.CalculatePerpendicularVector(up))
        );
        var p = reference + tangent * (100 + 80 * index);
        Surface = Planet.GetClosestSurfacePointGlobal(ref p);
        Up = Vector3D.Normalize(Surface - center);
        Tangent = Vector3D.Normalize(Vector3D.Reject(tangent, Up));
        Start = Plugin.Now;
        Setup();
        Plugin.Log($"{Name}: planet {Planet.StorageName} at {Surface}");
        startPos = Tracked != null ? Pos(Tracked) : Surface;
        initialBlocks = Grids.Count > 0 ? Grids[0].BlocksCount : 0;
    }

    protected void ResetStart(Vector3D p) => startPos = p;

    /// The normal of a ramp tilted by `deg`, going down towards Tangent
    protected Vector3D RampUp(double deg)
    {
        var a = deg * Math.PI / 180;
        return Up * Math.Cos(a) + Tangent * Math.Sin(a);
    }

    /// Down the ramp, along its surface
    protected Vector3D RampDown(double deg)
    {
        var a = deg * Math.PI / 180;
        return Tangent * Math.Cos(a) - Up * Math.Sin(a);
    }

    /// The entity whose motion goes to probe.tsv
    protected virtual MyEntity Tracked => Grids[0];

    protected virtual Vector3D Pos(MyEntity e) =>
        e.Physics?.CenterOfMassWorld ?? e.PositionComp.GetPosition();

    protected abstract void Setup();

    /// Height of the tracked entity's center of mass above the reference
    protected virtual double Height(MyEntity g)
    {
        var c = Pos(g);
        var s = Planet.GetClosestSurfacePointGlobal(ref c);
        return Vector3D.Dot(c - s, Vector3D.Normalize(c - Planet.PositionComp.GetPosition()));
    }

    protected virtual void Step(double t) { }

    /// Whether the scenario is over at `t`
    public virtual bool Done(double t) => t >= Duration;

    public bool Tick()
    {
        var t = Plugin.Now - Start;
        Step(t);
        var g = Tracked;
        if (g?.Physics != null && t >= nextRow)
        {
            nextRow += 0.1;
            lastHeight = Height(g);
            lastSpeed = g.Physics.LinearVelocity.Length();
            var moved = Vector3D.Reject(Pos(g) - startPos, Up).Length();
            Plugin.Row(
                $"{Name}\t{t:F2}\t{lastHeight:F3}\t{lastSpeed:F3}\t{g.Physics.AngularVelocity.Length():F3}\t{moved:F3}"
            );
        }
        return !Done(t);
    }

    public virtual string Summary()
    {
        var g = Grids[0];
        var blocks = g.GetBlocks();
        var integrity =
            blocks.Sum(b => b.Integrity) / Math.Max(1f, blocks.Sum(b => b.MaxIntegrity));
        var deformed = blocks.Count(b => b.HasDeformation);
        return $"height {lastHeight:F3} speed {lastSpeed:F3} blocks {blocks.Count}/{initialBlocks} integrity {integrity:P1} deformed {deformed}";
    }

    private int initialBlocks;

    public virtual void Cleanup()
    {
        foreach (var g in Grids)
            g.Close();
    }

    /// A static 3x1x3 large armor floor with a battery at its corner and `blocks` on top
    /// (Min y = 1), 2.5 m above the spot, facing Tangent x Up
    protected MyCubeGrid StaticBase(params MyObjectBuilder_CubeBlock[] blocks)
    {
        var ob = new MyObjectBuilder_CubeGrid
        {
            GridSizeEnum = MyCubeSize.Large,
            IsStatic = true,
            PersistentFlags =
                MyPersistentEntityFlags2.InScene | MyPersistentEntityFlags2.CastShadows,
            DisplayName = "Probe" + Name,
        };
        for (var x = -1; x <= 1; x++)
        for (var z = -1; z <= 1; z++)
            ob.CubeBlocks.Add(
                new MyObjectBuilder_CubeBlock
                {
                    SubtypeName = "LargeBlockArmorBlock",
                    Min = new SerializableVector3I(x, 0, z),
                }
            );
        ob.CubeBlocks.Add(
            new MyObjectBuilder_BatteryBlock
            {
                SubtypeName = "LargeBlockBatteryBlock",
                Min = new SerializableVector3I(1, 1, 1),
                CurrentStoredPower = 3f,
                Enabled = true,
            }
        );
        ob.CubeBlocks.AddRange(blocks);
        var forward = Vector3D.Cross(Tangent, Up);
        ob.PositionAndOrientation = new MyPositionAndOrientation(Surface + Up * 2.5, forward, Up);
        MyAPIGateway.Entities.RemapObjectBuilder(ob);
        var grid = (MyCubeGrid)MyEntities.CreateFromObjectBuilderAndAdd(ob, false);
        Grids.Add(grid);
        return grid;
    }

    /// Creates the head of a piston or rotor, as building the block in game does
    protected static void AttachTop(MyMechanicalConnectionBlockBase block) =>
        AccessTools
            .Method(typeof(MyMechanicalConnectionBlockBase), "CreateTopPartAndAttach")
            .Invoke(
                block,
                new object[]
                {
                    MySession.Static.LocalPlayerId,
                    MyMechanicalConnectionBlockBase.MyTopBlockSize.Normal,
                    true,
                }
            );

    /// A grid of light armor cubes, nx * ny * nz blocks, with its center at `center`
    protected MyCubeGrid Grid(
        MyCubeSize size,
        int nx,
        int ny,
        int nz,
        Vector3D center,
        Vector3 velocity = default,
        bool isStatic = false,
        double tiltDeg = 0
    )
    {
        var edge = size == MyCubeSize.Large ? 2.5 : 0.5;
        var subtype = size == MyCubeSize.Large ? "LargeBlockArmorBlock" : "SmallBlockArmorBlock";
        var ob = new MyObjectBuilder_CubeGrid
        {
            GridSizeEnum = size,
            IsStatic = isStatic,
            PersistentFlags =
                MyPersistentEntityFlags2.InScene | MyPersistentEntityFlags2.CastShadows,
            DisplayName = "Probe" + Name,
        };
        for (var x = 0; x < nx; x++)
        for (var y = 0; y < ny; y++)
        for (var z = 0; z < nz; z++)
            ob.CubeBlocks.Add(
                new MyObjectBuilder_CubeBlock
                {
                    SubtypeName = subtype,
                    Min = new SerializableVector3I(x, y, z),
                }
            );
        var forward = Vector3D.Cross(Tangent, Up);
        var up = RampUp(tiltDeg);
        var m = MatrixD.CreateWorld(Vector3D.Zero, forward, up);
        var offset = new Vector3D((nx - 1) * edge / 2, (ny - 1) * edge / 2, (nz - 1) * edge / 2);
        var origin = center - Vector3D.TransformNormal(offset, m);
        ob.PositionAndOrientation = new MyPositionAndOrientation(origin, forward, up);
        ob.LinearVelocity = velocity;
        MyAPIGateway.Entities.RemapObjectBuilder(ob);
        var grid = (MyCubeGrid)MyEntities.CreateFromObjectBuilderAndAdd(ob, false);
        Grids.Add(grid);
        return grid;
    }
}

public static class Scenarios
{
    public static Scenario Create(string name) =>
        name switch
        {
            "drop_small" => new Drop(MyCubeSize.Small, 3, 3, 3, 5),
            "drop_large" => new Drop(MyCubeSize.Large, 3, 2, 3, 5),
            "rest_small" => new Drop(MyCubeSize.Small, 3, 3, 3, 0.3),
            "slide_large" => new Slide(),
            "drill" => new Drill(),
            "asteroid" => new Asteroid(),
            "crash_small" => new Drop(MyCubeSize.Small, 4, 4, 4, 40),
            "crash_large" => new Drop(MyCubeSize.Large, 3, 3, 3, 40),
            "throw_small" => new Throw(),
            "char_walk" => new CharWalk(),
            "char_platform" => new CharPlatform(),
            "char_jetpack" => new CharJetpack(),
            "slide_small" => new SlideSmall(),
            "grid_slide" => new GridSlide(),
            "char_ramp" => new CharRamp(),
            "char_die" => new CharDie(),
            "wake" => new Wake(),
            _ when name.StartsWith("rover_park") => new Rover("rover_0.6_60", park: true)
            {
                cockpit = name.Contains("_seat"),
                init = !name.Contains("_noinit"),
            },
            _ when name.StartsWith("rover") => new Rover(name),
            "mp_rover" => new Rover("rover_0.6_60", seat: true),
            "piston" => new Piston(),
            "door" => new Door(),
            "sensor" => new Sensor(),
            "warhead" => new Warhead(),
            "char_seat" => new CharSeat(),
            "char_ladder" => new CharLadder(),
            "mp_drive" => new Drive(),
            "respawnrover" => new Rover(name, "RespawnRover"),
            "rotor" => new Rotor(),
            "connector" => new Couple("Connector"),
            "rays" => new Rays(),
            "bump" => new Bump(),
            _ when name.StartsWith("watch_") => new Watch(double.Parse(name.Substring(6))),
            _ when name.StartsWith("lifters") || name.StartsWith("pile") || name == "bigship" =>
                new Load(name),
            "merge" => new Couple("LargeShipMergeBlock"),
            _ when name.StartsWith("in_") => new Inside(name),
            _ when name.StartsWith("ramp") => new Ramp(double.Parse(name.Substring(4))),
            _ => null,
        };

    private class Drop : Scenario
    {
        private readonly MyCubeSize size;
        private readonly int nx,
            ny,
            nz;
        private readonly double drop;

        public Drop(MyCubeSize size, int nx, int ny, int nz, double drop)
        {
            (this.size, this.nx, this.ny, this.nz, this.drop) = (size, nx, ny, nz, drop);
        }

        protected override void Setup()
        {
            var half = ny * (size == MyCubeSize.Large ? 2.5 : 0.5) / 2;
            Grid(size, nx, ny, nz, Surface + Up * (half + drop + 1));
        }
    }

    // in_<kind>_<part|full>_<planet|rock>: an entity spawned partly (its center a little
    // under the surface, a character's feet 1 m under it) or fully (7 m under it) inside
    // voxels: kind small (3x3x3 small grid), large (2x2x2 large grid), item (floating
    // stone) or char (the local character). On the asteroid the spot is a flat, solid
    // part of its top. Partly inside must come out; fully inside is lost. Logs the start,
    // lowest and end height of the entity's center, and when its center got out.
    private class Inside : Scenario
    {
        private readonly string kind;
        private readonly bool full,
            rock;
        private MyVoxelMap asteroid;
        private Vector3D surface;
        private MyEntity item;
        private bool placed;
        private double startHeight = double.NaN,
            minHeight = double.MaxValue,
            outAt = double.NaN;
        protected override double Duration => 12;

        public Inside(string name)
        {
            var parts = name.Split('_');
            (kind, full, rock) = (parts[1], parts[2] == "full", parts[3] == "rock");
        }

        protected override MyEntity Tracked =>
            kind switch
            {
                "char" => MySession.Static.LocalCharacter,
                "item" => item,
                _ => Grids.Count > 0 ? Grids[0] : null,
            };

        protected override Vector3D Pos(MyEntity e) => e?.PositionComp.WorldAABB.Center ?? surface;

        protected override double Height(MyEntity g) => Vector3D.Dot(Pos(g) - surface, Up);

        private bool InAsteroid(Vector3D p)
        {
            var m = MatrixD.Identity;
            var box = new BoundingBoxD(p - 0.01, p + 0.01);
            return asteroid.IsAnyAabbCornerInside(ref m, box);
        }

        /// The asteroid's topmost surface on a vertical line: scanned down from above (a
        /// bisection could stop at a cave ceiling), then refined by bisection
        private double TopOf(Vector3D center)
        {
            double hi = 100;
            while (hi > -100 && !InAsteroid(center + Up * (hi - 1)))
                hi -= 1;
            double lo = hi - 1;
            for (var i = 0; i < 20; i++)
            {
                var mid = (lo + hi) / 2;
                if (InAsteroid(center + Up * mid))
                    lo = mid;
                else
                    hi = mid;
            }
            return lo;
        }

        /// A spot on the asteroid's top that is flat within 0.5 m over 4 m and solid
        /// down to 10 m, the one nearest to the line through its center
        private Vector3D RockSurface(Vector3D center)
        {
            var side = Vector3D.Cross(Up, Tangent);
            var m = MatrixD.Identity;
            for (var r = 0; r <= 32; r += 4)
            for (var i = -r; i <= r; i += 4)
            for (var j = -r; j <= r; j += 4)
            {
                if (Math.Max(Math.Abs(i), Math.Abs(j)) != r)
                    continue;
                var line = center + Tangent * i + side * j;
                var h = TopOf(line);
                if (h < 0)
                    continue;
                var flat = true;
                foreach (var d in new[] { Tangent, -Tangent, side, -side })
                    flat &= Math.Abs(TopOf(line + d * 2) - h) < 0.5;
                var deep = line + Up * (h - 7);
                var box = new BoundingBoxD(deep - 3, deep + 3);
                if (flat && asteroid.AreAllAabbCornersInside(ref m, box))
                    return line + Up * h;
            }
            Plugin.Log($"{Name}: no flat solid spot on the asteroid, using its top");
            return center + Up * TopOf(center);
        }

        /// The tracked entity's center is inside voxel content
        private bool InVoxel(MyEntity e)
        {
            MyVoxelBase voxel = rock ? asteroid : Planet;
            var p = Pos(e);
            var box = new BoundingBoxD(p - 0.01, p + 0.01);
            var m = MatrixD.Identity;
            return voxel.IsAnyAabbCornerInside(ref m, box);
        }

        /// How deep the entity's center (a character's feet) goes under the surface
        private double Depth =>
            full ? 7
            : kind == "char" ? 1
            : 0.3;

        protected override void Setup()
        {
            surface = Surface;
            if (rock)
            {
                var storage = MyStorageBase.LoadFromFile(
                    MyWorldGenerator.GetVoxelPrefabPath("Asteroid128-001")
                );
                var center = Surface + Up * 300;
                asteroid = MyWorldGenerator.AddVoxelMap(
                    "RapierProbeInside",
                    storage,
                    center - (Vector3D)(storage.Size * 0.5f)
                );
                surface = RockSurface(center);
                Plugin.Log(
                    $"{Name}: asteroid spot {Vector3D.Dot(surface - center, Up):F2} m above its center, {Vector3D.Reject(surface - center, Up).Length():F1} m to the side"
                );
            }
            var at = surface - Up * Depth;
            switch (kind)
            {
                case "small":
                    Grid(MyCubeSize.Small, 3, 3, 3, at);
                    break;
                case "large":
                    Grid(MyCubeSize.Large, 2, 2, 2, at);
                    break;
                case "item":
                    // 2 t of stone is a pile of about 1 m; the game removes an item fully
                    // inside voxels, so a partly inside one has its center 0.3 m down
                    var stone = new MyObjectBuilder_Ore { SubtypeName = "Stone" };
                    MyFloatingObjects.Spawn(
                        new MyPhysicalInventoryItem(2000, stone),
                        at,
                        Tangent,
                        Up,
                        null,
                        e => item = e
                    );
                    break;
                case "char":
                    if (MySession.Static.ControlledEntity is MyShipController seat)
                        seat.Use();
                    break;
            }
        }

        protected override void Step(double t)
        {
            if (kind == "char" && !placed && t > 0.3 && !MySession.Static.LocalCharacter.IsSitting)
            {
                placed = true;
                var at = surface - Up * Depth;
                var c = MySession.Static.LocalCharacter;
                c.JetpackComp?.TurnOnJetpack(false);
                ((VRage.ModAPI.IMyEntity)c).SetWorldMatrix(MatrixD.CreateWorld(at, Tangent, Up));
                // A character lost in an earlier scenario is still falling
                if (c.Physics != null)
                    c.Physics.LinearVelocity = Vector3.Zero;
                ResetStart(at);
                return;
            }
            var e = Tracked;
            if (e == null || e.MarkedForClose || (kind == "char" && !placed))
                return;
            var h = Height(e);
            if (double.IsNaN(startHeight))
                startHeight = h;
            minHeight = Math.Min(minHeight, h);
            if (double.IsNaN(outAt) && !InVoxel(e))
                outAt = t;
        }

        public override string Summary() =>
            (
                Tracked == null || Tracked.MarkedForClose || Tracked.Closed
                    ? "removed"
                    : $"height {Height(Tracked):F3} speed {Tracked.Physics?.LinearVelocity.Length() ?? -1:F3} inside {InVoxel(Tracked)}"
            )
            + $" start {startHeight:F3} lowest {minHeight:F3} out at {(double.IsNaN(outAt) ? "never" : $"{outAt:F2} s")}";

        public override void Cleanup()
        {
            base.Cleanup();
            item?.Close();
            asteroid?.Close();
        }
    }

    // A large grid rover: a 3x1x5 armor chassis with a battery and four 1x1 suspensions
    // with their wheels, set down on the terrain. It settles (4 s), drives forward (6 s),
    // turns while driving (4 s), then brakes (4 s), through the grid's wheel system as a
    // cockpit would. Logs the speed, the distance and the heading at each
    // phase change.
    // rover_<power>_<speed limit in km/h>[_<friction>] sets the suspensions' power (0 to
    // 1, default 0.6), speed limit (default 180) and friction (0 to 1, default 0.5).
    private class Rover : Scenario
    {
        private readonly float power = 0.6f,
            speedLimit = 180,
            friction = 0.5f;

        /// A prefab to spawn instead of the built rover (its own power and settings)
        private readonly string prefab;
        private readonly List<MyCubeGrid> spawned = new();
        private bool ready;

        /// mp_rover (multiplayer rig, on the server): the rover gets a seat for the client's
        /// character, which drives it (mp_drive); the server only seats it
        private readonly bool seat;
        private bool seated;

        /// rover_park: the rover is left parked, unbraked, for 30 s; the summary says how
        /// far it rolled and when it fell asleep (Havok's stops and sleeps)
        private readonly bool park;
        private double sleptAt = -1,
            nextAxle;

        /// A cockpit seat on the chassis (mp_rover, rover_park_seat), and the suspensions'
        /// InitControl, which mp_rover skips (rover_park_noinit doesn't call it either)
        public bool cockpit,
            init = true;

        public Rover(string name, string prefab = null, bool seat = false, bool park = false)
        {
            this.prefab = prefab;
            this.seat = seat;
            this.park = park;
            cockpit = seat;
            var parts = name.Split('_');
            if (parts.Length >= 3)
                (power, speedLimit) = (float.Parse(parts[1]), float.Parse(parts[2]));
            if (parts.Length >= 4)
                friction = float.Parse(parts[3]);
        }

        protected override double Duration =>
            seat ? 60
            : park ? 30
            : 18;
        private string phase = "";
        private Vector3D forward,
            spot;

        protected override MyEntity Tracked => Grids.Count > 0 ? Grids[0] : null;

        protected override Vector3D Pos(MyEntity e) => e == null ? spot : base.Pos(e);

        protected override void Setup()
        {
            // RAPIER_PROBE_AXLE_FRICTION: every suspension's axle friction torque, through the
            // game's own override (MyMotorSuspension.Update applies it each frame)
            if (
                double.TryParse(
                    Environment.GetEnvironmentVariable("RAPIER_PROBE_AXLE_FRICTION"),
                    System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture,
                    out var axle
                )
            )
                (
                    Sandbox.Engine.Physics.MyPhysicsConfig.OverrideWheelAxleFriction,
                    Sandbox.Engine.Physics.MyPhysicsConfig.WheelAxleFriction
                ) = (true, (float)axle);
            forward = Vector3D.Cross(Tangent, Up);
            spot = FlatSpot();
            if (prefab != null)
            {
                var callbacks = new Stack<Action>();
                callbacks.Push(() => ready = true);
                MyPrefabManager.Static.SpawnPrefab(
                    spawned,
                    prefab,
                    spot + Up * 3,
                    forward,
                    Up,
                    callbacks: callbacks
                );
                return;
            }
            ready = true;
            var ob = new MyObjectBuilder_CubeGrid
            {
                GridSizeEnum = MyCubeSize.Large,
                PersistentFlags =
                    MyPersistentEntityFlags2.InScene | MyPersistentEntityFlags2.CastShadows,
                DisplayName = "Probe" + Name,
            };
            for (var x = -1; x <= 1; x++)
            for (var z = -2; z <= 2; z++)
                ob.CubeBlocks.Add(
                    new MyObjectBuilder_CubeBlock
                    {
                        SubtypeName = "LargeBlockArmorBlock",
                        Min = new SerializableVector3I(x, 0, z),
                    }
                );
            ob.CubeBlocks.Add(
                new MyObjectBuilder_BatteryBlock
                {
                    SubtypeName = "LargeBlockBatteryBlock",
                    Min = new SerializableVector3I(0, 1, 0),
                    CurrentStoredPower = 3f,
                    Enabled = true,
                }
            );
            if (cockpit)
                ob.CubeBlocks.Add(
                    new MyObjectBuilder_Cockpit
                    {
                        SubtypeName = "LargeBlockCockpitSeat",
                        Min = new SerializableVector3I(0, 1, -1),
                    }
                );
            // A suspension's Up is its axle, its Forward the suspension travel
            foreach (var side in new[] { -1, 1 })
            foreach (var z in new[] { -2, 2 })
                ob.CubeBlocks.Add(
                    new MyObjectBuilder_MotorSuspension
                    {
                        SubtypeName = "Suspension1x1",
                        Min = new SerializableVector3I(side > 0 ? 2 : -3, 0, z),
                        BlockOrientation = new SerializableBlockOrientation(
                            Base6Directions.Direction.Down,
                            side > 0
                                ? Base6Directions.Direction.Right
                                : Base6Directions.Direction.Left
                        ),
                        Enabled = true,
                        // Along the suspension's Forward (down): the wheels reach 1 m
                        // below the chassis center, so it rides on them
                        Height = 1f,
                        Power = power,
                        PowerNew = power,
                        SpeedLimit = speedLimit,
                        FrictionNew = friction,
                    }
                );
            // The wheels hang 0.46 m above the chassis center (the suspensions' default
            // height) and 10.8 m to its sides, 5 m forward and back; they collide as spheres
            // of 1.1 m. RAPIER_PROBE_ROVER_LIFT (m, default 1.5) spawns the chassis that high
            // above the spot: at spot 52 the default leaves a wheel 0.49 m inside the terrain
            var lift = double.TryParse(
                Environment.GetEnvironmentVariable("RAPIER_PROBE_ROVER_LIFT"),
                System.Globalization.NumberStyles.Float,
                System.Globalization.CultureInfo.InvariantCulture,
                out var l
            )
                ? l
                : 1.5;
            ob.PositionAndOrientation = new MyPositionAndOrientation(spot + Up * lift, forward, Up);
            MyAPIGateway.Entities.RemapObjectBuilder(ob);
            var grid = (MyCubeGrid)MyEntities.CreateFromObjectBuilderAndAdd(ob, false);
            Grids.Add(grid);
            // The server validates the client's use of the seat by ownership: the rover is
            // the playing client's
            var player = seat
                ? Sandbox.Game.Multiplayer.Sync.Players.GetOnlinePlayers().FirstOrDefault()
                : null;
            if (player != null)
                grid.ChangeGridOwnership(player.Identity.IdentityId, MyOwnershipShareModeEnum.All);
            var attach = AccessTools.Method(
                typeof(MyMechanicalConnectionBlockBase),
                "CreateTopPartAndAttach"
            );
            foreach (var s in grid.GetFatBlocks().OfType<MyMotorSuspension>())
                attach.Invoke(
                    s,
                    new object[]
                    {
                        MySession.Static.LocalPlayerId,
                        MyMechanicalConnectionBlockBase.MyTopBlockSize.Normal,
                        true,
                    }
                );
        }

        /// The terrain height (along Up, relative to the spot) under a point
        private double Ground(Vector3D p)
        {
            var q = p + Up * 50;
            return Vector3D.Dot(Planet.GetClosestSurfacePointGlobal(ref q) - Surface, Up);
        }

        /// The point nearest to the spot where the terrain under the chassis and the four
        /// wheels is level within 1 m, at the terrain's highest point there
        private Vector3D FlatSpot()
        {
            for (var r = 0; r <= 400; r += 20)
            for (var i = -r; i <= r; i += 20)
            for (var j = -r; j <= r; j += 20)
            {
                if (Math.Max(Math.Abs(i), Math.Abs(j)) != r)
                    continue;
                var c = Surface + Tangent * i + forward * j;
                var heights = new[] { Ground(c) };
                var side = Vector3D.Cross(forward, Up);
                heights = heights
                    .Concat(
                        from x in new[] { -10.8, 10.8 }
                        from z in new[] { -5.0, 5.0 }
                        select Ground(c + side * x + forward * z)
                    )
                    .ToArray();
                if (heights.Max() - heights.Min() < 1)
                {
                    Plugin.Log(
                        $"{Name}: flat spot {i} m along, {j} m across, level within {heights.Max() - heights.Min():F2} m"
                    );
                    return c + Up * (heights.Max() - Vector3D.Dot(c - Surface, Up));
                }
            }
            Plugin.Log($"{Name}: no flat spot, using the scenario's");
            return Surface;
        }

        private static readonly System.Reflection.PropertyInfo ShouldBrake = AccessTools.Property(
            typeof(MyMotorSuspension),
            "ShouldBrake"
        );

        private void Phase(string name, double t)
        {
            if (phase == name)
                return;
            foreach (var s in Grids[0].GetFatBlocks().OfType<MyMotorSuspension>())
                Plugin.Log(
                    $"{Name} t {t:F2}: wheel spin {s.TopGrid?.Physics?.AngularVelocity.Length() ?? -1:F2} mass {s.TopGrid?.Physics?.Mass ?? -1:F0} friction {s.TopGrid?.Physics?.RigidBody?.Friction ?? -1:F2} speed {s.TopGrid?.Physics?.LinearVelocity.Length() ?? -1:F2} propulsion {s.Propulsion} power {s.Power:F2} brake {ShouldBrake.GetValue(s)} wheel system {Grids[0].GridSystems.WheelSystem.AngularVelocity}"
                );
            phase = name;
            var g = Grids[0];
            var heading = Vector3D.Dot(g.WorldMatrix.Forward, forward);
            var side = Vector3D.Dot(g.WorldMatrix.Forward, Tangent);
            var yaw = Math.Atan2(side, heading) * 180 / Math.PI;
            var suspensions = g.GetFatBlocks().OfType<MyMotorSuspension>().ToList();
            var wheels = suspensions.Count(s => s.TopGrid != null);
            var working = suspensions.Count(s => s.IsWorking);
            var battery = g.GetFatBlocks()
                .OfType<Sandbox.Game.Entities.MyBatteryBlock>()
                .FirstOrDefault();
            Plugin.Log(
                $"{Name} t {t:F2} {name}: up {Vector3D.Dot(g.WorldMatrix.Up, Up):F2} speed {g.Physics?.LinearVelocity.Length() ?? -1:F3} moved {Vector3D.Reject(g.PositionComp.GetPosition() - spot, Up).Length():F2} yaw {yaw:F1} height {Height(g):F3} wheels {wheels} working {working} battery {battery?.IsWorking} {battery?.CurrentStoredPower:F2}"
            );
        }

        /// rover_park with RAPIER_PROBE_PARK_DETAIL=1: the chassis velocity along its
        /// Forward and Right, its yaw rate, the downhill slope along Forward and Right, and
        /// per wheel its spin against the chassis, its velocity along Forward and Right and
        /// how high its center of mass is above the terrain
        private string ParkDetail()
        {
            var g = Grids[0];
            var m = g.WorldMatrix;
            Vector3D v = g.Physics.LinearVelocity;
            Vector3D w = g.Physics.AngularVelocity;
            var c = m.Translation;
            double Slope(Vector3D dir) =>
                Math.Atan2(Ground(c - dir * 5) - Ground(c + dir * 5), 10) * 180 / Math.PI;
            var wheels = g.GetFatBlocks()
                .OfType<MyMotorSuspension>()
                .Select(s =>
                {
                    var p = s.TopGrid?.Physics;
                    if (p == null)
                        return "none";
                    var rel = Vector3D.Dot((Vector3D)p.AngularVelocity - w, s.WorldMatrix.Up);
                    Vector3D pv = p.LinearVelocity;
                    var com = p.CenterOfMassWorld;
                    var clearance = Vector3D.Dot(com - Surface, Up) - Ground(com);
                    // The wheel's spin against the chassis in chassis axes, and its steering
                    var wr = Vector3D.TransformNormal(
                        (Vector3D)p.AngularVelocity - w,
                        MatrixD.Transpose(m)
                    );
                    return $"{rel:F3}/{Vector3D.Dot(pv, m.Forward):F3}/{Vector3D.Dot(pv, m.Right):F3}/{clearance:F2} w({wr.X:F3},{wr.Y:F3},{wr.Z:F3}) steer {s.SteerAngle:F3} axle {Vector3D.Dot(s.TopGrid.WorldMatrix.Up, s.WorldMatrix.Up):F4}/{Vector3D.Dot(s.TopGrid.WorldMatrix.Forward, m.Up):F3}";
                });
            var wheel = g.GetFatBlocks()
                .OfType<MyMotorSuspension>()
                .First()
                .TopGrid?.Physics?.RigidBody;
            return $"damping chassis {g.Physics.RigidBody.LinearDamping:F3}/{g.Physics.RigidBody.AngularDamping:F3} wheel {wheel?.LinearDamping:F3}/{wheel?.AngularDamping:F3} inertia {wheel?.InertiaTensor.M11:F0}/{wheel?.InertiaTensor.M22:F0}/{wheel?.InertiaTensor.M33:F0} mass {g.Physics.Mass:F0} v fwd {Vector3D.Dot(v, m.Forward):F3} right {Vector3D.Dot(v, m.Right):F3} up {Vector3D.Dot(v, m.Up):F3} yaw rate {Vector3D.Dot(w, m.Up):F4} downhill fwd {Slope(m.Forward):F2} right {Slope(m.Right):F2} deg, wheels spin/fwd/right/clearance {string.Join(" ", wheels)}";
        }

        private readonly Dictionary<long, Vector3D> firstPos = new();

        /// An awake grid: its speeds, how far it moved since it was first logged and its
        /// locked landing gears
        private string Awake(MyCubeGrid g)
        {
            var pos = g.PositionComp.GetPosition();
            if (!firstPos.TryGetValue(g.EntityId, out var first))
                firstPos[g.EntityId] = first = pos;
            var gears = g.GetFatBlocks()
                .OfType<Sandbox.Game.Entities.Interfaces.IMyLandingGear>()
                .Count(l => l.LockMode == SpaceEngineers.Game.ModAPI.Ingame.LandingGearMode.Locked);
            return $"{g.DisplayName} v {g.Physics.LinearVelocity.Length():F3} w {g.Physics.AngularVelocity.Length():F4} moved {(pos - first).Length():F3} gears {gears}";
        }

        private bool logged,
            censusStarted;
        private double nextSpin,
            nextActive;

        protected override void Step(double t)
        {
            // The client drives (mp_drive). The server seats it 10 s in, once the client has
            // the rover: a client seated in a grid it hasn't received yet crashed in its HUD,
            // and its own request is refused 15 m away from the seat
            if (seat)
            {
                // Grids Havok puts to sleep but the shim keeps awake: a client extrapolates a
                // parked, awake grid between its snapshots and blends out of that late when
                // it starts to move
                if (t >= nextActive && t < 12)
                {
                    nextActive = t + 2;
                    var active = MyEntities
                        .GetEntities()
                        .OfType<MyCubeGrid>()
                        .Where(g => g.Physics != null && !g.IsStatic && g.Physics.IsActive)
                        .ToList();
                    Plugin.Log(
                        $"{Name} t {t:F0}: {active.Count} awake grids ({string.Join(", ", active.Select(Awake).Take(12))})"
                    );
                }
                if (seated || t < 10)
                    return;
                seated = true;
                var cockpit = Grids[0].GetFatBlocks().OfType<MyCockpit>().First();
                var pilot = Sandbox
                    .Game.Multiplayer.Sync.Players.GetOnlinePlayers()
                    .Select(p => p.Character)
                    .FirstOrDefault(c => c != null && !c.IsDead);
                if (pilot != null && cockpit.Pilot == null)
                    cockpit.AttachPilot(pilot, MyUtils.GetRandomInt(1000000));
                Plugin.Log($"{Name} t {t:F2}: seated {pilot?.DisplayName ?? "nobody"}");
                return;
            }
            if (Grids.Count == 0)
            {
                if (!ready)
                    return;
                // The prefab's grid with the suspensions
                Grids.Add(
                    spawned
                        .OrderByDescending(g =>
                            g.GetFatBlocks().OfType<MyMotorSuspension>().Count()
                        )
                        .First()
                );
                Grids.AddRange(spawned.Where(g => g != Grids[0]));
                // The prefab's frame isn't its grid's: turn the whole rover so the chassis
                // stands upright, facing `forward`, 1 m above the spot
                var main = Grids[0].WorldMatrix;
                var target = MatrixD.CreateWorld(spot + Up * 3, forward, Up);
                var delta = MatrixD.Invert(main) * target;
                foreach (var g in spawned)
                {
                    g.Physics?.ClearSpeed();
                    g.WorldMatrix = g.WorldMatrix * delta;
                }
                Plugin.Log($"{Name}: spawned {spawned.Count} grids at t {t:F2}");
            }
            if (!logged && t > 0.05)
            {
                logged = true;
                ResetStart(Pos(Grids[0]));
                // A cockpit sets each wheel's propulsion and steering direction when a
                // player takes control (MyGridWheelSystem.InitControl); the built rover has
                // none and drives along its grid's Forward
                MyEntity controller =
                    Grids[0]
                        .GetFatBlocks()
                        .OfType<Sandbox.Game.Entities.MyShipController>()
                        .FirstOrDefault()
                    ?? (MyEntity)Grids[0];
                if (init)
                    foreach (var s in Grids[0].GetFatBlocks().OfType<MyMotorSuspension>())
                        s.InitControl(controller);
                var g = Grids[0];
                var inv = g.PositionComp.WorldMatrixNormalizedInv;
                foreach (var s in g.GetFatBlocks().OfType<MyMotorSuspension>())
                {
                    var top = s.TopGrid;
                    Plugin.Log(
                        $"{Name}: suspension at {Vector3D.Transform(s.WorldMatrix.Translation, inv):F2} up {Vector3D.TransformNormal(s.WorldMatrix.Up, inv):F1} wheel {(top == null ? "none" : $"at {Vector3D.Transform(top.PositionComp.WorldAABB.Center, inv):F2} size {top.PositionComp.WorldAABB.Size.Length():F2} height {Height(top):F2}")}"
                    );
                }
                Plugin.Log($"{Name}: chassis height {Height(g):F2}");
            }
            var wheels = Grids[0].GridSystems.WheelSystem;
            if (t >= nextSpin)
            {
                nextSpin += 0.5;
                var w = Grids[0].GetFatBlocks().OfType<MyMotorSuspension>().First().TopGrid;
                var f = Grids[0].WorldMatrix.Forward;
                var yaw =
                    Math.Atan2(Vector3D.Dot(f, Tangent), Vector3D.Dot(f, forward)) * 180 / Math.PI;
                Plugin.Log(
                    $"{Name} t {t:F2} spin {w?.Physics?.AngularVelocity.Length() ?? -1:F2} speed {Grids[0].Physics.LinearVelocity.Length():F2} yaw {yaw:F1}"
                );
            }
            if (park)
            {
                if (
                    !censusStarted
                    && Environment.GetEnvironmentVariable("RAPIER_PROBE_CENSUS") == "1"
                )
                {
                    censusStarted = true;
                    Census.Watched.Add(Grids[0].Physics.RigidBody);
                    foreach (var s in Grids[0].GetFatBlocks().OfType<MyMotorSuspension>())
                    {
                        if (s.TopGrid?.Physics?.RigidBody != null)
                            Census.Watched.Add(s.TopGrid.Physics.RigidBody);
                        var c = AccessTools
                            .Property(typeof(MyMechanicalConnectionBlockBase), "Constraint")
                            .GetValue(s);
                        if (c != null)
                            Census.Watched.Add(c);
                        var d = AccessTools
                            .Field(typeof(MyMotorSuspension), "m_wheelConstraintData")
                            .GetValue(s);
                        if (d != null)
                            Census.Watched.Add(d);
                    }
                }
                if (t >= 10 && Census.Watched.Count > 0)
                {
                    lock (Census.Counts)
                        Plugin.Log(
                            $"{Name} census over {t:F1} s: "
                                + string.Join(
                                    ", ",
                                    Census
                                        .Counts.OrderByDescending(kv => kv.Value)
                                        .Select(kv => $"{kv.Key} {kv.Value}")
                                )
                        );
                    Census.Watched.Clear();
                }
                Phase("park", t);
                if (t >= nextAxle)
                {
                    nextAxle = t + 2;
                    var susp = Grids[0].GetFatBlocks().OfType<MyMotorSuspension>().First();
                    var data = (Havok.HkCustomWheelConstraintData)
                        AccessTools
                            .Field(typeof(MyMotorSuspension), "m_wheelConstraintData")
                            .GetValue(susp);
                    var spin = Vector3D.Dot(
                        (susp.TopGrid?.Physics?.AngularVelocity ?? Vector3.Zero)
                            - Grids[0].Physics.AngularVelocity,
                        susp.WorldMatrix.Up
                    );
                    Plugin.Log(
                        $"{Name} t {t:F0}: speed {Grids[0].Physics.LinearVelocity.Length():F3} axle friction {data?.FrictionEnabled} {data?.MaxFrictionTorque:F0} spin {spin:F3} rad/s brake {Grids[0].GridSystems.WheelSystem.Brake}"
                    );
                    if (Environment.GetEnvironmentVariable("RAPIER_PROBE_PARK_DETAIL") == "1")
                        Plugin.Log($"{Name} t {t:F0}: {ParkDetail()}");
                }
                if (sleptAt < 0 && t > 1 && !Grids[0].Physics.IsActive)
                    sleptAt = t;
                else if (sleptAt >= 0 && Grids[0].Physics.IsActive)
                    sleptAt = -1;
            }
            else if (t < 4)
                Phase("settle", t);
            else if (t < 10)
            {
                Phase("drive", t);
                wheels.Brake = false;
                wheels.AngularVelocity = new Vector3(0, 0, -1);
            }
            else if (t < 14)
            {
                Phase("turn", t);
                wheels.AngularVelocity = new Vector3(1, 0, -1);
            }
            else
            {
                Phase("brake", t);
                wheels.AngularVelocity = Vector3.Zero;
                wheels.Brake = true;
            }
        }

        public override string Summary()
        {
            Phase("end", Plugin.Now - Start);
            return park
                ? $"{base.Summary()} moved {Vector3D.Reject(Pos(Grids[0]) - spot, Up).Length():F2} m asleep {(sleptAt < 0 ? "never" : $"at {sleptAt:F1} s")}"
                : base.Summary();
        }

        public override void Cleanup()
        {
            Sandbox.Engine.Physics.MyPhysicsConfig.OverrideWheelAxleFriction = false;
            foreach (var s in Grids[0].GetFatBlocks().OfType<MyMotorSuspension>())
                s.TopGrid?.Close();
            base.Cleanup();
        }
    }

    // A large piston on a static base: extends at 1 m/s for 5 s, then retracts at 2 m/s
    // for 2 s and stops. Reports the position the block gives, at the top and at the end,
    // and how far its head moved along the piston's axis from the start.
    private class Piston : Scenario
    {
        protected override double Duration => 10;
        private MyPistonBase piston;
        private bool attached;
        private Vector3D headStart;
        private double peak,
            nextLog;

        protected override MyEntity Tracked => piston?.TopGrid ?? (MyEntity)Grids[0];

        protected override void Setup()
        {
            var grid = StaticBase(
                new MyObjectBuilder_PistonBase
                {
                    SubtypeName = "LargePistonBase",
                    Min = new SerializableVector3I(0, 1, 0),
                    Enabled = true,
                }
            );
            piston = grid.GetFatBlocks().OfType<MyPistonBase>().First();
        }

        private double Travel() =>
            Vector3D.Dot(
                piston.TopGrid.PositionComp.GetPosition() - headStart,
                piston.WorldMatrix.Up
            );

        protected override void Step(double t)
        {
            // The block loads the subparts its head is placed by in its first update
            if (piston.TopGrid == null)
            {
                if (!attached && t > 0.2)
                {
                    attached = true;
                    AttachTop(piston);
                }
                return;
            }
            if (headStart == Vector3D.Zero)
                headStart = piston.TopGrid.PositionComp.GetPosition();
            var api = (Sandbox.ModAPI.IMyPistonBase)piston;
            api.Velocity =
                t < 5 ? 1f
                : t < 7 ? -2f
                : 0f;
            if (t < 5)
                peak = api.CurrentPosition;
            if (t >= nextLog)
            {
                nextLog += 1;
                Plugin.Log(
                    $"{Name} t {t:F0}: position {api.CurrentPosition:F3} travel {Travel():F3}"
                );
            }
        }

        public override string Summary() =>
            $"{base.Summary()} peak {peak:F2} position {((Sandbox.ModAPI.IMyPistonBase)piston).CurrentPosition:F2} travel {Travel():F2}";
    }

    // An airtight sliding door on a static base: opens at 1 s, closes at 6 s. Its leaves
    // are subparts with physics bodies the game moves. Reports the open ratio halfway through
    // (at 3.5 s) and the status and ratio at the end.
    private class Door : Scenario
    {
        protected override double Duration => 10;
        private Sandbox.ModAPI.IMyDoor door;
        private double half = -1;

        protected override void Setup()
        {
            var grid = StaticBase(
                new MyObjectBuilder_AirtightSlideDoor
                {
                    SubtypeName = "LargeBlockSlideDoor",
                    Min = new SerializableVector3I(0, 1, 0),
                    Enabled = true,
                }
            );
            door = grid.GetFatBlocks().OfType<Sandbox.ModAPI.IMyDoor>().First();
        }

        protected override void Step(double t)
        {
            var api = door;
            if (t >= 1 && t < 1.1)
                api.OpenDoor();
            if (t >= 3.5 && half < 0)
                half = api.OpenRatio;
            if (t >= 6 && t < 6.1)
                api.CloseDoor();
        }

        public override string Summary() =>
            $"{base.Summary()} half {half:F2} status {door.Status} ratio {door.OpenRatio:F2}";
    }

    // A sensor on a static base, its field 10 m around it, set to see small grids; a
    // small 3x3x3 grid dropped from 20 m above falls through the field onto the base.
    // Reports when the sensor first saw it and how often it switched on and off.
    private class Sensor : Scenario
    {
        protected override double Duration => 8;
        private MySensorBlock sensor;
        private double seen = -1,
            nextLog;
        private int switches;
        private bool last;

        protected override void Setup()
        {
            // The falling grid first: the summary's blocks are Grids[0]'s
            Grid(MyCubeSize.Small, 3, 3, 3, Surface + Up * 22);
            var grid = StaticBase(
                new MyObjectBuilder_SensorBlock
                {
                    SubtypeName = "LargeBlockSensor",
                    Min = new SerializableVector3I(0, 1, 0),
                    Enabled = true,
                    Toolbar = new MyObjectBuilder_Toolbar(),
                }
            );
            sensor = grid.GetFatBlocks().OfType<MySensorBlock>().First();
            var api = (Sandbox.ModAPI.IMySensorBlock)sensor;
            api.LeftExtend = api.RightExtend = api.FrontExtend = api.BackExtend = 10;
            api.TopExtend = api.BottomExtend = 10;
            api.DetectSmallShips = true;
            api.DetectOwner = api.DetectFriendly = api.DetectNeutral = api.DetectEnemy = true;
        }

        protected override void Step(double t)
        {
            // The block caches whether it works; it was built before the battery powered it
            if (t < 0.5)
                sensor.UpdateIsWorking();
            if (t >= nextLog)
            {
                nextLog += 2;
                Plugin.Log(
                    $"{Name} t {t:F0}: working {sensor.IsWorking} enabled {sensor.Enabled} powered {sensor.ResourceSink?.IsPoweredByType(Sandbox.Game.EntityComponents.MyResourceDistributorComponent.ElectricityId)} field {sensor.FieldMin} {sensor.FieldMax} active {sensor.IsActive} grid height {Height(Grids[0]):F2}"
                );
            }
            var active = sensor.IsActive;
            if (active && seen < 0)
                seen = t;
            if (active != last)
                switches++;
            last = active;
        }

        public override string Summary() =>
            $"{base.Summary()} seen {(seen < 0 ? "never" : $"at {seen:F2} s")} switches {switches}";
    }

    // A warhead on a static base, a large 2x2x2 grid resting on the ground 15 m from it;
    // the warhead goes off at 2 s. Reports what is left of the grid and its top speed
    // after the blast (the blast throws it far, so where it ends up says little).
    private class Warhead : Scenario
    {
        protected override double Duration => 10;
        private MyWarhead warhead;
        private double launch;

        protected override void Setup()
        {
            Grid(MyCubeSize.Large, 2, 2, 2, Surface + Up * 2.6 + Tangent * 15);
            var grid = StaticBase(
                new MyObjectBuilder_Warhead
                {
                    SubtypeName = "LargeWarhead",
                    Min = new SerializableVector3I(0, 1, 0),
                    IsArmed = true,
                }
            );
            warhead = grid.GetFatBlocks().OfType<MyWarhead>().First();
        }

        protected override void Step(double t)
        {
            if (Grids[0].Physics != null)
                launch = Math.Max(launch, Grids[0].Physics.LinearVelocity.Length());
            if (t >= 2 && warhead != null && !warhead.Closed)
            {
                ((Sandbox.ModAPI.IMyWarhead)warhead).Detonate();
                warhead = null;
            }
        }

        public override string Summary() =>
            $"blocks {Grids[0].BlocksCount}/8 deformed {Grids[0].GetBlocks().Count(b => b.HasDeformation)} launch {launch:F1}";
    }

    // A large rotor on a static 3x1x3 base with a battery: 5 rpm (4 s), limits of -30 to
    // 150 degrees (4 s more at 5 rpm), -10 rpm (4 s), no limits at 30 rpm (4 s), then
    // switched off with a braking torque of 1000 (4 s). Logs the angle the rotor block
    // reports and how far its head actually turned about the rotor's axis.
    private class Rotor : Scenario
    {
        protected override double Duration => 22;
        private MyMotorStator stator;
        private Vector3D startForward;
        private double turned,
            lastHeading,
            nextLog;
        private string phase = "";

        private static readonly System.Reflection.PropertyInfo ConstraintOf = AccessTools.Property(
            typeof(MyMechanicalConnectionBlockBase),
            "Constraint"
        );

        protected override MyEntity Tracked => stator?.TopGrid ?? (MyEntity)Grids[0];

        protected override void Setup()
        {
            var ob = new MyObjectBuilder_CubeGrid
            {
                GridSizeEnum = MyCubeSize.Large,
                IsStatic = true,
                PersistentFlags =
                    MyPersistentEntityFlags2.InScene | MyPersistentEntityFlags2.CastShadows,
                DisplayName = "Probe" + Name,
            };
            for (var x = -1; x <= 1; x++)
            for (var z = -1; z <= 1; z++)
                ob.CubeBlocks.Add(
                    new MyObjectBuilder_CubeBlock
                    {
                        SubtypeName = "LargeBlockArmorBlock",
                        Min = new SerializableVector3I(x, 0, z),
                    }
                );
            ob.CubeBlocks.Add(
                new MyObjectBuilder_BatteryBlock
                {
                    SubtypeName = "LargeBlockBatteryBlock",
                    Min = new SerializableVector3I(1, 1, 1),
                    CurrentStoredPower = 3f,
                    Enabled = true,
                }
            );
            ob.CubeBlocks.Add(
                new MyObjectBuilder_MotorStator
                {
                    SubtypeName = "LargeStator",
                    Min = new SerializableVector3I(0, 1, 0),
                    Enabled = true,
                }
            );
            var forward = Vector3D.Cross(Tangent, Up);
            ob.PositionAndOrientation = new MyPositionAndOrientation(Surface + Up * 3, forward, Up);
            MyAPIGateway.Entities.RemapObjectBuilder(ob);
            var grid = (MyCubeGrid)MyEntities.CreateFromObjectBuilderAndAdd(ob, false);
            Grids.Add(grid);
            stator = grid.GetFatBlocks().OfType<MyMotorStator>().First();
            AccessTools
                .Method(typeof(MyMechanicalConnectionBlockBase), "CreateTopPartAndAttach")
                .Invoke(
                    stator,
                    new object[]
                    {
                        MySession.Static.LocalPlayerId,
                        MyMechanicalConnectionBlockBase.MyTopBlockSize.Normal,
                        true,
                    }
                );
        }

        /// The head's forward about the rotor axis, in degrees from the start
        private double Heading()
        {
            var axis = stator.WorldMatrix.Up;
            var f = Vector3D.Reject(stator.TopGrid.WorldMatrix.Forward, axis);
            var side = Vector3D.Cross(axis, startForward);
            return Math.Atan2(Vector3D.Dot(f, side), Vector3D.Dot(f, startForward)) * 180 / Math.PI;
        }

        protected override void Step(double t)
        {
            var api = (Sandbox.ModAPI.IMyMotorStator)stator;
            if (stator.TopGrid == null)
                return;
            if (startForward == Vector3D.Zero)
            {
                startForward = Vector3D.Reject(
                    stator.TopGrid.WorldMatrix.Forward,
                    stator.WorldMatrix.Up
                );
                lastHeading = 0;
            }
            var h = Heading();
            turned += ((h - lastHeading + 540) % 360) - 180;
            lastHeading = h;
            string name;
            if (t < 2)
                (name, api.TargetVelocityRPM) = ("settle", 0);
            else if (t < 6)
                (name, api.TargetVelocityRPM) = ("turn", 5);
            else if (t < 10)
            {
                name = "limits";
                api.UpperLimitDeg = 150;
                api.LowerLimitDeg = -30;
            }
            else if (t < 14)
                (name, api.TargetVelocityRPM) = ("back", -10);
            else if (t < 18)
            {
                name = "spin";
                api.UpperLimitDeg = float.MaxValue;
                api.LowerLimitDeg = float.MinValue;
                api.TargetVelocityRPM = 30;
            }
            else
            {
                name = "brake";
                api.BrakingTorque = 1000;
                api.Enabled = false;
            }
            if (name != phase || t >= nextLog)
            {
                phase = name;
                nextLog = t + 0.5;
                var c = (Havok.HkConstraint)ConstraintOf.GetValue(stator);
                var data = c?.ConstraintData as Havok.HkLimitedHingeConstraintData;
                Plugin.Log(
                    $"{Name} t {t:F2} {name}: angle {api.Angle * 180 / Math.PI:F1} turned {turned:F1} spin {Vector3D.Dot(stator.TopGrid.Physics.AngularVelocity, stator.WorldMatrix.Up):F3} engine {(c == null ? float.NaN : Havok.HkLimitedHingeConstraintData.GetCurrentAngle(c) * 180 / Math.PI):F1} limits {data?.MinAngularLimit * 180 / Math.PI:F1} {data?.MaxAngularLimit * 180 / Math.PI:F1}"
                );
            }
        }

        public override void Cleanup()
        {
            stator?.TopGrid?.Close();
            base.Cleanup();
        }
    }

    // Two large grids, each a block (a connector or a merge block), an armor block behind
    // it and a battery: a static one facing up and a dynamic one above it turned to face
    // it, coming down on it. Connectors start 0.5 m away and 0.2 m off to the side (the
    // magnet pulls them in); merge blocks start 5 cm right above, since their pull is too
    // weak to keep the tall grid from bouncing and tipping off. Logs the gap between the
    // blocks' connection points, how many grids each block's phantom detects, and the
    // connector's status or whether the merge blocks merged; the connector is told to
    // connect after 4 s.
    private class Couple : Scenario
    {
        private readonly string subtype;
        private MyCubeBlock a,
            b;
        private Vector3D axis;
        private double nextLog;
        private bool asked;

        public Couple(string subtype) => this.subtype = subtype;

        protected override double Duration => 12;

        protected override MyEntity Tracked => Grids.Count > 1 ? Grids[1] : Grids[0];

        private MyCubeGrid Build(MatrixD m, bool isStatic)
        {
            var ob = new MyObjectBuilder_CubeGrid
            {
                GridSizeEnum = MyCubeSize.Large,
                IsStatic = isStatic,
                PersistentFlags =
                    MyPersistentEntityFlags2.InScene | MyPersistentEntityFlags2.CastShadows,
                DisplayName = "Probe" + Name,
            };
            ob.CubeBlocks.Add(
                (MyObjectBuilder_CubeBlock)
                    MyObjectBuilderSerializer.CreateNewObject(
                        subtype == "Connector"
                            ? typeof(MyObjectBuilder_ShipConnector)
                            : typeof(MyObjectBuilder_MergeBlock),
                        subtype
                    )
            );
            ob.CubeBlocks.Add(
                new MyObjectBuilder_CubeBlock
                {
                    SubtypeName = "LargeBlockArmorBlock",
                    Min = new SerializableVector3I(0, -1, 0),
                }
            );
            ob.CubeBlocks.Add(
                new MyObjectBuilder_BatteryBlock
                {
                    SubtypeName = "LargeBlockBatteryBlock",
                    Min = new SerializableVector3I(0, -2, 0),
                    CurrentStoredPower = 3f,
                    Enabled = true,
                }
            );
            ob.PositionAndOrientation = new MyPositionAndOrientation(m);
            MyAPIGateway.Entities.RemapObjectBuilder(ob);
            var grid = (MyCubeGrid)MyEntities.CreateFromObjectBuilderAndAdd(ob, false);
            Grids.Add(grid);
            return grid;
        }

        /// How many grids the block's phantom holds as detected
        private static int Detected(MyCubeBlock block)
        {
            var field =
                block is MyShipConnector
                    ? AccessTools.Field(typeof(MyShipConnector), "m_detectedGrids")
                    : AccessTools.Field(block.GetType(), "m_gridList");
            return (field?.GetValue(block) as System.Collections.IEnumerable)
                    ?.Cast<object>()
                    .Count()
                ?? -1;
        }

        /// The block's connection point in world space
        private Vector3D Connection(MyCubeBlock block)
        {
            Vector3 local;
            if (block is MyShipConnector)
                local = (Vector3)
                    AccessTools
                        .Field(typeof(MyShipConnector), "m_connectionPosition")
                        .GetValue(block);
            else
            {
                var dir = (Base6Directions.Direction)
                    AccessTools.Field(block.GetType(), "m_forward").GetValue(block);
                local = Base6Directions.GetVector(dir) * block.CubeGrid.GridSize / 2;
            }
            return Vector3D.Transform(local, block.WorldMatrix);
        }

        protected override void Setup()
        {
            var forward = Vector3D.Cross(Tangent, Up);
            var baseGrid = Build(MatrixD.CreateWorld(Surface + Up * 6, forward, Up), true);
            a = baseGrid.GetFatBlocks().First(x => x.BlockDefinition.Id.SubtypeName == subtype);
            var center = a.PositionComp.WorldAABB.Center;
            axis = Vector3D.Normalize(Connection(a) - center);
            // The block faces up, the other one coming down on it: the pull at the start is
            // too weak to hold a grid beside it against gravity
            var turnUp =
                MatrixD.CreateTranslation(-center)
                * MatrixD.CreateFromQuaternion(QuaternionD.CreateFromTwoVectors(axis, Up))
                * MatrixD.CreateTranslation(center);
            baseGrid.PositionComp.SetWorldMatrix(baseGrid.WorldMatrix * turnUp);
            axis = Vector3D.Normalize(Connection(a) - center);
            // Turned half a turn about an axis across the connection axis, then moved out
            var across = Vector3D.CalculatePerpendicularVector(axis);
            var turn =
                MatrixD.CreateTranslation(-center)
                * MatrixD.CreateFromAxisAngle(across, Math.PI)
                * MatrixD.CreateTranslation(
                    center
                        + axis * (2.5 + 0.5)
                        + Vector3D.Cross(axis, across) * (subtype == "Connector" ? 0.2 : 0)
                );
            var other = Build(baseGrid.WorldMatrix * turn, false);
            b = other.GetFatBlocks().First(x => x.BlockDefinition.Id.SubtypeName == subtype);
            if (subtype != "Connector")
            {
                var gap = Vector3D.Dot(Connection(b) - Connection(a), axis);
                other.PositionComp.SetPosition(
                    other.PositionComp.GetPosition() + axis * (0.05 - gap)
                );
            }
        }

        protected override void Step(double t)
        {
            if (b.Closed || b.CubeGrid.Closed)
            {
                if (t >= nextLog)
                {
                    nextLog = 1e9;
                    Plugin.Log($"{Name} t {t:F2}: the dynamic grid is gone (merged)");
                }
                return;
            }
            var connector = a as Sandbox.ModAPI.IMyShipConnector;
            if (connector != null && t > 4 && !asked)
            {
                asked = true;
                connector.Connect();
                Plugin.Log($"{Name} t {t:F2}: connect");
            }
            if (t < nextLog)
                return;
            nextLog = t + 0.25;
            var gap = Connection(b) - Connection(a);
            var state =
                connector != null
                    ? connector.Status.ToString()
                    : $"merged {((SpaceEngineers.Game.ModAPI.IMyShipMergeBlock)a).IsConnected} {((SpaceEngineers.Game.ModAPI.IMyShipMergeBlock)a).State}";
            Plugin.Log(
                $"{Name} t {t:F2}: gap {Vector3D.Dot(gap, axis):F3} across {Vector3D.Reject(gap, axis).Length():F3} speed {b.CubeGrid.Physics?.LinearVelocity.Length() ?? -1:F3} {state} detected {Detected(a)}/{Detected(b)} grids {Grids.Count(g => !g.Closed)}"
            );
        }
    }

    // Ray casts through the game's MyPhysics.CastRay: a static 2x2x2 large grid on the
    // spot, rays straight down onto it, onto the terrain beside it, sideways through it
    // (all hits), and with collision layers. Logs what each ray hit, how far, the normal.
    private class Rays : Scenario
    {
        protected override double Duration => 3;
        private bool done;

        protected override void Setup() =>
            Grid(MyCubeSize.Large, 2, 2, 2, Surface + Up * 6, isStatic: true);

        private string Describe(Sandbox.Engine.Physics.MyPhysics.HitInfo? hit, Vector3D from)
        {
            if (hit == null)
                return "no hit";
            var h = hit.Value;
            var e = ((VRage.Game.ModAPI.IHitInfo)h).HitEntity;
            return $"{e?.GetType().Name ?? "null"} at {Vector3D.Distance(from, h.Position):F3} m normal.up {Vector3D.Dot(h.HkHitInfo.Normal, Up):F3} keys {h.HkHitInfo.ShapeKeyCount} [{string.Join(",", Enumerable.Range(0, Math.Min(8, h.HkHitInfo.ShapeKeyCount)).Select(i => h.HkHitInfo.GetShapeKey(i).ToString("x")))}] fraction {h.HkHitInfo.HitFraction:F4}";
        }

        protected override void Step(double t)
        {
            if (done || t < 1)
                return;
            done = true;
            var g = Grids[0].PositionComp.WorldAABB.Center;
            var side = Vector3D.Cross(Up, Tangent);
            var cases = new (string, Vector3D, Vector3D, int)[]
            {
                ("down onto the grid", g + Up * 20, g - Up * 20, 0),
                ("down onto the terrain", g + side * 15 + Up * 20, g + side * 15 - Up * 40, 0),
                ("sideways through the grid", g - Tangent * 20, g + Tangent * 20, 0),
                ("down onto the grid, character layer", g + Up * 20, g - Up * 20, 18),
                ("down onto the grid, voxel-only layer 28", g + Up * 20, g - Up * 20, 28),
                ("up into the sky", g + Up * 20, g + Up * 60, 0),
            };
            foreach (var (name, from, to, layer) in cases)
            {
                Plugin.Log(
                    $"{Name}: {name}: {Describe(Sandbox.Engine.Physics.MyPhysics.CastRay(from, to, layer), from)}"
                );
                var all = new List<Sandbox.Engine.Physics.MyPhysics.HitInfo>();
                Sandbox.Engine.Physics.MyPhysics.CastRay(from, to, all, layer);
                Plugin.Log(
                    $"{Name}: {name}, all hits: {all.Count}: {string.Join("; ", all.Select(x => Describe(x, from)))}"
                );
            }
        }
    }

    // A small grid at rest on the terrain, woken in turn by an impulse, a grid dropped on
    // it, a removed block, a nearby explosion and a thruster-like force; logs whether it
    // is active and how fast it moves
    private class Wake : Scenario
    {
        protected override double Duration => 30;
        private MyCubeGrid g;
        private readonly HashSet<int> done = new();
        private double nextLog;

        protected override void Setup() => g = Grid(MyCubeSize.Small, 3, 1, 3, Surface + Up * 0.4);

        private bool Once(double t, double at, int id) => t >= at && done.Add(id);

        protected override void Step(double t)
        {
            var p = g.Physics;
            if (p == null)
                return;
            if (Once(t, 5, 1))
            {
                p.AddForce(
                    MyPhysicsForceType.APPLY_WORLD_IMPULSE_AND_WORLD_ANGULAR_IMPULSE,
                    (Vector3)(Up * 200),
                    p.CenterOfMassWorld,
                    null
                );
                Plugin.Log("wake: impulse");
            }
            if (Once(t, 10, 2))
            {
                Grid(MyCubeSize.Small, 1, 1, 1, p.CenterOfMassWorld + Up * 3);
                Plugin.Log("wake: dropped a block on it");
            }
            if (Once(t, 15, 3))
            {
                g.RazeBlock(new Vector3I(0, 0, 0));
                Plugin.Log("wake: removed a block");
            }
            if (Once(t, 20, 4))
            {
                var info = new MyExplosionInfo(
                    0,
                    0,
                    new BoundingSphereD(p.CenterOfMassWorld + Tangent * 6, 8),
                    MyExplosionTypeEnum.WARHEAD_EXPLOSION_02,
                    false
                )
                {
                    ExplosionFlags = MyExplosionFlags.APPLY_FORCE_AND_DAMAGE,
                    StrengthImpulse = 50,
                };
                MyExplosions.AddExplosion(ref info);
                Plugin.Log("wake: explosion 6 m away");
            }
            if (t >= 25 && t < 26)
                p.AddForce(
                    MyPhysicsForceType.ADD_BODY_FORCE_AND_BODY_TORQUE,
                    (Vector3)(Up * 0) + new Vector3(0, 0, -2000),
                    null,
                    null
                );
            if (t >= nextLog)
            {
                nextLog += 0.25;
                Plugin.Log(
                    $"wake t {t:F2} active {p.IsActive} speed {p.LinearVelocity.Length():F4} angular {p.AngularVelocity.Length():F4}"
                );
            }
        }
    }

    // A small grid pushed along the surface at 10 m/s
    private class SlideSmall : Scenario
    {
        protected override void Setup() =>
            Grid(MyCubeSize.Small, 3, 1, 3, Surface + Up * 0.6, (Vector3)(Tangent * 10));
    }

    // A small grid pushed at 10 m/s along a static large grid platform 30 m above the terrain
    private class GridSlide : Scenario
    {
        protected override void Setup()
        {
            var platform = Surface + Up * 30;
            var g = Grid(
                MyCubeSize.Small,
                3,
                1,
                3,
                platform + Up * (1.25 + 0.26) - Tangent * 12,
                (Vector3)(Tangent * 10)
            );
            Grid(MyCubeSize.Large, 12, 1, 4, platform, default, isStatic: true);
        }
    }

    // A small grid set down on a static large grid ramp tilted by the given angle: does it
    // slide, and how fast
    private class Ramp : Scenario
    {
        private readonly double deg;

        public Ramp(double deg) => this.deg = deg;

        protected override void Setup()
        {
            var center = Surface + Up * 30;
            var up = RampUp(deg);
            Grid(
                MyCubeSize.Small,
                3,
                1,
                3,
                center + up * (1.25 + 0.26) - RampDown(deg) * 6,
                default,
                false,
                deg
            );
            Grid(MyCubeSize.Large, 8, 1, 4, center, default, isStatic: true, tiltDeg: deg);
        }

        protected override double Height(MyEntity g) =>
            Vector3D.Dot(Pos(g) - (Surface + Up * 30), RampUp(deg));
    }

    // The local character: out of its seat, placed on the spot, driven like the player
    private abstract class Walker : Scenario
    {
        protected static MyCharacter C => MySession.Static.LocalCharacter;
        protected override MyEntity Tracked => C;

        protected override Vector3D Pos(MyEntity e) => e.PositionComp.GetPosition();

        private double nextLog;
        private bool placed,
            cleared;

        protected abstract Vector3D Feet { get; }

        /// A multiplayer client hovers on its jetpack this long after the server teleported
        /// it: the server builds the terrain's collision there only after the character
        /// arrives (Havok asynchronously), and a character dropped at once falls through
        private static double Settle => Sandbox.Game.Multiplayer.Sync.IsServer ? 0 : 6;
        private bool settled;

        public override bool Done(double t) => t >= Duration + Settle;

        protected override void Setup()
        {
            if (MySession.Static.ControlledEntity is MyShipController seat)
                seat.Use();
        }

        protected override void Step(double t)
        {
            if (!placed && t > 0.3 && !C.IsSitting)
            {
                placed = true;
                ResetStart(Feet);
                C.JetpackComp?.TurnOnJetpack(Settle > 0);
                // A multiplayer client can't move its character itself: the server puts it
                // back. The rig's clients are admins, whose teleport requests it carries out
                if (!Sandbox.Game.Multiplayer.Sync.IsServer)
                    Sandbox.Engine.Multiplayer.MyMultiplayer.TeleportControlledEntity(Feet);
                ((VRage.ModAPI.IMyEntity)C).SetWorldMatrix(
                    MatrixD.CreateWorld(Feet, Vector3D.Cross(Up, Vector3D.Cross(Tangent, Up)), Up)
                );
                C.Physics.LinearVelocity = Vector3.Zero;
            }
            MovePatch.Forced = null;
            if (t < Settle)
                return;
            if (!settled)
            {
                settled = true;
                C.JetpackComp?.TurnOnJetpack(false);
            }
            t -= Settle;
            // The teleport above is a correction of its own
            if (!cleared && t >= 1)
            {
                cleared = true;
                Corrections.Clear();
            }
            Drive(t);
            if (t >= nextLog)
            {
                nextLog += 0.25;
                Plugin.Log(
                    $"{Name} t {t:F2} ground {C.CharacterGroundState} move {C.GetCurrentMovementState()} supported {C.Physics?.CharacterProxy?.Supported} health {C.StatComp?.Health?.Value:F1} height {Height(C):F2}"
                );
            }
        }

        protected abstract void Drive(double t);

        protected void Move(float x, float y, float z)
        {
            MovePatch.Forced = new Vector3(x, y, z);
            C.MoveAndRotate(new Vector3(x, y, z), Vector2.Zero, 0);
        }

        public override string Summary() =>
            $"height {Height(C):F3} speed {C.Physics.LinearVelocity.Length():F3} health {C.StatComp?.Health?.Value:F1} ground {C.CharacterGroundState}"
            + (Sandbox.Game.Multiplayer.Sync.IsServer ? "" : $" {Corrections.Report(C)}");

        public override void Cleanup()
        {
            MovePatch.Forced = null;
            base.Cleanup();
        }
    }

    // The character, placed 6 m from a seat on a static base, sits down at 1 s and gets
    // out at 4 s. Reports where it stands then (on the base, by the seat).
    private class CharSeat : Walker
    {
        protected override double Duration => 8;
        private MyCockpit seat;
        private bool sat,
            left;

        protected override Vector3D Feet => Surface + Tangent * 6;

        protected override void Setup()
        {
            base.Setup();
            seat = StaticBase(
                    new MyObjectBuilder_Cockpit
                    {
                        SubtypeName = "LargeBlockCockpitSeat",
                        Min = new SerializableVector3I(0, 1, 0),
                    }
                )
                .GetFatBlocks()
                .OfType<MyCockpit>()
                .First();
        }

        protected override void Drive(double t)
        {
            if (t >= 1 && !sat)
            {
                sat = true;
                seat.AttachPilot(C, MyUtils.GetRandomInt(1000000));
            }
            if (t >= 4 && !left)
            {
                left = true;
                seat.Use();
            }
        }

        public override string Summary() => $"{base.Summary()} sitting {C.IsSitting}";
    }

    // The character, placed 6 m from a column of four ladder shafts on a static base, gets
    // on the ladder at 1 s, climbs for 3 s and gets off. Reports the height it reached on
    // the ladder.
    private class CharLadder : Walker
    {
        protected override double Duration => 9;
        private Sandbox.Game.Entities.Cube.MyLadder ladder;
        private double top = -1;
        private bool on,
            off;

        protected override Vector3D Feet => Surface + Tangent * 6;

        protected override void Setup()
        {
            base.Setup();
            var blocks = Enumerable
                .Range(1, 4)
                .Select(y =>
                    (MyObjectBuilder_CubeBlock)
                        new MyObjectBuilder_Ladder2
                        {
                            SubtypeName = "LadderShaft",
                            Min = new SerializableVector3I(0, y, 0),
                        }
                )
                .ToArray();
            ladder = StaticBase(blocks)
                .GetFatBlocks()
                .OfType<Sandbox.Game.Entities.Cube.MyLadder>()
                .OrderBy(l => l.Position.Y)
                .First();
        }

        protected override void Drive(double t)
        {
            if (t >= 1 && !on)
            {
                on = true;
                ladder.Use(VRage.Game.Entity.UseObject.UseActionEnum.Manipulate, C);
            }
            if (t >= 1.5 && t < 4.5)
                Move(0, 0, -1);
            if (t >= 4.5 && !off)
            {
                off = true;
                top = Height(C);
                C.GetOffLadder();
            }
        }

        public override string Summary() =>
            $"{base.Summary()} climbed {top:F2} ladder {C.IsOnLadder}";
    }

    // Stand on a 30 degree static grid ramp, walk up, stand, walk down
    private class CharRamp : Walker
    {
        protected override double Duration => 13;
        private const double Deg = 30;
        protected override Vector3D Feet => Surface + Up * 30 + RampUp(Deg) * (1.25 + 0.2);

        protected override void Setup()
        {
            Grid(
                MyCubeSize.Large,
                8,
                1,
                4,
                Surface + Up * 12,
                default,
                isStatic: true,
                tiltDeg: Deg
            );
            base.Setup();
        }

        protected override double Height(MyEntity g) =>
            Vector3D.Dot(Pos(g) - (Surface + Up * 30), RampUp(Deg));

        protected override void Drive(double t)
        {
            // The character faces down the ramp (Tangent): back up it, then walk down
            if (t >= 3 && t < 4.5)
                Move(0, 0, 1);
            else if (t >= 8 && t < 9.5)
                Move(0, 0, -1);
        }
    }

    // Stand on the terrain, walk forward 4 s, stop, jump
    private class CharWalk : Walker
    {
        protected override double Duration => 12;
        private bool jumped;
        protected override Vector3D Feet => Surface + Up * 0.3;

        protected override void Drive(double t)
        {
            if (t >= 2 && t < 6)
                Move(0, 0, -1);
            else if (t >= 8 && !jumped)
            {
                jumped = true;
                C.Jump(Vector3.Zero);
            }
        }
    }

    // Walk off the edge of a static large grid platform 8 m above the terrain
    private class CharPlatform : Walker
    {
        protected override double Duration => 14;
        protected override Vector3D Feet => Surface + Up * (8 + 1.25 + 0.2);

        protected override void Setup()
        {
            Grid(MyCubeSize.Large, 6, 1, 6, Surface + Up * 8, default, isStatic: true);
            base.Setup();
        }

        protected override void Drive(double t)
        {
            if (t >= 2 && t < 10)
                Move(0, 0, -1);
        }
    }

    // Fly up 2 s with the jetpack, switch it off 3 s later and fall back onto the terrain
    private class CharJetpack : Walker
    {
        protected override double Duration => 14;
        protected override Vector3D Feet => Surface + Up * 0.3;

        protected override void Drive(double t)
        {
            if (t >= 1 && t < 1.05)
                C.JetpackComp?.TurnOnJetpack(true);
            if (t >= 1.5 && t < 3.5)
                Move(0, 1, 0);
            if (t >= 5 && t < 5.05)
                C.JetpackComp?.TurnOnJetpack(false);
        }
    }

    // The character standing on the terrain dies after 1 s and falls as a ragdoll. Logs
    // whether the ragdoll is active, its pelvis height above its lowest body and the size of
    // the box around its bodies (both in the physics cluster's coordinates), which change
    // when limbs bend further than their joints allow. Run it last:
    // the character stays dead.
    private class CharDie : Walker
    {
        // The respawn screen pauses the game about 4.7 s after the death
        protected override double Duration => 5.5;
        protected override Vector3D Feet => Surface + Up * 0.3;
        private double nextRagdollLog = 1;

        protected override void Drive(double t)
        {
            if (t >= 1 && t < 1.05 && !C.IsDead)
                ((Sandbox.Game.Entities.Character.MyCharacter)C).DoDamage(
                    1000,
                    MyDamageType.Suicide,
                    true
                );
            if (t < nextRagdollLog)
                return;
            nextRagdollLog = t + 0.5;
            var r = C.Physics?.Ragdoll;
            if (r == null)
                return;
            var points = r.RigidBodies.Select(b => (Vector3D)b.Position).ToList();
            if (points.Count == 0)
                return;
            var box = BoundingBoxD.CreateFromPoints(points);
            Plugin.Log(
                $"{Name} t {t:F2} dead {C.IsDead} ragdoll {C.Physics.IsRagdollModeActive} bodies {points.Count} pelvis {points.Max(p => Vector3D.Dot(points[0] - p, Up)):F2} spread {box.Size.Length():F2}"
            );
        }
    }

    // A small grid thrown at the ground at 25 m/s, 45 degrees down
    private class Throw : Scenario
    {
        protected override void Setup() =>
            Grid(
                MyCubeSize.Small,
                3,
                3,
                3,
                Surface + Up * 6 - Tangent * 6,
                (Vector3)((Tangent - Up) * (25 / Math.Sqrt(2)))
            );
    }

    // A large grid pushed along the surface at 10 m/s
    private class Slide : Scenario
    {
        protected override void Setup() =>
            Grid(MyCubeSize.Large, 3, 1, 5, Surface + Up * 2.5, (Vector3)(Tangent * 10));
    }

    // A client of the multiplayer rig driving the server's rover (mp_rover): waits up to
    // 30 s for the seat (asking for it too), then drives forward 10 s, turns right while driving
    // 5 s and lets go 5 s. Logs the grid's speed each second and, at the end, the client's
    // prediction corrections of the grid.
    private class Drive : Scenario
    {
        private MyShipController controller;
        private double seatedAt = -1,
            nextLog,
            nextTrace,
            nextRequest = 1;

        protected override double Duration => 60;

        protected override MyEntity Tracked => controller?.CubeGrid;

        protected override void Setup() { }

        protected override void Step(double t)
        {
            if (controller == null)
            {
                controller = MySession.Static.ControlledEntity as MyShipController;
                if (controller == null)
                {
                    // Asks for the seat of the server's rover once it streamed in, as the
                    // use key would (the server checks no distance)
                    if (t >= nextRequest)
                    {
                        nextRequest = t + 3;
                        var seat = MyEntities
                            .GetEntities()
                            .OfType<MyCubeGrid>()
                            .Where(g => g.DisplayName == "Probemp_rover")
                            .SelectMany(g => g.GetFatBlocks().OfType<MyCockpit>())
                            .FirstOrDefault();
                        var character = MySession.Static.LocalCharacter;
                        var grids = MyEntities.GetEntities().OfType<MyCubeGrid>().ToList();
                        Plugin.Log(
                            $"{Name} t {t:F0}: {grids.Count} grids ({string.Join(", ", grids.Select(g => g.DisplayName).Distinct().Take(6))}), seat {(seat == null ? "none" : seat.CanUse(VRage.Game.Entity.UseObject.UseActionEnum.Manipulate, character).ToString())}, snapshots {SnapshotTrace.Reads} of {SnapshotTrace.AllReads} since the last"
                        );
                        SnapshotTrace.Reads = SnapshotTrace.AllReads = 0;
                        if (seat != null)
                            SnapshotTrace.EntityId = seat.CubeGrid.EntityId;
                        if (seat != null && character != null)
                            seat.RequestUse(
                                VRage.Game.Entity.UseObject.UseActionEnum.Manipulate,
                                character
                            );
                    }
                    return;
                }
                seatedAt = t;
                Corrections.Clear();
                SnapshotTrace.EntityId = controller.CubeGrid.EntityId;
                Plugin.Log($"{Name} t {t:F2}: seated in {controller.CubeGrid.DisplayName}");
            }
            var d = t - seatedAt;
            var move =
                d < 10 ? new Vector3(0, 0, -1)
                : d < 15 ? new Vector3(1, 0, -1)
                : Vector3.Zero;
            ShipMovePatch.Forced = move;
            controller.MoveAndRotate(move, Vector2.Zero, 0);
            // The first 3 s in detail: when the server's snapshots of the start arrive
            if (d < 3 && d >= nextTrace)
            {
                nextTrace = d + 0.1;
                Plugin.Log(
                    $"{Name} trace {d:F2}: speed {controller.CubeGrid.Physics?.LinearVelocity.Length():F2} snapshots {SnapshotTrace.Reads} of {SnapshotTrace.AllReads} server {SnapshotTrace.ServerMs:F0} ms speed {SnapshotTrace.ServerSpeed:F2} client {SnapshotTrace.ClientMs:F0} ms ({SnapshotTrace.ClientMs - SnapshotTrace.ServerMs:F0})"
                );
                SnapshotTrace.Reads = SnapshotTrace.AllReads = 0;
            }
            if (d >= nextLog)
            {
                nextLog = d + 1;
                Plugin.Log(
                    $"{Name} t {d:F0}: speed {controller.CubeGrid.Physics?.LinearVelocity.Length():F2} {Corrections.Report(controller.CubeGrid)}"
                );
            }
        }

        public override bool Done(double t) => controller == null ? t > 30 : t - seatedAt > 20;

        public override string Summary() =>
            controller == null
                ? "never seated"
                : $"speed {controller.CubeGrid.Physics?.LinearVelocity.Length():F2} {Corrections.Report(controller.CubeGrid)}";

        public override void Cleanup()
        {
            ShipMovePatch.Forced = null;
            SnapshotTrace.EntityId = 0;
        }
    }

    // A client of the multiplayer rig watching the grids the server's scenarios move:
    // logs the corrections of every grid it predicts every 5 s, for `seconds`.
    private class Watch : Scenario
    {
        private readonly double seconds;
        private double nextLog = 5;

        public Watch(double seconds) => this.seconds = seconds;

        protected override double Duration => seconds;

        protected override MyEntity Tracked => null;

        protected override void Setup() => Corrections.Clear();

        protected override void Step(double t)
        {
            if (t < nextLog)
                return;
            nextLog = t + 5;
            Plugin.Log($"{Name} t {t:F0}: {Corrections.ReportGrids()}");
        }

        public override string Summary() => Corrections.ReportGrids();

        public override void Cleanup() { }
    }

    // Physics load for timing the step (step 7, spike 5). lifters_N: N 3x3x3 large grids in
    // a lattice 200 m up, each held by a force that keeps it bobbing, so none sleeps.
    // pile_N: N 3x3x3 small grids dropped in columns of eight onto the ground. bigship: a
    // 20x4x20 large grid (1,600 blocks) set on the ground. Logs the game's physics step
    // time every 5 s and over the whole run after the first 3 s, and Havok's thread count.
    private class Load : Scenario
    {
        private readonly string kind;
        private readonly int n;
        private double nextLog = 3;
        private int from = -1;

        protected override double Duration => 33;

        public Load(string name)
        {
            var parts = name.Split('_');
            kind = parts[0];
            n = parts.Length > 1 ? int.Parse(parts[1]) : 1;
        }

        protected override void Setup()
        {
            var side = Vector3D.Cross(Up, Tangent);
            if (kind == "lifters")
            {
                var k = (int)Math.Ceiling(Math.Sqrt(n));
                for (var i = 0; i < n; i++)
                    Grid(
                        MyCubeSize.Large,
                        3,
                        3,
                        3,
                        Surface + Up * 200 + Tangent * (12 * (i % k)) + side * (12 * (i / k))
                    );
            }
            else if (kind == "pile")
            {
                // Columns of eight in a square, 2 m apart: the 1.5 m grids land on each
                // other and against their neighbors
                var k = (int)Math.Ceiling(Math.Sqrt(n / 8.0));
                for (var i = 0; i < n; i++)
                {
                    var column = i % (k * k);
                    Grid(
                        MyCubeSize.Small,
                        3,
                        3,
                        3,
                        Surface
                            + Up * (3 + 2 * (i / (k * k)))
                            + Tangent * (2 * (column % k))
                            + side * (2 * (column / k))
                    );
                }
            }
            else
                Grid(MyCubeSize.Large, 20, 4, 20, Surface + Up * 8);
            var pool = AccessTools
                .Field(typeof(Sandbox.Engine.Physics.MyPhysics), "m_threadPool")
                ?.GetValue(null);
            Plugin.Log(
                $"{Name}: {Grids.Count} grids, Havok job threads {(pool as Havok.HkJobThreadPool)?.ThreadCount ?? -1}"
            );
        }

        protected override void Step(double t)
        {
            if (kind == "lifters")
                for (var i = 0; i < Grids.Count; i++)
                {
                    var p = Grids[i].Physics;
                    if (p == null)
                        continue;
                    var g =
                        Sandbox.Game.GameSystems.MyGravityProviderSystem.CalculateNaturalGravityInPoint(
                            p.CenterOfMassWorld
                        );
                    var lift = -g * p.Mass * (float)(1 + 0.1 * Math.Sin(2 * t + i));
                    p.AddForce(
                        MyPhysicsForceType.APPLY_WORLD_FORCE,
                        lift,
                        p.CenterOfMassWorld,
                        null
                    );
                }
            if (t < 3 || t < nextLog)
                return;
            if (from < 0)
                from = StepTimer.Count;
            nextLog = t + 5;
            Plugin.Log(
                $"{Name} t {t:F1}: {StepTimer.Stats(Math.Max(from, StepTimer.Count - 300))}"
            );
        }

        public override string Summary() =>
            $"{StepTimer.Stats(Math.Max(from, 0))}; {base.Summary()}";
    }

    // Two 3x1x3 large grids released side by side 2 m apart 1 km above the ground, one
    // moving at 8 m/s into the other: a collision of two moving bodies, which fall
    // together, so gravity and the terrain don't take part. Logs both grids' speed along
    // the push for 2 s.
    private class Bump : Scenario
    {
        private double nextLog;

        protected override double Duration => 3;

        protected override MyEntity Tracked => Grids[1];

        protected override void Setup()
        {
            Grid(
                MyCubeSize.Large,
                3,
                1,
                3,
                Surface + Up * 1000 - Tangent * 9.5,
                (Vector3)(Tangent * 8)
            );
            Grid(MyCubeSize.Large, 3, 1, 3, Surface + Up * 1000);
        }

        protected override void Step(double t)
        {
            if (t < nextLog || t > 2)
                return;
            nextLog = t + 0.1;
            var (a, b) = (Grids[0].Physics.LinearVelocity, Grids[1].Physics.LinearVelocity);
            Plugin.Log(
                $"{Name} t {t:F2}: pushed {Vector3D.Dot(a, Tangent):F3} hit {Vector3D.Dot(b, Tangent):F3} m/s"
            );
        }
    }

    // A small grid resting on the ground; a 3 m sphere of terrain under it is cut away
    // after 4 s, so the voxel cells under it are invalidated and rebuilt.
    private class Drill : Scenario
    {
        private bool cut;
        private Vector3D reference;

        protected override void Setup()
        {
            reference = Surface;
            Grid(MyCubeSize.Small, 3, 3, 3, Surface + Up * 2);
        }

        protected override double Height(MyEntity g) =>
            Vector3D.Dot(g.Physics.CenterOfMassWorld - reference, Up);

        protected override void Step(double t)
        {
            // A body at rest sleeps, and a voxel change doesn't wake it; wake it so the
            // test sees the rebuilt cells
            if (cut && t > 4.5 && t < 4.6)
                Grids[0].Physics.RigidBody.Activate();
            if (cut || t < 4)
                return;
            cut = true;
            var sphere = MyAPIGateway.Session.VoxelMaps.GetSphereVoxelHand();
            sphere.Center = reference;
            sphere.Radius = 3;
            MyAPIGateway.Session.VoxelMaps.CutOutShape(Planet, sphere);
            Plugin.Log("drill: cut");
        }
    }

    // A small grid dropped onto an asteroid floating 300 m above the terrain
    private class Asteroid : Scenario
    {
        private MyVoxelMap rock;
        private Vector3D rockCenter;
        protected override double Duration => 25;

        protected override void Setup()
        {
            var storage = MyStorageBase.LoadFromFile(
                MyWorldGenerator.GetVoxelPrefabPath("Asteroid128-001")
            );
            rockCenter = Surface + Up * 300;
            rock = MyWorldGenerator.AddVoxelMap(
                "RapierProbeAsteroid",
                storage,
                rockCenter - (Vector3D)(storage.Size * 0.5f)
            );
            Grid(MyCubeSize.Small, 3, 3, 3, rockCenter + Up * 80);
        }

        protected override double Height(MyEntity g) =>
            Vector3D.Dot(g.Physics.CenterOfMassWorld - rockCenter, Up);

        public override void Cleanup()
        {
            base.Cleanup();
            rock?.Close();
        }
    }
}
