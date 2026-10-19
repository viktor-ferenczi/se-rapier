using HarmonyLib;
using Sandbox.Engine.Physics;
using Shared.Engine;
using Shared.Plugin;

namespace Shared.Patches;

// The engine parameters apply when a world loads, before MyPhysics creates its worlds
[HarmonyPatch(typeof(MyPhysics), "LoadData")]
public static class EngineParamsPatch
{
    // ReSharper disable once UnusedMember.Global
    public static void Prefix() => EngineParams.Apply(Common.Plugin.EngineParams(), Common.Logger);
}
