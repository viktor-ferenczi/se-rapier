using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Shared.Logging;

namespace Shared.Engine;

// Passes the plugin's engine parameters to the havok-shim (HavokShimSetParam), which
// checks their ranges, and logs the values in effect (HavokShimParams).
public static class EngineParams
{
    [UnmanagedFunctionPointer(CallingConvention.Cdecl, CharSet = CharSet.Ansi)]
    private delegate int SetParam(string name, double value);

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    private delegate IntPtr GetParams();

    public static void Apply(IEnumerable<KeyValuePair<string, double>> values, IPluginLogger log)
    {
        var set = Preloader.Export<SetParam>("HavokShimSetParam");
        var get = Preloader.Export<GetParams>("HavokShimParams");
        if (set == null || get == null)
            return;
        foreach (var v in values)
        {
            var result = set(v.Key, v.Value);
            if (result != 1)
                log.Warning(
                    $"Engine parameter {v.Key}={v.Value} refused ({(result == 0 ? "unknown name" : "out of range")})"
                );
        }
        log.Info($"Engine parameters: {Marshal.PtrToStringAnsi(get())}");
    }
}
