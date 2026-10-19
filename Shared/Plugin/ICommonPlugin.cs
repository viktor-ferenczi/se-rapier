using System.Collections.Generic;
using Shared.Config;
using Shared.Logging;

namespace Shared.Plugin;

public interface ICommonPlugin
{
    IPluginLogger Log { get; }
    IPluginConfig Config { get; }
    long Tick { get; }

    /// The havok-shim's engine parameters by name (native/havok-shim/src/params.rs)
    IEnumerable<KeyValuePair<string, double>> EngineParams();
}
