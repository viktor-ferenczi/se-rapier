using System.Collections.Generic;
using System.ComponentModel;
using System.Runtime.CompilerServices;

namespace Shared.Config;

public class PluginConfig : IPluginConfig
{
    public event PropertyChangedEventHandler PropertyChanged;

    private void SetValue<T>(ref T field, T value, [CallerMemberName] string propName = "")
    {
        if (EqualityComparer<T>.Default.Equals(field, value))
            return;

        field = value;

        OnPropertyChanged(propName);
    }

    private void OnPropertyChanged([CallerMemberName] string propName = "")
    {
        PropertyChangedEventHandler propertyChanged = PropertyChanged;
        if (propertyChanged == null)
            return;

        propertyChanged(this, new PropertyChangedEventArgs(propName));
    }

    private bool enabled = true;

    // TODO: Implement your config fields here
    // The default values here will apply to Client and Dedicated.
    // The default values for Torch are defined in TorchPlugin.

    public bool Enabled
    {
        get => enabled;
        set => SetValue(ref enabled, value);
    }

    /// Engine parameters the havok-shim gets at each world load, by name (see
    /// native/havok-shim/README.md); the dedicated server's admins set them here
    public List<EngineParam> EngineParams { get; set; } = new();
}

public class EngineParam
{
    public string Name { get; set; }
    public double Value { get; set; }
}
