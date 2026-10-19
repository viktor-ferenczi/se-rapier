using System.Collections.Generic;
using System.ComponentModel;
using System.Runtime.CompilerServices;
using ClientPlugin.Settings;
using ClientPlugin.Settings.Elements;

namespace ClientPlugin;

// The engine parameters of the havok-shim (native/havok-shim/src/params.rs) in the
// settings dialog. A change applies at the next world load.
public class Config : INotifyPropertyChanged
{
    public readonly string Title = "Rapier Physics";

    private float gridFriction = 1.1f;
    private float voxelSpeedFriction = 0.35f;
    private float wheelFriction = 0.45f;
    private float axleFriction = 1f;
    private float wheelStiffness = 310000f;
    private float wheelDamping = 600f;
    private float wheelSoftness = 60f;
    private float motorGain = 1e6f;
    private float sleepSpeed = 0.1f;
    private float sleepSeconds = 1f;
    private int breakCap = 2;
    private int breakPoints = 1;

    [Separator("Friction (applies at the next world load)")]
    [Slider(
        0f,
        3f,
        0.05f,
        SliderAttribute.SliderType.Float,
        description: "Factor on the friction between grids"
    )]
    public float GridFriction
    {
        get => gridFriction;
        set => SetField(ref gridFriction, value);
    }

    [Slider(
        0f,
        2f,
        0.05f,
        SliderAttribute.SliderType.Float,
        description: "On terrain, sliding friction grows by this per m/s of speed"
    )]
    public float VoxelSpeedFriction
    {
        get => voxelSpeedFriction;
        set => SetField(ref voxelSpeedFriction, value);
    }

    [Separator("Wheels")]
    [Slider(
        0f,
        2f,
        0.05f,
        SliderAttribute.SliderType.Float,
        description: "Factor on a wheel's contact friction"
    )]
    public float WheelFriction
    {
        get => wheelFriction;
        set => SetField(ref wheelFriction, value);
    }

    [Slider(
        0f,
        10f,
        0.1f,
        SliderAttribute.SliderType.Float,
        description: "Factor on a wheel's axle friction"
    )]
    public float AxleFriction
    {
        get => axleFriction;
        set => SetField(ref axleFriction, value);
    }

    [Slider(
        10000f,
        1000000f,
        10000f,
        SliderAttribute.SliderType.Float,
        description: "Suspension spring stiffness per unit of strength and mass"
    )]
    public float WheelStiffness
    {
        get => wheelStiffness;
        set => SetField(ref wheelStiffness, value);
    }

    [Slider(
        0f,
        3000f,
        50f,
        SliderAttribute.SliderType.Float,
        description: "Suspension damping per unit of damping and mass"
    )]
    public float WheelDamping
    {
        get => wheelDamping;
        set => SetField(ref wheelDamping, value);
    }

    [Slider(
        10f,
        240f,
        5f,
        SliderAttribute.SliderType.Float,
        description: "Natural frequency (Hz) of the wheel joints' locked axes"
    )]
    public float WheelSoftness
    {
        get => wheelSoftness;
        set => SetField(ref wheelSoftness, value);
    }

    [Separator("Joints, sleeping, damage")]
    [Slider(
        1000f,
        1e8f,
        1000f,
        SliderAttribute.SliderType.Float,
        description: "Gain of rotor, brake and axle friction motors (higher holds harder)"
    )]
    public float MotorGain
    {
        get => motorGain;
        set => SetField(ref motorGain, value);
    }

    [Slider(
        0f,
        1f,
        0.01f,
        SliderAttribute.SliderType.Float,
        description: "Bodies slower than this (m/s) fall asleep"
    )]
    public float SleepSpeed
    {
        get => sleepSpeed;
        set => SetField(ref sleepSpeed, value);
    }

    [Slider(
        0.1f,
        10f,
        0.1f,
        SliderAttribute.SliderType.Float,
        description: "Seconds a slow body waits before it sleeps"
    )]
    public float SleepSeconds
    {
        get => sleepSeconds;
        set => SetField(ref sleepSeconds, value);
    }

    [Slider(
        0f,
        2f,
        1f,
        SliderAttribute.SliderType.Integer,
        description: "Impulse cap at the break-off limit: 0 off, 1 every step, 2 the impact's first step"
    )]
    public int BreakCap
    {
        get => breakCap;
        set => SetField(ref breakCap, value);
    }

    [Slider(
        1f,
        8f,
        1f,
        SliderAttribute.SliderType.Integer,
        description: "Contact points a break-off reports (the game deforms the grid at each)"
    )]
    public int BreakPoints
    {
        get => breakPoints;
        set => SetField(ref breakPoints, value);
    }

    /// The values to pass to the havok-shim, by parameter name (through decimal, so 1.1f
    /// goes as 1.1)
    public IEnumerable<KeyValuePair<string, double>> EngineParams() =>
        new Dictionary<string, double>
        {
            ["GRID_FRICTION"] = (double)(decimal)GridFriction,
            ["VOXEL_SPEED_FRICTION"] = (double)(decimal)VoxelSpeedFriction,
            ["WHEEL_FRICTION"] = (double)(decimal)WheelFriction,
            ["AXLE_FRICTION"] = (double)(decimal)AxleFriction,
            ["WHEEL_STIFFNESS"] = (double)(decimal)WheelStiffness,
            ["WHEEL_DAMPING"] = (double)(decimal)WheelDamping,
            ["WHEEL_SOFTNESS"] = (double)(decimal)WheelSoftness,
            ["MOTOR_GAIN"] = (double)(decimal)MotorGain,
            ["SLEEP_SPEED"] = (double)(decimal)SleepSpeed,
            ["SLEEP_SECONDS"] = (double)(decimal)SleepSeconds,
            ["BREAK_CAP"] = BreakCap,
            ["BREAK_POINTS"] = BreakPoints,
        };

    #region Property change notification boilerplate

    public static readonly Config Default = new Config();
    public static readonly Config Current = ConfigStorage.Load();

    public event PropertyChangedEventHandler PropertyChanged;

    protected virtual void OnPropertyChanged(string propertyName)
    {
        PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(propertyName));
    }

    private bool SetField<T>(ref T field, T value, [CallerMemberName] string propertyName = null)
    {
        if (EqualityComparer<T>.Default.Equals(field, value))
            return false;
        field = value;
        OnPropertyChanged(propertyName);
        return true;
    }

    #endregion
}
