// ReSharper disable CheckNamespace

using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;

// Pulsar and Magnetar run Preloader.Initialize (global namespace) before the game starts,
// so the havok-shim takes Havok's place before the game first calls Havok (HkBaseSystem.Init
// runs before the plugins' Init). If the shim can't be found or loaded, the game keeps
// Havok and the log says why.
//
// The shim is libHavok.so (Linux) or libHavok.dll (Windows) next to the plugin's assembly
// (where the hub's release asset is unpacked), or the file RAPIER_SHIM names (tests and
// development folders).
//
// ReSharper disable once UnusedType.Global
public static class Preloader
{
    /// The shim's path once it is loaded, null while the game runs Havok
    public static string ShimPath { get; private set; }

    private static IntPtr shim;

    /// The shim's version, or why the game runs Havok
    public static string Status { get; private set; } = "the preloader didn't run";

    // ReSharper disable once UnusedMember.Global
    public static void Initialize()
    {
        try
        {
            var path = FindShim();
            if (path == null)
            {
                Status = "no havok-shim library found, the game uses Havok";
                Log(Status);
                return;
            }
            shim = Load(path);
            ShimPath = path;
            Status = $"the game uses the havok-shim {Version()} from {path}";
        }
        catch (Exception e)
        {
            Status =
                $"cannot load the havok-shim ({e.GetType().Name}: {e.Message}), the game uses Havok";
        }
        Log(Status);
    }

    private static bool IsWindows => Environment.OSVersion.Platform == PlatformID.Win32NT;

    private static string FindShim()
    {
        var name = IsWindows ? "libHavok.dll" : "libHavok.so";
        var dir = Path.GetDirectoryName(typeof(Preloader).Assembly.Location);
        return new[]
        {
            Environment.GetEnvironmentVariable("RAPIER_SHIM"),
            string.IsNullOrEmpty(dir) ? null : Path.Combine(dir, name),
        }.FirstOrDefault(p => !string.IsNullOrEmpty(p) && File.Exists(p));
    }

    private static IntPtr Load(string path)
    {
        if (IsWindows)
        {
            // The game imports "Havok.dll" by name, and Windows uses a loaded module of
            // that name wherever it was loaded from: load a copy named Havok.dll first
            var dir = Path.Combine(Path.GetTempPath(), "RapierPhysics");
            Directory.CreateDirectory(dir);
            var copy = Path.Combine(dir, "Havok.dll");
            File.Copy(path, copy, true);
            var module = LoadLibraryW(copy);
            if (module == IntPtr.Zero)
                throw new DllNotFoundException(
                    $"LoadLibrary failed for {copy} (error {Marshal.GetLastWin32Error()})"
                );
            return module;
        }
#if NETFRAMEWORK
        throw new PlatformNotSupportedException("the shim runs on Linux with .NET only");
#else
        // LinuxCompat maps "Havok.dll" to its libHavok.so in ResolvingUnmanagedDll, which
        // the runtime asks only after an assembly's own import resolver
        var handle = NativeLibrary.Load(path);
        void Resolve(Assembly asm)
        {
            if (asm.GetName().Name != "HavokWrapper")
                return;
            NativeLibrary.SetDllImportResolver(
                asm,
                (name, _, _) =>
                    string.Equals(name, "Havok.dll", StringComparison.OrdinalIgnoreCase)
                        ? handle
                        : IntPtr.Zero
            );
        }
        AppDomain.CurrentDomain.AssemblyLoad += (_, e) => Resolve(e.LoadedAssembly);
        foreach (var asm in AppDomain.CurrentDomain.GetAssemblies())
            Resolve(asm);
        return handle;
#endif
    }

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    private delegate IntPtr VersionFunc();

    private static string Version() =>
        Export<VersionFunc>("HavokShimVersion") is { } f
            ? Marshal.PtrToStringAnsi(f())
            : "(no version)";

    /// A function of the loaded shim, null when the game runs Havok or the shim lacks it
    public static T Export<T>(string name)
        where T : class
    {
        if (shim == IntPtr.Zero)
            return null;
#if NETFRAMEWORK
        var export = GetProcAddress(shim, name);
#else
        NativeLibrary.TryGetExport(shim, name, out var export);
#endif
        return export == IntPtr.Zero
            ? null
            : (T)(object)Marshal.GetDelegateForFunctionPointer(export, typeof(T));
    }

    private static void Log(string message) => Console.WriteLine($"[RapierPhysics] {message}");

    [DllImport("kernel32", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern IntPtr LoadLibraryW(string path);

#if NETFRAMEWORK
    [DllImport("kernel32", CharSet = CharSet.Ansi, ExactSpelling = true)]
    private static extern IntPtr GetProcAddress(IntPtr module, string name);
#endif
}
