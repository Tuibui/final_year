using System.Globalization;
using System.Text;
using System.Text.Json;

namespace LightCurtainMonitor;

/// <summary>pick_fusion/msg/PickTiming: one correct pick. Times are ROS seconds.</summary>
public sealed record ReachTiming(int VisitId, string Cell, double HandSeen, double Curtain, double Confirmed)
{
    public double HandToCurtain => (Curtain - HandSeen) * 1000;
    public double CurtainToConfirmed => (Confirmed - Curtain) * 1000;
    /// <summary>Until camera and light curtains agreed on the hand and the cell; the hand may still be inside.</summary>
    public double HandToConfirmed => (Confirmed - HandSeen) * 1000;

    public static ReachTiming Parse(JsonElement msg)
    {
        double time(string name) => msg.GetProperty(name).GetProperty("sec").GetInt64() +
            msg.GetProperty(name).GetProperty("nanosec").GetInt64() * 1e-9;
        return new(msg.GetProperty("visit_id").GetInt32(), msg.GetProperty("cell").GetString() ?? "",
            time("hand_seen"), time("curtain"), time("confirmed"));
    }
}

/// <summary>Collects the times of successful reaches between Start and Stop, and saves them as CSV.</summary>
public sealed class TimingRecorder
{
    private readonly object _gate = new();
    private readonly List<ReachTiming> _done = [];
    private StreamWriter? _file;
    private ReachTiming? _latest;

    public bool Recording { get { lock (_gate) return _file != null; } }
    public string Path { get; private set; } = "";
    public ReachTiming[] Results { get { lock (_gate) return [.. _done]; } }
    /// <summary>Also shown when nothing is being recorded.</summary>
    public ReachTiming? Latest { get { lock (_gate) return _latest; } }

    public const string Header = "number,visit_id,cell,hand_seen_s,curtain_s,confirmed_s," +
        "hand_to_curtain_ms,curtain_to_confirmed_ms,hand_to_confirmed_ms";

    public void Start(string directory)
    {
        lock (_gate)
        {
            if (_file != null) return;
            Directory.CreateDirectory(directory);
            string name = $"timing_{DateTime.Now:yyyyMMdd_HHmmss}", path = System.IO.Path.Combine(directory, name + ".csv");
            for (int i = 2; File.Exists(path); i++) path = System.IO.Path.Combine(directory, $"{name}_{i}.csv");
            _file = new StreamWriter(path, false, new UTF8Encoding(false)) { AutoFlush = true };
            _file.WriteLine(Header);
            Path = path;
            _done.Clear();
        }
    }

    public void Add(ReachTiming r)
    {
        lock (_gate)
        {
            _latest = r;
            if (_file is null) return;
            _done.Add(r);
            string S(double v) => v.ToString("0.000", CultureInfo.InvariantCulture);
            _file.WriteLine(string.Join(",", _done.Count, r.VisitId, r.Cell, S(r.HandSeen), S(r.Curtain), S(r.Confirmed),
                Ms(r.HandToCurtain), Ms(r.CurtainToConfirmed), Ms(r.HandToConfirmed)));
        }
    }

    /// <summary>Writes the statistics and closes the files.</summary>
    public void Stop()
    {
        lock (_gate)
        {
            if (_file is null) return;
            _file.Dispose();
            _file = null;
            var lines = new List<string> { "interval,count,mean_ms,sd_ms,min_ms,max_ms" };
            foreach (var (label, v) in Intervals(_done))
                lines.Add(v.Length == 0 ? $"{label},0,,,," :
                    string.Join(",", label, v.Length, Ms(v.Average()), Ms(Deviation(v)), Ms(v.Min()), Ms(v.Max())));
            File.WriteAllLines(System.IO.Path.ChangeExtension(Path, null) + "_summary.csv", lines);
        }
    }

    public static (string Label, double[] Values)[] Intervals(IReadOnlyCollection<ReachTiming> reaches) => [
        ("hand seen to light curtain", reaches.Select(r => r.HandToCurtain).ToArray()),
        ("light curtain to confirmed", reaches.Select(r => r.CurtainToConfirmed).ToArray()),
        ("hand seen to confirmed", reaches.Select(r => r.HandToConfirmed).ToArray())];

    /// <summary>Sample standard deviation.</summary>
    public static double Deviation(double[] v) =>
        v.Length < 2 ? 0 : Math.Sqrt(v.Sum(x => Math.Pow(x - v.Average(), 2)) / (v.Length - 1));

    private static string Ms(double v) => v.ToString("0.0", CultureInfo.InvariantCulture);
}
