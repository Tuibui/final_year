using System.Diagnostics;
using System.Text.Json;

namespace LightCurtainMonitor;

public sealed record BeamReading(bool Blocked, int Health);

public sealed record AxisFrame(BeamReading[] Beams, long SourceNanoseconds, double ReceivedAt, bool Ossd = false);

public enum AxisHealth { Disconnected, Live, Stale, Fault }

public sealed record AxisView(AxisOptions Options, AxisHealth Health, AxisFrame? Frame,
    double AgeMs, string Detail)
{
    public bool Live => Health == AxisHealth.Live;
    public int Blocked => Live ? Frame!.Beams.Count(beam => beam.Blocked) : 0;
    /// <summary>Measured OSSD state, or null when unavailable or not provided by this device.</summary>
    public bool? Ossd => Live && Options.ShowOssd ? Frame!.Ossd : null;
    public bool? BeamState(int rawIndex)
    {
        if (rawIndex < 0 || rawIndex >= Options.BeamCount)
            throw new ArgumentOutOfRangeException(nameof(rawIndex));
        if (Health is AxisHealth.Disconnected or AxisHealth.Stale || Frame == null)
            return null;
        return Frame.Beams[rawIndex].Health == 0 ? Frame.Beams[rawIndex].Blocked : null;
    }

    public static AxisView Create(AxisOptions options, AxisFrame? frame, string? error,
        bool connected, double now, int staleAfterMs)
    {
        double age = frame == null ? double.PositiveInfinity : Math.Max(0, now - frame.ReceivedAt) * 1000;
        if (!connected) return new(options, AxisHealth.Disconnected, null, age, "ROSbridge offline");
        if (error != null) return new(options, AxisHealth.Fault, null, age, error);
        if (frame == null) return new(options, AxisHealth.Disconnected, null, age, "No axis data / not connected");
        if (age > staleAfterMs) return new(options, AxisHealth.Stale, null, age, "No recent axis data");
        if (frame.Beams.Any(beam => beam.Health != 0))
            return new(options, AxisHealth.Fault, frame, age, "Beam health stale or faulted");
        return new(options, AxisHealth.Live, frame, age, "Beam data live");
    }
}

public sealed record ShelfSnapshot(AxisView X, AxisView Y, bool BridgeConnected,
    string BridgeDetail, bool Demo, HandsView? Hands = null, LatencyView? Latency = null, PickView? Pick = null,
    CameraView? Camera = null);

/// <summary>Camera is "", WAITING, CONFIRMED, WITHHELD or MANUAL.</summary>
public sealed record PickVisitView(string Verdict, bool Final, string[] Options, string Note,
    int Id = 0, string Camera = "");

/// <summary>Centre and size as fractions of the image.</summary>
public sealed record HandBoxView(double X, double Y, double Width, double Height, double Confidence);

/// <summary>hand_detect/msg/Inspection: is the camera giving results, and how many hands does it see.</summary>
public sealed record CameraView(bool Working, int Hands, double AgeMs, string Reason, double ReceivedAt,
    HandBoxView[]? Boxes = null, bool Steady = true)
{
    public static CameraView Parse(JsonElement msg, double receivedAt) => new(
        msg.GetProperty("status").GetString() != "UNKNOWN", msg.GetProperty("hand_count").GetInt32(),
        msg.GetProperty("pipeline_age_ms").GetDouble(), msg.GetProperty("reason").GetString() ?? "", receivedAt,
        msg.TryGetProperty("hands", out var hands) ? hands.EnumerateArray().Select(h => new HandBoxView(
            h.GetProperty("x").GetDouble(), h.GetProperty("y").GetDouble(), h.GetProperty("width").GetDouble(),
            h.GetProperty("height").GetDouble(), h.GetProperty("confidence").GetDouble())).ToArray() : null);
}

/// <summary>
/// For the display: objects that look like a hand for a moment are not steady. The same limits as
/// min_visible_s, min_confidence and support_confidence in fusion.yaml, but without cell zones.
/// </summary>
public sealed class HandFilter
{
    private const double MinVisible = 0.5, MaxGap = 0.6, MinConfidence = 0.8;
    private double _first, _last = double.NegativeInfinity, _best;

    public CameraView Apply(CameraView camera)
    {
        if (!camera.Working || camera.Hands == 0) return camera with { Steady = false };
        double time = camera.ReceivedAt;
        if (time - _last > MaxGap) (_first, _best) = (time, 0);
        _last = time;
        _best = Math.Max(_best, camera.Boxes is { Length: > 0 } boxes ? boxes.Max(b => b.Confidence) : 0);
        return camera with { Steady = time - _first >= MinVisible - 1e-9 && _best >= MinConfidence };
    }
}

public sealed record PickProgressView(string Cell, int Quantity, int Picked, int PerReach,
    int NextQuantity, int Reaches, int ReachesDone);

/// <summary>light_curtain/msg/PickStatus from shelf_mapper: pick list check (OK / VERIFY / ERROR).</summary>
public sealed record PickView(string State, string[] Expected, string[] Done, string[] Wrong, string[] Doubt,
    PickVisitView[] Visits, string Detail, double ReceivedAt, PickProgressView[]? Progress = null,
    int SetNumber = 0, bool FinishRequested = false)
{
    public static PickView Parse(System.Text.Json.JsonElement msg, double receivedAt)
    {
        string[] list(string n) => msg.GetProperty(n).EnumerateArray().Select(v => v.GetString() ?? "").ToArray();
        var visits = msg.GetProperty("visits").EnumerateArray().Select(v => new PickVisitView(
            v.GetProperty("verdict").GetString() ?? "", v.GetProperty("final").GetBoolean(),
            v.GetProperty("options").EnumerateArray().Select(o => o.GetString() ?? "").ToArray(),
            v.GetProperty("note").GetString() ?? "",
            v.TryGetProperty("visit_id", out var id) ? id.GetInt32() : 0,
            v.TryGetProperty("camera", out var camera) ? camera.GetString() ?? "" : "")).ToArray();
        var progress = msg.TryGetProperty("progress", out var items) ? items.EnumerateArray().Select(p => new PickProgressView(
            p.GetProperty("cell").GetString() ?? "", p.GetProperty("quantity").GetInt32(),
            p.GetProperty("picked").GetInt32(), p.GetProperty("per_reach").GetInt32(),
            p.GetProperty("next_quantity").GetInt32(), p.GetProperty("reaches").GetInt32(),
            p.GetProperty("reaches_done").GetInt32())).ToArray() : null;
        return new(msg.GetProperty("state").GetString() ?? "IDLE", list("expected"), list("done"), list("wrong"),
            list("doubt"), visits, msg.GetProperty("detail").GetString() ?? "", receivedAt, progress,
            msg.TryGetProperty("set_number", out var number) ? number.GetInt32() : 0,
            msg.TryGetProperty("finish_requested", out var finished) && finished.GetBoolean());
    }

    /// <summary>The latest reach was not confirmed by the camera, and the operator may accept it.</summary>
    public bool CanAccept => State == "VERIFY" && Visits.LastOrDefault() is
        { Final: true, Verdict: "VERIFY", Camera: "WITHHELD", Options.Length: 1 };

    /// <summary>"R2C3" -> (2, 3); null for anything else.</summary>
    public static (int Row, int Col)? Cell(string name)
    {
        var m = System.Text.RegularExpressions.Regex.Match(name, @"^R(\d+)C(\d+)$");
        return m.Success ? (int.Parse(m.Groups[1].Value), int.Parse(m.Groups[2].Value)) : null;
    }
}

/// <summary>light_curtain/msg/LatencyStats from latency_probe: numbers by field name (ms / counts).</summary>
public sealed record LatencyView(IReadOnlyDictionary<string, double> Values, string CsvPath, string Detail,
    double ReceivedAt)
{
    public double this[string name] => Values.TryGetValue(name, out double v) ? v : 0;

    public static LatencyView Parse(System.Text.Json.JsonElement msg, double receivedAt)
    {
        var values = new Dictionary<string, double>();
        foreach (var p in msg.EnumerateObject())
            if (p.Value.ValueKind == System.Text.Json.JsonValueKind.Number) values[p.Name] = p.Value.GetDouble();
        string text(string n) => msg.TryGetProperty(n, out var v) ? v.GetString() ?? "" : "";
        return new(values, text("csv_path"), text("detail"), receivedAt);
    }
}

/// <summary>One shelf cell; row 1 = top, col 1 = left; 0 = unknown.</summary>
public sealed record HandCell(int HandId, int Row, int Col);

/// <summary>Latest shelf_mapper result. Null in the snapshot when absent or stale.</summary>
public sealed record HandsView(bool Valid, bool Ambiguous, HandCell[] Hands, HandCell[] Candidates,
    string Detail, double DelayMs, double ReceivedAt, bool MultipleHands = false)
{
    public string Summary()
    {
        if (MultipleHands) return "Cells: ERROR — multiple hands";
        if (!Valid) return "Cells: unavailable";
        if (Ambiguous) return $"Cells: AMBIGUOUS ({Candidates.Count(c => c.Row > 0 && c.Col > 0)} candidates)";
        if (Hands.Length == 0) return "Cells: —";
        return "Cells: " + string.Join(", ", Hands.Select(h => $"R{h.Row}C{h.Col}"));
    }

    public static HandsView Parse(JsonElement message, double receivedAt)
    {
        HandCell[] Cells(string name) => message.GetProperty(name).EnumerateArray().Select(c => new HandCell(
            c.GetProperty("hand_id").GetInt32(), c.GetProperty("row").GetInt32(), c.GetProperty("col").GetInt32()))
            .ToArray();
        var hands = Cells("hands");
        var candidates = Cells("candidates");
        if (hands.Concat(candidates).Any(c => c.Row is < 0 or > 50 || c.Col is < 0 or > 50))
            throw new FormatException("Invalid shelf cell.");
        return new(message.GetProperty("valid").GetBoolean(), message.GetProperty("ambiguous").GetBoolean(),
            hands, candidates, message.GetProperty("detail").GetString() ?? "",
            message.GetProperty("y_minus_x_delay_s").GetDouble() * 1000, receivedAt,
            message.TryGetProperty("multiple_hands", out var multiple) && multiple.GetBoolean());
    }
}

public static class CurtainData
{
    public static double Now => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;

    public static AxisFrame Parse(JsonElement message, int expectedCount, double receivedAt)
    {
        int count = message.GetProperty("beam_count").GetInt32();
        if (count != expectedCount) throw new FormatException($"Expected {expectedCount} beams, received {count}.");
        var array = message.GetProperty("beams");
        if (array.GetArrayLength() != count) throw new FormatException("Incomplete beam list.");
        var readings = new BeamReading[count];
        foreach (var beam in array.EnumerateArray())
        {
            int index = beam.GetProperty("index").GetInt32();
            int health = beam.GetProperty("health").GetInt32();
            if (index < 0 || index >= count || readings[index] != null || health is < 0 or > 2)
                throw new FormatException("Invalid or duplicate beam index / health.");
            readings[index] = new(beam.GetProperty("blocked").GetBoolean(), health);
        }
        var stamp = message.GetProperty("header").GetProperty("stamp");
        long seconds = stamp.GetProperty("sec").GetInt64();
        long nanos = stamp.GetProperty("nanosec").GetInt64();
        if (seconds < 0 || seconds > int.MaxValue || nanos is < 0 or >= 1_000_000_000)
            throw new FormatException("Invalid ROS timestamp.");
        bool ossd = message.TryGetProperty("ossd_a", out var ossdA) && ossdA.ValueKind == JsonValueKind.True;
        return new(readings, checked(seconds * 1_000_000_000 + nanos), receivedAt, ossd);
    }
}
