using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace LightCurtainMonitor;

/// <summary>LATENCY mode: per-axis pipeline timing and GL-V minus GL-R hand events from latency_probe.</summary>
public sealed class LatencyPanel : Control
{
    private LatencyView? _view;
    private ShelfSnapshot? _snapshot;
    private readonly List<(string Kind, double Ms)> _history = [];
    private double _lastEntryCount = -1, _lastExitCount = -1;

    private static readonly IBrush Ink = Brush("#18212B"), Muted = Brush("#687481"), Grid = Brush("#E3E7EB"),
        XColor = Brush("#1D4ED8"), YColor = Brush("#B45309"), Entry = Brush("#16734B"), Exit = Brush("#7C3AED"),
        Panel = Brush("#F7F8FA");
    private static readonly Typeface Font = new("Inter, DejaVu Sans, sans-serif");
    private static readonly Typeface Bold = new("Inter, DejaVu Sans, sans-serif", FontStyle.Normal, FontWeight.Bold);
    private static readonly Typeface Mono = new("DejaVu Sans Mono, Consolas, monospace");

    public LatencyPanel() { Width = 760; Height = 735; }

    public void Clear()
    {
        _history.Clear();
        _lastEntryCount = _lastExitCount = -1;
        InvalidateVisual();
    }

    public void Update(ShelfSnapshot snapshot)
    {
        _snapshot = snapshot;
        _view = snapshot.Latency;
        if (_view is { } v)
        {
            Track(v, "entry", ref _lastEntryCount);
            Track(v, "exit", ref _lastExitCount);
        }
        InvalidateVisual();
    }

    private void Track(LatencyView v, string kind, ref double lastCount)
    {
        double count = v[$"{kind}_count"];
        if (lastCount >= 0 && count > lastCount)
        {
            _history.Add((kind, v[$"{kind}_last_ms"]));
            if (_history.Count > 60) _history.RemoveAt(0);
        }
        if (count < lastCount) _history.Clear();   // statistics were reset
        lastCount = count;
    }

    public override void Render(DrawingContext context)
    {
        context.FillRectangle(Brushes.White, new Rect(Bounds.Size));
        Text(context, "LATENCY", 24, 16, 20, Ink, Bold);
        if (_view is not { } v)
        {
            Text(context, "No /latency/stats: is latency_probe running?", 24, 56, 14, Muted);
            Text(context, "ros2 launch light_curtain desktop_monitor.launch.py   (start_latency:=true)", 24, 80, 12, Muted, Mono);
            return;
        }
        Text(context, "NON-SAFETY · times measured on the Jetson when each sample arrives", 140, 22, 11, Muted);

        // ---- Per-axis pipeline
        double y0 = 60;
        context.FillRectangle(Panel, new Rect(16, y0, 728, 190), 6);
        Text(context, "Per axis (median / p95 over the last 500 samples)", 32, y0 + 10, 13, Ink, Bold);
        string[] head = ["", "sample period", "read / sample age", "USB transfer", "pipeline (est.)"];
        double[] cols = [32, 150, 320, 490, 610];
        for (int i = 0; i < head.Length; i++) Text(context, head[i], cols[i], y0 + 38, 11, Muted);
        string xName = _snapshot?.X.Options.Name ?? "GL-R", yName = _snapshot?.Y.Options.Name ?? "GL-V";
        Row(context, y0 + 60, XColor, $"X {xName}",
            $"{Ms(v["x_period_ms"])} / {Ms(v["x_period_p95_ms"])}", $"{Ms(v["x_read_ms"])} / {Ms(v["x_read_p95_ms"])}",
            "—", Ms(v["x_pipeline_ms"]), cols);
        Row(context, y0 + 88, YColor, $"Y {yName}",
            $"{Ms(v["y_period_ms"])} / {Ms(v["y_period_p95_ms"])}", $"{Ms(v["y_read_ms"])} / {Ms(v["y_read_p95_ms"])}",
            Ms(v["y_transport_ms"]), Ms(v["y_pipeline_ms"]), cols);
        Text(context, "X: Modbus poll of the GC-1000. Y: ESP8266 IO-Link round, age of the PD sample when printed, USB serial line.",
            32, y0 + 122, 11, Muted);
        Text(context, "Pipeline = half a period (waiting for the next sample) + read + transfer. The curtains' own response time is not included;",
            32, y0 + 140, 11, Muted);
        Text(context, "the hand events below include everything.", 32, y0 + 156, 11, Muted);

        // ---- Hand events
        double y1 = y0 + 206;
        context.FillRectangle(Panel, new Rect(16, y1, 728, 130), 6);
        Text(context, "Hand events: GL-V time minus GL-R time (one hand in, then out)", 32, y1 + 10, 13, Ink, Bold);
        string[] eh = ["", "n", "median", "p95", "min", "max", "last"];
        double[] ec = [32, 140, 210, 310, 410, 510, 610];
        for (int i = 0; i < eh.Length; i++) Text(context, eh[i], ec[i], y1 + 38, 11, Muted);
        foreach (var (kind, brush, row) in new[] { ("entry", Entry, 0), ("exit", Exit, 1) })
        {
            double ry = y1 + 60 + row * 28;
            string[] cells = [kind == "entry" ? "entry (in)" : "exit (out)", $"{v[$"{kind}_count"]:0}",
                Ms(v[$"{kind}_median_ms"]), Ms(v[$"{kind}_p95_ms"]), Ms(v[$"{kind}_min_ms"]),
                Ms(v[$"{kind}_max_ms"]), Ms(v[$"{kind}_last_ms"])];
            for (int i = 0; i < cells.Length; i++)
                Text(context, cells[i], ec[i], ry, i == 2 ? 15 : 13, i == 0 ? brush : Ink, i == 2 ? Bold : (i == 0 ? Bold : Mono));
        }

        // ---- History strip
        double y2 = y1 + 146, h = 220, left = 72, right = 728, mid = y2 + 30 + h / 2;
        Text(context, "Last events (ms, + = GL-V later)", 32, y2, 13, Ink, Bold);
        Text(context, "● entry", 330, y2 + 2, 12, Entry, Bold);
        Text(context, "● exit", 400, y2 + 2, 12, Exit, Bold);
        double maxAbs = Math.Max(50, _history.Count > 0 ? _history.Max(e => Math.Abs(e.Ms)) : 50);
        maxAbs = Math.Ceiling(maxAbs / 50) * 50;
        double scale = (h / 2) / maxAbs;
        for (double t = -maxAbs; t <= maxAbs; t += maxAbs / 2)
        {
            double gy = mid - t * scale;
            context.DrawLine(new Pen(t == 0 ? Muted : Grid, t == 0 ? 1.2 : 1), new Point(left, gy), new Point(right, gy));
            Text(context, $"{t:+0;-0;0}", 26, gy - 7, 10, Muted, Mono);
        }
        double median = v["entry_median_ms"];
        if (v["entry_count"] > 0)
        {
            double my = mid - median * scale;
            context.DrawLine(new Pen(Entry, 1, new DashStyle([4, 4], 0)), new Point(left, my), new Point(right, my));
            Text(context, $"median {median:0} ms", right - 110, my - 16, 11, Entry);
        }
        double step = (right - left) / 60.0;
        for (int i = 0; i < _history.Count; i++)
        {
            var (kind, ms) = _history[i];
            double cx = left + step * (i + 0.5), cy = mid - Math.Clamp(ms, -maxAbs, maxAbs) * scale;
            context.DrawLine(new Pen(kind == "entry" ? Entry : Exit, 2), new Point(cx, mid), new Point(cx, cy));
            context.DrawEllipse(kind == "entry" ? Entry : Exit, null, new Point(cx, cy), 3.5, 3.5);
        }

        // ---- Footer
        double yf = y2 + h + 44;
        Text(context, v.Detail, 32, yf, 12, Ink);
        Text(context, $"CSV: {v.CsvPath}", 32, yf + 18, 11, Muted, Mono);
        Text(context, "Measure: put ONE hand through both curtains, hold ~1 s, take it out. Repeat 20+ times. Reset clears.",
            32, yf + 36, 11, Muted);
    }

    private static void Row(DrawingContext context, double y, IBrush color, string name, string period, string read,
        string transport, string pipeline, double[] cols)
    {
        Text(context, name, cols[0], y, 13, color, Bold);
        Text(context, period, cols[1], y, 13, Ink, Mono);
        Text(context, read, cols[2], y, 13, Ink, Mono);
        Text(context, transport, cols[3], y, 13, Ink, Mono);
        Text(context, pipeline, cols[4], y, 15, color, Bold);
    }

    private static string Ms(double value) => value.ToString("0.0", CultureInfo.InvariantCulture) + " ms";

    private static void Text(DrawingContext context, string text, double x, double y, double size, IBrush brush,
        Typeface? face = null) =>
        context.DrawText(new FormattedText(text, CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
            face ?? Font, size, brush), new Point(x, y));

    private static SolidColorBrush Brush(string color) => new(Color.Parse(color));
}
