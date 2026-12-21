using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace LightCurtainMonitor;

public sealed class ShelfView : Control
{
    private ShelfSnapshot? _snapshot;
    private static readonly IBrush Ink = Brush("#18212B"), Muted = Brush("#687481"),
        Line = Brush("#8C969F"), Yellow = Brush("#F4CA25"), Red = Brush("#B42318"),
        Green = Brush("#16734B"), Unknown = Brush("#B5BCC4"), ClearRay = Brush("#E1ECE5"),
        Emitter = Brush("#5D542E"), HandFill = Brush("#40B42318"), CandidateFill = Brush("#30D97706"),
        Amber = Brush("#B45309");
    private static readonly Typeface Font = new("Inter, DejaVu Sans, sans-serif");
    private static readonly Typeface Mono = new("DejaVu Sans Mono, Consolas, monospace");
    private const double Left = 112, Top = 105, Size = 520;

    public ShelfView()
    {
        Width = 760;
        Height = 735;
        PointerMoved += (_, e) =>
        {
            if (_snapshot is not { } state) return;
            var point = e.GetPosition(this);
            bool nearShelf = point.X >= 62 && point.X <= 704 && point.Y >= 54 && point.Y <= 710;
            if (!nearShelf) { ToolTip.SetTip(this, null); return; }
            int xDisplay = Math.Clamp((int)((point.Y - Top) / Size * state.X.Options.BeamCount), 0, state.X.Options.BeamCount - 1);
            int yDisplay = Math.Clamp((int)((point.X - Left) / Size * state.Y.Options.BeamCount), 0, state.Y.Options.BeamCount - 1);
            int x = state.X.Options.DisplayIndex(xDisplay), y = state.Y.Options.DisplayIndex(yDisplay);
            ToolTip.SetTip(this, $"X {state.X.Options.Name} beam {x + 1}: {Status(state.X.BeamState(x))}\n" +
                $"Y {state.Y.Options.Name} beam {y + 1}: {Status(state.Y.BeamState(y))}");
        };
    }

    /// <summary>Cell mode: shelf cells from shelf_mapper over the beams. Off = raw beams only.</summary>
    public bool CellMode { get; set; } = true;
    public int Rows { get; set; } = 5;
    public int Cols { get; set; } = 4;
    private double CellW => Size / Cols;
    private double CellH => Size / Rows;
    private bool Inside(int row, int col) => row >= 1 && row <= Rows && col >= 1 && col <= Cols;
    private Rect CellRect(int row, int col) => new(Left + (col - 1) * CellW, Top + (row - 1) * CellH, CellW, CellH);

    public void Update(ShelfSnapshot snapshot) { _snapshot = snapshot; InvalidateVisual(); }

    public override void Render(DrawingContext context)
    {
        base.Render(context);
        context.FillRectangle(Brushes.White, new Rect(Bounds.Size));
        if (_snapshot is not { } state) return;
        Text(context, $"Y TRANSMITTER ({state.Y.Options.Name})", Left + Size / 2, 29, 11, Ink, true, true);
        Text(context, $"X TX ({state.X.Options.Name})", 75, 80, 11, Ink, true, true);
        Text(context, "X RX", 669, 80, 11, Ink, true, true);

        if (CellMode) DrawPicks(context, state.Pick);
        if (CellMode) DrawCells(context, state.Hands, state.Pick);
        // Each received beam keeps its raw identity; the shelf cells come from shelf_mapper.
        DrawRays(context, state.Y, verticalRays: true, blockedOnly: false);
        DrawRays(context, state.X, verticalRays: false, blockedOnly: false);
        for (int edge = 0; edge <= Cols; edge++)
        {
            double offset = edge * CellW;
            context.DrawLine(new Pen(Line, edge == 0 || edge == Cols ? 1.5 : 1),
                new Point(Left + offset, Top), new Point(Left + offset, Top + Size));
        }
        for (int edge = 0; edge <= Rows; edge++)
        {
            double offset = edge * CellH;
            context.DrawLine(new Pen(Line, edge == 0 || edge == Rows ? 1.5 : 1),
                new Point(Left, Top + offset), new Point(Left + Size, Top + offset));
        }

        DrawRays(context, state.Y, verticalRays: true, blockedOnly: true);
        DrawRays(context, state.X, verticalRays: false, blockedOnly: true);

        DrawBar(context, state.X, new Rect(62, Top, 26, Size), vertical: true, receiver: false);
        DrawBar(context, state.X, new Rect(656, Top, 26, Size), vertical: true, receiver: true);
        DrawBar(context, state.Y, new Rect(Left, 55, Size, 26), vertical: false, receiver: false);
        DrawBar(context, state.Y, new Rect(Left, 649, Size, 26), vertical: false, receiver: true);

        for (int raw = 0; raw < state.X.Options.BeamCount; raw++)
        {
            double y = Top + (state.X.Options.DisplayIndex(raw) + 0.5) * Size / state.X.Options.BeamCount;
            Text(context, $"{raw + 1:00}", 46, y - 4, 7.5, Muted, true, true);
            Text(context, $"{raw + 1:00}", 699, y - 4, 7.5, Muted, true, true);
        }
        for (int raw = 0; raw < state.Y.Options.BeamCount; raw++)
        {
            double x = Left + (state.Y.Options.DisplayIndex(raw) + 0.5) * Size / state.Y.Options.BeamCount;
            Text(context, $"{raw + 1:00}", x, 89, 7.5, Muted, true, true);
            Text(context, $"{raw + 1:00}", x, 685, 7.5, Muted, true, true);
        }
        Text(context, $"Y RECEIVER ({state.Y.Options.Name})", Left + Size / 2, 709, 11, Ink, true, true);
    }

    private void DrawCells(DrawingContext context, HandsView? hands, PickView? pick)
    {
        if (hands is not { Valid: true, MultipleHands: false }) return;
        foreach (var c in hands.Candidates.Where(c => Inside(c.Row, c.Col)))
        {
            var rect = CellRect(c.Row, c.Col);
            context.FillRectangle(CandidateFill, rect);
            context.DrawRectangle(new Pen(Amber, 2, new DashStyle([4, 3], 0)), rect.Deflate(2));
            Text(context, "?", rect.Center.X, rect.Center.Y - 14, 22, Amber, false, true);
        }
        foreach (var h in hands.Hands.Where(h => Inside(h.Row, h.Col)))
        {
            var rect = CellRect(h.Row, h.Col);
            string name = $"R{h.Row}C{h.Col}";
            if (pick is not null && pick.Expected.Contains(name) && !pick.Done.Contains(name) && !pick.Wrong.Contains(name))
            {
                context.DrawRectangle(new Pen(Green, 3), rect.Deflate(2));
                continue;
            }
            context.FillRectangle(HandFill, rect);
            context.DrawRectangle(new Pen(Red, 3), rect.Deflate(2));
            Text(context, $"R{h.Row}C{h.Col}", rect.Center.X, rect.Center.Y - 12, 18, Red, true, true);
        }
    }

    private static readonly IBrush PickFill = Brush("#C7EBCF"),
        WrongFill = Brush("#55B42318");

    /// <summary>Green cells have planned reaches remaining; completed cells turn off.</summary>
    private void DrawPicks(DrawingContext context, PickView? pick)
    {
        if (pick is null) return;
        Rect? RectOf(string name) => PickView.Cell(name) is { } c && Inside(c.Row, c.Col) ? CellRect(c.Row, c.Col) : null;
        foreach (string name in pick.Expected)
            if (RectOf(name) is { } r)
            {
                bool done = pick.Done.Contains(name);
                var quantity = pick.Progress?.FirstOrDefault(p => p.Cell == name);
                if (!done)
                {
                    context.FillRectangle(PickFill, r.Deflate(3));
                    context.DrawRectangle(new Pen(Green, 2.5), r.Deflate(5));
                }
                Text(context, name, r.X + 9, r.Y + 7, 11, done ? Muted : Green, true, false);
                if (quantity is not null)
                {
                    Text(context, done ? "DONE" : $"Take {quantity.NextQuantity} pcs",
                        r.Center.X, r.Center.Y - 11, 16, done ? Muted : Ink, false, true);
                    Text(context, $"{quantity.Picked}/{quantity.Quantity} pcs · {quantity.ReachesDone}/{quantity.Reaches} reaches",
                        r.Center.X, r.Bottom - 23, 10, done ? Muted : Green, false, true);
                }
                else
                    Text(context, done ? "DONE" : "Pick", r.Center.X, r.Center.Y - 10, 15,
                        done ? Muted : Ink, false, true);
            }
        foreach (string name in pick.Wrong)
            if (RectOf(name) is { } r)
            {
                context.FillRectangle(WrongFill, r);
                context.DrawLine(new Pen(Red, 3), r.TopLeft + new Vector(10, 10), r.BottomRight - new Vector(10, 10));
                context.DrawLine(new Pen(Red, 3), r.TopRight + new Vector(-10, 10), r.BottomLeft + new Vector(10, -10));
                Text(context, pick.Done.Contains(name) ? "EXTRA" : "WRONG", r.Center.X, r.Bottom - 22, 11, Red, true, true);
            }
    }

    private static void DrawRays(DrawingContext context, AxisView axis, bool verticalRays, bool blockedOnly)
    {
        for (int raw = 0; raw < axis.Options.BeamCount; raw++)
        {
            bool? blocked = axis.BeamState(raw);
            if (blocked == null || blocked.Value != blockedOnly) continue;
            double offset = (axis.Options.DisplayIndex(raw) + 0.5) * Size / axis.Options.BeamCount;
            var pen = new Pen(blocked.Value ? Red : ClearRay, blocked.Value ? 1.3 : 0.6);
            context.DrawLine(pen, verticalRays ? new Point(Left + offset, Top) : new Point(Left, Top + offset),
                verticalRays ? new Point(Left + offset, Top + Size) : new Point(Left + Size, Top + offset));
        }
    }

    private static void DrawBar(DrawingContext context, AxisView axis, Rect bar, bool vertical, bool receiver)
    {
        context.FillRectangle(Yellow, bar);
        context.DrawRectangle(new Pen(Ink, 1), bar);
        double pitch = (vertical ? bar.Height : bar.Width) / axis.Options.BeamCount;
        for (int raw = 0; raw < axis.Options.BeamCount; raw++)
        {
            double offset = axis.Options.DisplayIndex(raw) * pitch;
            bool? blocked = axis.BeamState(raw);
            IBrush color = !receiver ? Emitter : blocked == null ? Unknown : blocked.Value ? Red : Green;
            Rect led = vertical
                ? new Rect(bar.X + 5, bar.Y + offset + 1.5, bar.Width - 10, Math.Max(1, pitch - 3))
                : new Rect(bar.X + offset + 1.5, bar.Y + 5, Math.Max(1, pitch - 3), bar.Height - 10);
            context.FillRectangle(color, led);
            if (receiver)
                Text(context, blocked == null ? "—" : blocked.Value ? "1" : "0", led.Center.X,
                    led.Center.Y - 3.5, 6.5, blocked == null ? Ink : Brushes.White, true, true);
        }
    }

    private static string Status(bool? blocked) => blocked == null ? "— / unavailable" : blocked.Value ? "1 / blocked" : "0 / clear";
    private static SolidColorBrush Brush(string color) => new(Color.Parse(color));
    private static void Text(DrawingContext context, string value, double x, double y,
        double size, IBrush color, bool mono = false, bool centered = false)
    {
        var text = new FormattedText(value, System.Globalization.CultureInfo.InvariantCulture,
            FlowDirection.LeftToRight, mono ? Mono : Font, size, color);
        context.DrawText(text, new Point(centered ? x - text.Width / 2 : x, y));
    }
}
