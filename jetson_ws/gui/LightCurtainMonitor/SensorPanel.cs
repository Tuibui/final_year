using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace LightCurtainMonitor;

/// <summary>Live values of the light curtains and of the camera, side by side. Neither uses the other.</summary>
public sealed class SensorPanel : Grid
{
    private readonly Side _xy = new("LIGHT CURTAINS / XY"), _hand = new("CAMERA / HAND DETECTION");
    private readonly ImageFrame _image = new() { Height = 270, Margin = new Thickness(0, 14, 0, 0) };

    public string XyTitle => _xy.Title;
    public string XyDetail => _xy.Detail;
    public string HandTitle => _hand.Title;
    public string HandDetail => _hand.Detail;

    public SensorPanel()
    {
        ColumnDefinitions = new("*,24,*");
        SetColumn(_hand, 2);
        _hand.Children.Add(_image);
        Children.Add(_xy);
        Children.Add(_hand);
    }

    public void Update(ShelfSnapshot state)
    {
        const string gray = "#5B6670", green = "#16734B", red = "#B42318", amber = "#B45309";
        string axes = $"{Axis(state.X)}\n{Axis(state.Y)}";
        if (state.Hands is not { Valid: true } hands)
            _xy.Show(red, "NO DATA", (state.Hands?.Detail ?? "shelf_mapper is not running") + "\n" + axes);
        else
        {
            var cell = hands.Hands.Concat(hands.Candidates).FirstOrDefault();
            string found = $"Row (GL-R): {Number(cell?.Row)}\nColumn (GL-V): {Number(cell?.Col)}\n{axes}";
            if (hands.MultipleHands) _xy.Show(red, "MULTIPLE HANDS", found);
            else if (hands.Hands.Length > 0) _xy.Show(green, $"R{cell!.Row}C{cell.Col}", found);
            else if (cell is not null) _xy.Show(amber, "NOT CONFIRMED", found);
            else _xy.Show(gray, "CLEAR", found);
        }

        if (state.Camera is not { Working: true } camera)
        {
            _hand.Show(red, "NO DATA", state.Camera?.Reason ?? "No result from the camera");
            _image.Show([]);
            return;
        }
        var boxes = camera.Boxes ?? [];
        string list = string.Join("\n", boxes.Select((b, i) =>
            $"Hand {i + 1}: confidence {b.Confidence * 100:0}%, x {b.X * 100:0}%, y {b.Y * 100:0}%"));
        bool seen = camera.Hands > 0 && camera.Steady;
        _hand.Show(seen ? green : gray, seen ? "HAND DETECTED" : "NO HAND",
            $"Hands: {camera.Hands}{(camera.Hands > 0 && !seen ? " (too brief or unsure, ignored)" : "")}\nResult delay: {camera.AgeMs:0} ms" + (list.Length > 0 ? "\n" + list : ""));
        _image.Show(boxes);
    }

    private static string Number(int? value) => value is > 0 ? $"{value}" : "—";

    private static string Axis(AxisView axis)
    {
        if (!axis.Live) return $"{axis.Options.Name}: {axis.Detail}";
        var blocked = Enumerable.Range(0, axis.Options.BeamCount).Where(i => axis.BeamState(i) == true)
            .Select(i => i + 1).ToArray();
        return $"{axis.Options.Name} blocked beams: {(blocked.Length == 0 ? "none" : string.Join(", ", blocked))}";
    }

    private sealed class Side : StackPanel
    {
        private readonly TextBlock _title = new() { FontSize = 44, FontWeight = FontWeight.Bold, Foreground = Brushes.White };
        private readonly TextBlock _detail = new() { FontSize = 20, LineHeight = 30, TextWrapping = TextWrapping.Wrap,
            Foreground = new SolidColorBrush(Color.Parse("#18212B")), Margin = new Thickness(0, 14, 0, 0) };
        private readonly Border _banner;

        public string Title => _title.Text ?? "";
        public string Detail => _detail.Text ?? "";

        public Side(string name)
        {
            _banner = new Border { CornerRadius = new CornerRadius(6), Padding = new Thickness(20, 18), Child = _title };
            Children.Add(new TextBlock { Text = name, FontSize = 14, FontWeight = FontWeight.SemiBold,
                Foreground = new SolidColorBrush(Color.Parse("#687481")), Margin = new Thickness(0, 0, 0, 6) });
            Children.Add(_banner);
            Children.Add(_detail);
        }

        public void Show(string color, string title, string detail)
        {
            _banner.Background = new SolidColorBrush(Color.Parse(color));
            _title.Text = title;
            _detail.Text = detail;
        }
    }

    /// <summary>Where the hand boxes are in the 16:9 camera image. The image itself is not shown.</summary>
    private sealed class ImageFrame : Control
    {
        private HandBoxView[] _boxes = [];
        public void Show(HandBoxView[] boxes) { _boxes = boxes; InvalidateVisual(); }

        public override void Render(DrawingContext context)
        {
            double width = Math.Min(Bounds.Width, Bounds.Height * 16 / 9), height = width * 9 / 16;
            context.DrawRectangle(new SolidColorBrush(Color.Parse("#EEF1F4")), new Pen(Brushes.Gray), new Rect(0, 0, width, height));
            foreach (var b in _boxes)
                context.DrawRectangle(new SolidColorBrush(Color.Parse("#4016734B")), new Pen(Brushes.Green, 2),
                    new Rect((b.X - b.Width / 2) * width, (b.Y - b.Height / 2) * height, b.Width * width, b.Height * height)
                        .Intersect(new Rect(0, 0, width, height)));
        }
    }
}
