using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace LightCurtainMonitor;

/// <summary>Time from the first image of the reaching hand to the confirmation, with recording to CSV.</summary>
public sealed class TimingPanel : Grid
{
    private static readonly string[] Columns = ["#", "Cell", "Hand → curtain", "Curtain → confirmed", "Hand → confirmed"];
    private const int Rows = 10;

    public Button Start { get; } = new() { Content = "Start recording", FontSize = 18, Padding = new Thickness(18, 8) };
    public Button Stop { get; } = new() { Content = "Stop and save", FontSize = 18, Padding = new Thickness(18, 8), IsEnabled = false };
    private readonly TextBlock _status = Text("", 15);
    private readonly TextBlock _big = Text("—", 60, true), _bigNote = Text("", 18);
    private readonly TextBlock[,] _cells = new TextBlock[Rows + 5, Columns.Length];
    public string Status => _status.Text ?? "";
    public string Big => _big.Text ?? "";
    public string BigNote => _bigNote.Text ?? "";
    public string Cell(int row, int column) => _cells[row, column].Text ?? "";

    public TimingPanel()
    {
        RowDefinitions = new("Auto,Auto,Auto,*");
        _status.VerticalAlignment = VerticalAlignment.Center;
        _status.TextWrapping = TextWrapping.Wrap;
        var bar = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 12, Children = { Start, Stop, _status } };
        var latest = new StackPanel { Margin = new Thickness(0, 14), Children = { Text("LATEST: HAND SEEN → CONFIRMED", 14, true), _big, _bigNote } };
        var table = new Grid { ColumnDefinitions = new("60,90,170,200,190") };
        for (int row = 0; row < Rows + 5; row++)
        {
            table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            for (int column = 0; column < Columns.Length; column++)
            {
                var text = _cells[row, column] = Text(row == 0 ? Columns[column] : "", 15, row == 0 || row > Rows);
                text.Margin = new Thickness(4, row == Rows + 1 ? 14 : 3, 4, 3);
                SetRow(text, row);
                SetColumn(text, column);
                table.Children.Add(text);
            }
        }
        string[] names = ["Mean", "SD", "Min", "Max"];
        for (int i = 0; i < 4; i++) _cells[Rows + 1 + i, 1].Text = names[i];
        var note = Text("All values in ms, correct picks of a set only. Confirmed: camera and light curtains agree on the hand and the cell. " +
            "The time does not wait for the hand to come out. The hand time is when its first image entered the Jetson; exposure, network and decoding are not included.", 12);
        note.TextWrapping = TextWrapping.Wrap;
        note.Margin = new Thickness(0, 14, 0, 0);
        Control[] parts = [bar, latest, table, note];
        for (int i = 0; i < parts.Length; i++) { SetRow(parts[i], i); Children.Add(parts[i]); }
    }

    public void Update(TimingRecorder recorder, string? error)
    {
        bool recording = recorder.Recording;
        var all = recorder.Results;
        Start.IsEnabled = !recording;
        Stop.IsEnabled = recording;
        _status.Text = error ?? (recording ? $"● RECORDING · {all.Length} picks · {System.IO.Path.GetFileName(recorder.Path)}" :
            recorder.Path.Length > 0 ? $"Saved {all.Length} picks: {recorder.Path}" : "Press Start recording, then pick a set on the CELLS page.");
        _status.Foreground = new SolidColorBrush(Color.Parse(recording || error != null ? "#B42318" : "#18212B"));
        var latest = recorder.Latest;
        _big.Text = latest is null ? "—" : $"{Ms(latest.HandToConfirmed)} ms";
        _bigNote.Text = latest is null ? "No successful pick yet" : latest.Cell;
        for (int i = 0; i < Rows; i++)
        {
            int index = all.Length - 1 - i;
            string[] values = index < 0 ? ["", "", "", "", ""] : [$"{index + 1}", all[index].Cell, Ms(all[index].HandToCurtain),
                Ms(all[index].CurtainToConfirmed), Ms(all[index].HandToConfirmed)];
            for (int c = 0; c < Columns.Length; c++) _cells[i + 1, c].Text = values[c];
        }
        var intervals = TimingRecorder.Intervals(all);
        for (int k = 0; k < intervals.Length; k++)
        {
            var v = intervals[k].Values;
            string[] stats = v.Length == 0 ? ["—", "—", "—", "—"] :
                [Ms(v.Average()), Ms(TimingRecorder.Deviation(v)), Ms(v.Min()), Ms(v.Max())];
            for (int s = 0; s < 4; s++) _cells[Rows + 1 + s, 2 + k].Text = stats[s];
        }
    }

    private static string Ms(double v) => v.ToString("0", CultureInfo.InvariantCulture);
    private static TextBlock Text(string text, double size, bool bold = false) => new()
    {
        Text = text, FontSize = size, FontWeight = bold ? FontWeight.SemiBold : FontWeight.Normal,
        Foreground = new SolidColorBrush(Color.Parse("#18212B"))
    };
}
