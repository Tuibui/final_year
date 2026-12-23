# Latency measurement summary from latency_probe. NON-SAFETY.
std_msgs/Header header
# GL-V (Y) minus GL-R (X) detection time for single-hand events, milliseconds.
uint32 entry_count
float32 entry_median_ms
float32 entry_p95_ms
float32 entry_min_ms
float32 entry_max_ms
float32 entry_last_ms
uint32 exit_count
float32 exit_median_ms
float32 exit_p95_ms
float32 exit_min_ms
float32 exit_max_ms
float32 exit_last_ms
# Per-axis pipeline (median / p95 over the last samples), milliseconds.
float32 x_period_ms
float32 x_period_p95_ms
float32 x_read_ms
float32 x_read_p95_ms
float32 y_period_ms
float32 y_period_p95_ms
float32 y_read_ms
float32 y_read_p95_ms
float32 y_transport_ms
# Estimated host-side latency (wait for the next sample + read/transport), not
# including the light curtain's own response time.
float32 x_pipeline_ms
float32 y_pipeline_ms
string csv_path
string detail
