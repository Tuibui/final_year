# Pipeline timing of one curtain, published with each new sample.
std_msgs/Header header          # stamp = when the sample reached the host
float32 period_ms               # time between samples (GL-R poll interval / ESP round period)
float32 read_ms                 # GL-R: Modbus read duration. GL-V: age of the PD sample when printed on the ESP
float32 transport_ms            # GL-V: USB serial time of the line. GL-R: 0 (inside read_ms)
