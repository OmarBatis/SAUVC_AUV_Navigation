# Channel-major, synchronized float PCM. No source ID or ground-truth location.
std_msgs/Header header
float32 sample_rate
uint16 channels
uint32 samples_per_channel
float32[] samples
