# Timestamp is the time at which the first sample in this block was captured
# or handed to the playback device.
std_msgs/Header header

uint32 sample_rate
uint8 channels

# Supported encodings in this package:
#   pcm_s16le - signed 16-bit little-endian interleaved PCM
#   pcm_f32le - IEEE-754 float32 little-endian interleaved PCM
string encoding
uint8[] data
