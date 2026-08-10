# MiniCPM Realtime ROS 2 node

ROS 2 Humble C++ implementation of the robot-side audio path:

```text
HUAWEI mic (16 kHz/4 ch) -> /audio/mic -> WebRTC AEC3 -> local FSMN-VAD
                                      |                 |
                                      +--> MiniCPM Gateway (force_listen)
                                                        |
HUAWEI speaker (48 kHz/2 ch) <- /audio/playback <- audio delta+
      +----------------> /audio/render_reference -> AEC far-end input
```

The implementation follows the current OpenBMB MiniCPM-o-Demo Realtime API:

- WSS endpoint: `/v1/realtime?mode=audio`
- uplink: 16 kHz mono little-endian float32 PCM, Base64 encoded
- downlink: 24 kHz mono little-endian float32 PCM, Base64 encoded
- AEC: WebRTC APM/AEC3, 16 kHz mono, 160 samples per 10 ms frame

## Nodes

`audio_manager_node` opens ALSA capture and playback. It publishes microphone
PCM16 and continuously publishes the exact mono PCM block handed to ALSA
playback (including silence) as the AEC render reference.

Capture and playback have independent ALSA contracts and are explicitly pinned
to `hw:CARD=Joy,DEV=0`. Hardware probing established that this Sound Joy accepts
16 kHz/4-channel PCM16 capture and 48 kHz/stereo PCM16 playback. MiniCPM's
24 kHz mono output is resampled once to the native 48 kHz rate, then duplicated
to both hardware channels. ALSA uses a 10 ms period and 50 ms hardware buffer.

Do not replace these device names with `default`: after a USB disconnect,
PulseAudio was observed silently routing `default` to the laptop codec while
retaining a stale HUAWEI default-device name.

Playback accumulates `playback_start_buffer_ms` of real queued audio (200 ms by
default) before the first block and after a queue underflow. This absorbs Gateway jitter
instead of repeatedly inserting short silence blocks between audio chunks.
The node reports queue depth, underflow count, completed gap count/duration,
and overflow drops every five seconds. Blocking ALSA read/write calls provide
the audio clock; the node does not sleep for another 10 ms after each call.
Statistics also expose ALSA recoveries, short writes, and drained final partial
periods. A partial period is immediately zero-padded instead of being retained
and replayed at the beginning of the next response.

`minicpm_realtime_node` resamples both streams to 16 kHz, runs WebRTC AEC3,
chunks clean audio into one-second float32 messages, and owns the Gateway
WebSocket session.

## Realtime barge-in

The barge-in path deliberately splits fast local action from cloud model state:

```text
AEC-clean 16 kHz PCM
  -> local FunASR FSMN-VAD (200 ms window, 150 ms activation)
  -> /audio/playback_clear                 # stop locally now
  -> input.append(force_listen=true)       # switch MiniCPM to listen
  -> response.output.delta(kind=listen)    # cloud confirmation
  -> release after 600 ms user silence
```

While barge-in is active, old MiniCPM audio deltas are discarded so they cannot
refill the cleared speaker queue. If the Gateway does not confirm `listen`
within `barge_in_cloud_timeout_ms`, suppression is released with a warning so
the system cannot remain muted forever.

The VAD is the same local FSMN model/runtime used by voicews. The ASR service on
port 9000 exposes offline recognition, not a streaming VAD endpoint, so it is
not placed in the time-critical interruption loop. The cloud collaboration is
performed through MiniCPM's existing `force_listen` field.

Important topics:

- `/audio/playback_active` (`std_msgs/Bool`): whether real queued speech is
  currently being handed to ALSA.
- `/audio/playback_clear` (`std_msgs/Empty`): clear software queue, reset its
  resampler, and drop/prepare the ALSA playback buffer.
- `/minicpm/status`: includes `barge_in_started`, `model_listening`, and
  `barge_in_finished:<reason>`.

## Session state machine

The current state is published on `/minicpm/state` as one of:

```text
DISCONNECTED -> CONNECTING -> WAIT_QUEUE -> INITIALIZING
             -> WAIT_SESSION -> RUNNING -> CLOSING -> DISCONNECTED
```

Audio is uploaded only in `RUNNING`. On process shutdown, the node sends
`session.close`, enters `CLOSING`, and waits briefly for `session.closed`.

## Build

System dependencies used by this checkout are ROS 2 Humble, ALSA, Boost,
OpenSSL, JsonCpp, SpeexDSP, WebRTC Audio Processing 1.x, and the voicews FunASR
runtime/model. The local WebRTC
APM 1.3 prefix defaults to:

```text
/home/wzc/third_party/webrtc-audio-processing-1.3/install
```

Override it at configure time with `-DWEBRTC_APM_PREFIX=/your/prefix`.
The FunASR root defaults to
`/home/wzc/projects/RobotPro/voiceInterrupt/voicews/my_funasr_demo` and can be
overridden with `-DFUNASR_ROOT=/your/my_funasr_demo`.

```bash
cd /home/wzc/projects/RobotPro/voiceInterrupt/MiniCPM_Node
source /opt/ros/humble/setup.bash
colcon build --packages-select minicpm_realtime --symlink-install
```

## Run

Edit `config/minicpm_realtime.yaml` if the ALSA device names differ, then run:

```bash
./start_minicpm.sh
```

The launcher verifies that both HUAWEI playback and capture endpoints exist and
sets the tested hardware PCM volume to 58%. It exits instead of falling back to
another sound card. Override the level when needed:

```bash
HUAWEI_PLAYBACK_VOLUME_PERCENT=50 ./start_minicpm.sh
```

To connect only the Gateway node while another audio manager supplies the ROS
topics:

```bash
./start_minicpm.sh use_audio_manager:=false
```

Useful observations:

```bash
source install/setup.bash
ros2 topic echo /minicpm/state
ros2 topic echo /minicpm/text
ros2 topic hz /audio/mic
ros2 topic hz /audio/render_reference
ros2 topic hz /audio/aec
ros2 topic echo /audio/playback_active
ros2 topic echo /minicpm/status
```

At startup, first verify that the negotiated line is equivalent to:

```text
capture=hw:CARD=Joy,DEV=0 16000 Hz/4 ch period=160 buffer=800 frames
playback=hw:CARD=Joy,DEV=0 48000 Hz/2 ch period=480 buffer=2400 frames
```

During a successful interruption the essential log order is:

```text
BARGE_IN_START
Playback cleared immediately
BARGE_IN: cloud acknowledged listen state
BARGE_IN_END: cloud_listen_confirmed
```

If speech causes false triggers, increase `barge_in_min_rms` gradually (for
example `0.008 -> 0.012`). If speaking close to the microphone is missed, lower
it gradually. Do not tune this threshold before confirming that AEC receives a
continuous final render reference.

## ROS audio contract

All three audio topics use `minicpm_realtime/msg/AudioFrame`. Inputs accept
`pcm_s16le` or `pcm_f32le`, any positive sample rate, and one or more
interleaved channels. The realtime node downmixes to mono and resamples to the
fixed 16 kHz AEC/model input rate.

For effective barge-in, `/audio/render_reference` must represent the final PCM
actually sent to the speaker, not an earlier TTS buffer. It must also continue
publishing zero frames during silence so capture and render stay in cadence.

`verify_tls` is false by default because the LAN demo commonly presents a
self-signed certificate on an IP address. For production, install the trusted
CA/certificate and enable verification.
# MiniCPM_Node
