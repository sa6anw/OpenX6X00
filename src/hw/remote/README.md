# HW_BACKEND=remote: the X6200 as a head for a Hermes-Lite 2

The GUI drives a Hermes-Lite 2 at home through a server over UDP (`PROTOCOL.md` v0.2, port 50100,
meant to run inside WireGuard). **Transmit only through the server, only the digital apps.** The modem
key (`HW_MODEM`, which `tx_player.c` uses for FT8 and the other apps) becomes a `ptt_id` in STATE, and
`audio_play()` while it is keyed goes to the server as TXAUDIO (12 kHz PCM, `remote_tx.c`), paced to
real time as a sound card would. The server decides whether to key the HL2; the GUI shows TX only once
STATUS confirms this `ptt_id`, with the HL2's power and SWR. A session lost while keyed never
transmits again until the next press. PTT, tune and SWR scan stay refused, and no TX key ever reaches
the local radio, whose base stays in `voice_rec`.

## Parts

| File | What it does |
|---|---|
| `proto/rproto.[ch]` | The protocol: encode and decode, no sockets and no OpenX6X00 headers. The server uses the same pair. Tests: `proto/test_rproto.c` |
| `hw_remote.c` | `hw.h` for `radio.c`. Calls go on to the local radio, and the dial, mode and filter are kept for the server. The spectrum comes from the server's PSD rows. Every call returns at once, because `radio.c` holds its lock |
| `local.h`, `local_stub.c`, `local_x6200.c` | The local radio under the remote head: the stub on a PC, `hw_x6200.c` on the X6200, each included unchanged and renamed to `local_hw_*` |
| `remote_net.c` | The session: HELLO, then STATE 10 times a second and at once on change; STATUS, IQ and PSD come in. Nothing for 3 s means HELLO again |
| `remote_rx.c` | Demodulates the IQ window locally with liquid-dsp, to the speaker as a listener (`audio.h`). Also the S-meter. It stands in for WDSP until WDSP has been measured on the X6200 |
| `tools/fake_server.c` | A pretend server with a made-up 40 m band (CW 7.030, carriers 7.074 and 7.100, USB tones 7.150) |
| `tools/test_rx.c` | Demodulator test: a carrier gives the right tone and S-meter, and moving the window does not click |

## On this PC

Run these after `host/build.sh build` (for the dependencies):

```sh
host/remote.sh build              # build-remote/: the GUI and remote-fake-server
host/remote.sh test               # protocol + demodulator tests
host/remote.sh fake &             # the pretend server on 127.0.0.1:50100
host/remote.sh run                # the GUI against it; tune to 40 m
host/remote.sh run 10.0.0.2       # or against a real server
```

The server's address comes from `REMOTE_SERVER=host[:port]`, or from a line `server=host[:port]` in
`BOARD_DATA/remote.conf` (`/mnt/remote.conf` on the radio).

## How it fits the protocol

- **Window phase:** the head mixes by `(vfo - centre)` at each packet's absolute `first_tick`. If the
  server keeps section 7's mixer phase, every window then lands on the same phase. A moved window joins
  without a click, and nothing has to be carried across the move. This is the same result as section 7's
  θ correction, done without state. `tools/test_rx.c` checks it, and also checks that a real phase jump
  does show.
- **The waterfall:** `dsp_psd()` draws a row on the dial (pitfall 3 in HANDOFF.md). Until that takes a
  centre frequency, `remote_psd_take()` shifts each row onto the dial by whole bins. The waterfall can
  therefore be up to half a bin off: 375 Hz at 384 kHz, 47 Hz at 48 kHz.
- **Zoom:** the backend reports `HW_CAP_ZOOM` like the X6200, so `radio.c` sends the zoom as
  `HW_FFT_DEC`. That goes out as `psd_dec`.
- **No row from the server:** an empty row at -140 dBm every 100 ms keeps `radio.c`'s stream going and
  leaves the waterfall dark.

## Not done yet

- The X6200 build itself. `local_x6200.c` has not been compiled for the radio. The image's package
  (`x6200-gui` in the buildroot tree) still passes `HW_BACKEND=x6200`.
- `voice_rec` on the X6200: `hw_start()` sets `HW_RECORD`, but the speaker path in `play_mode_apply()`
  has not been checked on the radio.
- WDSP, NR and the GUI's own AGC settings. The AGC here is a plain peak AGC.
- The hand mic and the PTT button (Opus, PROTOCOL.md section 10).
- TX on the air: built, not yet tried. The server keeps it off until PROTOCOL.md section 11 has passed
  with a dummy load.
