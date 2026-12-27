# btspk

Play whatever sndio is playing on a Bluetooth device, from OpenBSD.

`btspk` is a small A2DP *source*. It talks raw HCI to the Bluetooth
controller of an Intel wireless card through `ugen(4)`, implements just enough
L2CAP and AVDTP to open a stream, encodes audio with libsbc, and sends it to the speaker. OpenBSD has
no Bluetooth stack, so everything from the USB transfers up to the RTP
packets is in this program.

It was written on a system with an Intel Wireless-AC 7260. The goal is to
support all the Intel wireless devices handled by `iwm(4)`. See
[Limitations](#limitations).

## Contents

- [Requirements](#requirements)
- [Build](#build)
- [Usage](#usage)
- [Typical session](#typical-session)
- [Reading the `-v` output](#reading-the--v-output)
- [Design](#design)
- [Logic](#logic)
- [Security model](#security-model)
- [Troubleshooting](#troubleshooting)
- [Limitations](#limitations)

## Requirements

- OpenBSD, with the controller attached as `ugen(4)`.
- An Intel Bluetooth controller (vendor ID `0x8087`), the Bluetooth half of
  an `iwm(4)` wireless card. Today that means the legacy ROM generation:
  the 7260 and the 7265 (hardware variants `0x07` and `0x08`). `btspk`
  refuses other vendors, and names the problem for newer variants.
- The Intel firmware patch file for your controller, for example
  `ibt-hw-37.7.10-fw-1.80.2.3.d.bseq` (from linux-firmware). Run `info` to
  see the name your controller wants.
- `libsbc`, installed from the libsbc port included with `btspk` (see
  [Build](#build)), and `sndio` (`-lsbc -lsndio -lpthread`, headers in
  `/usr/local/include`).
- `doas`: `btspk` opens the USB device as root, then drops to the invoking
  user (taken from `DOAS_USER`).
- A running `sndiod` with its monitor device (`snd/mon`, the default
  source), or another `snd/` device that delivers the audio to send.

## Build

`btspk` needs `libsbc`, which is not in the base system. The libsbc port
included with `btspk` has to be copied to `/usr/ports/mystuff/audio/libsbc`
and installed first:

```sh
doas mkdir -p /usr/ports/mystuff/audio
doas cp -R <included libsbc port> /usr/ports/mystuff/audio/libsbc
cd /usr/ports/mystuff/audio/libsbc && doas make install
```

Then build `btspk`:

```sh
make obj
make
```

## Usage

```
btspk [-qv] [-f patch.bseq] [-u unit] info | reset | scan | upload
btspk [-qv] [-F ms] [-b ms] [-d device] [-f patch.bseq] [-n frames]
      [-p bitpool] [-u unit] play bdaddr
```

### Commands

| Command | What it does |
|---|---|
| `info` | Print the controller's hardware, firmware and patch level, and the patch file name it expects. |
| `upload` | Load the `.bseq` patch given with `-f` and activate it. |
| `reset` | Reset the controller and deactivate any patch. |
| `scan` | Inquire for nearby devices and print address, class and name. |
| `play bdaddr` | Connect to the device, negotiate A2DP and stream until Ctrl-C. |

`play` also applies `-f` first if the controller isn't patched yet.

### Options

| Option | Meaning | Default |
|---|---|---|
| `-f file` | Intel patch (`.bseq`) to load. | none |
| `-u unit` | USB `ugen` unit number. | 0 |
| `-d device` | sndio device to capture, must start with `snd/`. | `snd/mon` |
| `-F ms` | Automatic flush timeout, 0 to 1000. Late media packets are dropped after this long. `0` disables flushing. | 100 |
| `-b ms` | Audio capture buffer, 20 to 60000. More buffer is more delay and more tolerance. | 60 |
| `-n frames` | SBC frames per packet, 1 to 15. | 4 |
| `-p bitpool` | SBC bitpool, 2 to 53. Refused if the speaker doesn't accept it. | speaker's maximum, up to 53 |
| `-q` | Quiet: suppress warnings and status. | off |
| `-v` | Verbose: HCI, L2CAP and AVDTP trace, plus a stream heartbeat. | off |

### Files

- `~/.btspk/keys`: stored link keys, one per line, mode 0600 in a 0700
  directory. Format: `aa:bb:cc:dd:ee:ff <32 hex digit key> <2 hex digit type>`.
  Delete a line to forget a pairing.
- `~/.sndio/`: used for the sndio cookie (created if missing).

## Typical session

```sh
doas ./obj/btspk -v info                       # which patch file do I need?
doas ./obj/btspk -v -f ibt-hw-37.7.10-fw-1.80.2.3.d.bseq upload
doas ./obj/btspk -v scan                       # speaker in pairing mode
doas ./obj/btspk -v -p 40 play 04:fe:a1:8c:3a:fb
```

The patch lives in the controller's RAM, so it is lost on power-off. Pass
`-f` to `play` (or run `upload`) after a cold boot. The first `play` pairs
(the speaker must be in pairing mode); later runs reuse the stored key.

## Reading the `-v` output

Trace lines show `tag code: bytes` for each HCI command (`cmd`), HCI event
(`evt`), L2CAP signalling PDU (`l2cap-tx`, `l2cap-rx`) and AVDTP message
(`avdtp-tx`, `avdtp-rx`). Link keys are never printed. Media packets are not
traced.

While streaming, every 5 seconds:

```
stream: 469 packets sent, 0 idle waits; ACL: waited 0 ms (0), credits min 1 of 5
```

| Field | Meaning |
|---|---|
| `packets sent` | Media packets in the window. At 48 kHz with 4 frames per packet the exact rate is 93.75 per second, so 469 per window. |
| `idle waits` | Times the sender found no audio ready. Nonzero for a while at start-up is normal. Persistently high means sndio isn't delivering audio. |
| `ACL waited ms (n)` | Time and count spent waiting for the controller to return buffer slots. High values mean the radio link is slow (interference, distance). |
| `credits min a of b` | Fewest free controller slots in the window, out of all `b`. Touching 0 means the controller was saturated. |

## Design

### Overview

```
  sndio (snd/mon)
        |  PCM
        v
  [capture thread]  --- SBC encode + RTP --->  [packet queue, 8 slots]
                                                       |
                                                       v
  [main thread]  <---- event pump ----  pull packet, L2CAP send, ACL queue
        |   HCI commands / ACL data                    |
        v                                              v
  hci_l2cap.c  -- ugen control / bulk write --> [ugen(4)] --> Intel controller --> radio
        ^                                              |
        |  events (interrupt endpoint)                 |
  [bulk reader thread] <---- ACL data (bulk in) -------+
```

A separate **helper process**, forked after privileges are dropped, performs
the control-transfer ioctls that send HCI commands (see
[Security model](#security-model)).

### Source layout

| File | Role |
|---|---|
| `main.c` | Option parsing, startup order, privilege drop, `unveil(2)`/`pledge(2)`, signals. |
| `usb.c` | `ugen(4)` endpoints, the ioctl helper process and its allow-list, the ACL bulk reader thread, reopen after a controller reset. |
| `hci_l2cap.c` | HCI commands and events, the event pump, ACL queueing and flow control, L2CAP signalling and channels, link setup, scan. |
| `avdtp.c` | One AVDTP command/response exchange on the signalling channel. |
| `audio.c` | A2DP negotiation, SBC configuration, the capture thread, encoding, RTP, the stream loop. |
| `intel.c` | Intel version query, `.bseq` firmware validation and upload, reset, event mask. |
| `util.c` | Link-key storage, trace output, address parsing, small helpers. |
| `state.c` | Globals shared between files. State used by one file lives in that file. |
| `btspk.h` | Constants (HCI/L2CAP/AVDTP/Intel opcodes and timeouts), structures, shared declarations. |

### Threads and processes

| Context | Does |
|---|---|
| Main thread | All HCI/L2CAP/AVDTP logic. The only thread that sends commands or ACL data. It pumps events after every media packet and while waiting for replies. |
| Bulk reader thread | Blocks on the ACL bulk-in endpoint and appends data to a mutex-protected buffer that the main thread parses. |
| Capture thread | Reads PCM from sndio in non-blocking mode and encodes SBC frames into the queue. Wakes on a stop pipe at shutdown. |
| Helper process | Holds the USB control descriptor and performs vetted `USB_DO_REQUEST` ioctls on behalf of the main process. |

Because only the main thread touches protocol state, there are no locks
around it. The only shared structures are the packet queue (mutex and
condition variable) and the ACL receive buffer (mutex).

### Design choices

- **One thread of protocol logic.** Replies are produced while events are
  processed, so PDUs created inside the event pump are *deferred* and flushed
  after the pump finishes. That keeps ordering stable and prevents re-entrancy.
- **Time is driven by the audio source.** Packets go out as soon as the
  capture thread has encoded them, so sndio's clock paces the stream.
- **Drop late data, never build latency.** Media packets are marked
  flushable and the controller drops them after the flush timeout. Signalling
  packets are not flushable.
- **Fail loudly on security problems.** No encryption, a short key, or lost
  encryption ends the session.
- **Bounded everything.** Queues, timeouts, reply rates and event sizes have
  fixed limits. A confused or hostile peer can end the session but not
  exhaust memory.

## Logic

### 1. Startup order

`main()` does things in this order, and the order matters:

1. Parse options, validate the command, and install signal handling:
   SIGINT, SIGTERM and SIGHUP only set a `quit` flag; SIGPIPE is ignored.
2. Register `disconnect()` with `atexit(3)` so every exit path tidies up.
3. Open the `ugen` unit as root and check the vendor is Intel.
4. Run `intel_setup()` (version, optional patch). Still root, because it
   reads the firmware file and sends vendor commands.
5. Raise priority (`play` only; needs root), then drop privileges to the
   `DOAS_USER` account.
6. For `play`, prepare the key directory and the sndio directory. Then
   `unveil(2)` only what is needed (nothing at all for `scan`) and lock it.
7. Start the helper process, then `pledge(2)`.
8. `hci_init()`, then `scan()` or `play()`.

### 2. Controller initialisation (`hci_init`)

- Start the bulk reader thread, then HCI Reset.
- Set the event mask to the 15 events the program handles.
- Enable Secure Simple Pairing. This is mandatory: if refused, `btspk`
  stops rather than run in an insecure mode.
- Enable Secure Connections host support. Optional: a controller that
  predates it only produces a warning.
- Read the buffer sizes: the ACL packet length (limit for one fragment) and
  the number of ACL buffer slots, which become the flow-control credits.

### 3. Intel firmware (`intel.c`)

This flow is for Intel's ROM-based controllers, the 7260 and 7265 among them: they run
from ROM until patched, and the patch lives in RAM. The sequence follows
Linux's `btintel.c`.

0. Send an HCI Reset first: these ROMs can mishandle any other first command.
1. Read the version (`fc05`). The reply carries hardware and firmware IDs
   and the patch number, which builds the expected file name
   `ibt-hw-<hw>-fw-<fw>.bseq`. A different name only produces a warning.
2. If already patched, nothing to do. If not patched and no `-f` was given,
   `btspk` warns "running unpatched ROM" and carries on.
3. Enter manufacturer mode (`fc11 01 00`).
4. Validate the whole `.bseq` file *before* sending anything. Each record is
   one command followed by its expected events. Only vendor-group opcodes
   (OGF `0x3f`) are accepted, because this step runs as root.
5. Replay the records. Each command's reply is matched against the file's
   expected event. The file itself leaves manufacturer mode near its end.
6. Send the exit command with "reset and activate patches" (`fc11 00 02`).
7. **Wait for the controller to come back.** After a reset the controller may
   never reply and may leave the USB bus and re-enumerate. The code:
   - waits up to 1 s for the device to disappear if it answered, up to 10 s
     if it stayed silent, and sends nothing meanwhile (a control request to a
     controller that is about to detach can block for good);
   - closes the revoked descriptors and reopens the same `ugen` unit, checking
     the vendor again;
   - polls the version until it answers.
8. Verify the patch number is non-zero, set the Intel event mask (`fc52`), and
   leave manufacturer mode.

`reset` is the same dance with "reset, deactivate patches" and verifies the
patch number is zero.

### 4. Commands, events and the pump

`hci_exchange(opcode, params, plen, timeout, flags)` is the one place that
sends a command and waits for its reply. It records the expected opcode; the
event handler sets `command_done` and the status when a Command Complete or
Command Status for that opcode arrives. Flags select two variations: keep
waiting after Ctrl-C (`HCI_X_NOQUIT`, used where a half-finished exchange
would leave the controller in manufacturer mode) and treat a failed USB
request as non-fatal (`HCI_X_SOFT`, used while the controller is resetting).

`pump(ms)` is the event loop. It polls the event endpoint, reads events,
reads ACL data parsed from the bulk buffer, flushes queued ACL packets, and
dispatches each event. Buffered events are dispatched before more are read,
so a burst cannot overflow the 1 KB buffer.

### 5. Link setup (`link_up`)

1. **Create connection** to the speaker: basic and EDR packet types allowed,
   no role switch, so `btspk` stays central.
2. **Authenticate.** The controller asks for the stored link key
   (`Link Key Request`). If there is one for this address it is returned;
   otherwise a negative reply starts pairing.
3. **Pairing** is Secure Simple Pairing with IO capability NoInputNoOutput and
   general bonding, so it is *Just Works*: every request is accepted
   automatically.
4. **Link key notification.** Only *unauthenticated combination* keys (P-192
   or P-256) are accepted and saved. Any other type is rejected: the stored
   copy is removed and the controller is told to delete it.
5. **Encryption** is switched on and must succeed.
6. **Key size** is read back and must be at least 128 bits.
7. **Flush timeout** is written to the controller (`-F`, default 100 ms).

If encryption is lost after this point, the session ends.

### 6. ACL transmit and flow control

The controller has a few ACL buffer slots (5 on the 7260), each up to
the ACL packet length. The program mirrors them as **credits**:

- A PDU is split into fragments no larger than the controller's packet length
  and appended to a 64-fragment queue. The first fragment carries the
  start-of-PDU flag, the rest continuation.
- Each fragment written uses one credit. When credits run out, fragments wait
  in the queue.
- *Number Of Completed Packets* events return credits (clamped so a buggy
  controller cannot create credits from nothing). Packets the controller
  flushed are also reported as completed.
- `acl_send()` blocks until its data has been written. If nothing moves for
  25 seconds (longer than the link supervision timeout) it exits with
  "controller stopped returning ACL credits".

PDUs produced while events are being processed go to a separate deferral
queue and are moved to the main queue after the pump. Replies a peer can
provoke at will (echo, info, connect/disconnect responses, rejects) are
dropped once half the deferral queue is full, so a flood cannot abort the
connection.

### 7. L2CAP

- One signalling channel (CID 1) carries commands. Request ids rotate; a
  request is retried up to three times; a "pending" connect response extends
  the wait.
- `btspk` opens two channels to PSM `0x0019` (AVDTP): one for signalling,
  one for media. Each is configured in both directions: our MTU option goes
  out, the peer's MTU option sets the maximum size we send.
- Peer configuration requests: MTU and Flush Timeout options are accepted,
  unknown *hint* options ignored, unknown *mandatory* options answered with
  "unknown option". A continuation flag asks the peer for the rest.
- Anything else the peer asks for (SDP, AVCTP) is refused with "PSM not
  supported". Echo and information requests are answered.
- A disconnect of the media channel ends the stream even if the link stays up.

### 8. AVDTP and A2DP setup

On the signalling channel, in order:

1. **Discover** the speaker's endpoints and pick the first free sink.
2. **Get capabilities** and find the SBC capability.
3. **Choose a configuration**: 48 kHz if offered (else 44.1 kHz); joint
   stereo if offered (else stereo); 16 blocks, 8 subbands, loudness
   allocation; bitpool = the speaker's maximum capped at 53, or `-p`. A
   request outside the speaker's range is an error.
4. **Set configuration**, then **Open**.
5. Connect the **media channel**, then **Start**.

Responses are matched by transaction label and signal id. An AVDTP *Reject*
is reported with its error code (for Set Configuration and Start the code
follows the failed item). Commands the speaker sends (Delay Report, Suspend,
and so on) get a General Reject. On exit, **Close** is sent.

### 9. Streaming (`stream` in `audio.c`)

- sndio is opened non-blocking for recording at the chosen rate, 16-bit
  stereo. The capture thread polls it together with a stop pipe.
- Audio is cut into blocks of 128 samples per channel (one SBC frame).
  Each frame is encoded with libsbc; `-n` frames form one packet.
- Each packet is an RTP header (version 2, payload type 96, sequence number,
  timestamp advancing 128 per frame, random SSRC), one SBC payload byte with
  the frame count, and the frames. At 48 kHz and 4 frames that is 93.75
  packets per second.
- The packet queue (8 slots) decouples capture from sending. If sndio
  delivers nothing, the sender idles and keeps servicing events every 20 ms
  so disconnects and Ctrl-C are noticed.
- The sender stops when: Ctrl-C/SIGTERM/SIGHUP; the link drops; the media
  channel closes; encryption is lost; or the controller stalls.

**Delay** is roughly the capture buffer (`-b`) plus up to 8 queued packets
(about 85 ms) plus the speaker's own buffer. The flush timeout (`-F`) only
discards *late* packets; it does not add delay.

**Choosing `-p`.** Frame length is `13 + 2 * bitpool` bytes for these
settings, so bitpool 53 is 119 bytes per frame and 357 kbit/s at 48 kHz;
bitpool 40 is 93 bytes and 279 kbit/s (about 22% less air time). On a shared
2.4 GHz antenna a lower bitpool leaves more headroom against interference;
on a clean link 53 sounds marginally better.

### 10. Shutdown

A signal sets `quit`. The stream stops, the capture thread is woken through
its stop pipe and joined, Close is sent, `acl_drain()` waits up to 500 ms for
the controller to transmit it, then HCI Disconnect is sent and the process
exits. `atexit` makes the same cleanup run on error exits.

### 11. Error handling

Unrecoverable conditions call `errx(3)` with an explanation. Waits are
bounded by timeouts: commands 5 s, inquiry 15 s, connection 20 s,
authentication 30 s, encryption 10 s, L2CAP requests 3 s, AVDTP 5 s,
firmware commands 10 s. Ctrl-C ends any wait at once, except the few
exchanges that must finish to leave the controller in a sane state.

## Security model

- **Privilege separation.** Root is needed only to open `ugen` and read the
  firmware file. Afterwards `btspk` runs as the invoking user.
- **Helper allow-list.** The helper accepts only the HCI commands `btspk`
  itself sends (18 opcodes), with their parameter lengths and, for the
  sensitive ones, fixed values (for example connection packet types and
  clear-halt endpoints).
- **Firmware as root.** The `.bseq` file is parsed and validated completely
  before use, and only vendor commands are allowed.
- **Sandboxing.** In `scan` and `play`, `unveil(2)` limits the filesystem to
  the sndio directory, the key directory and the sndio socket, and `pledge(2)`
  limits system calls. `play` keeps file access because link keys can be
  loaded or saved while streaming.
- **Key store.** `~/.btspk` must be a real directory owned by you, mode 0700.
  The key file must be a regular file, and only unauthenticated combination
  keys are accepted back from it.
- **Link security.** Secure Simple Pairing is required, encryption is required
  and must use at least a 128-bit key, loss of encryption ends the session,
  and an unexpected key type is deleted.
- **Peer input.** All lengths from the peer are checked before use; fixed
  buffers cannot be overrun by a PDU; reply floods are bounded; device names
  are stripped of control characters before printing.
- **Known weakness: Just Works.** NoInputNoOutput pairing has no protection
  against an active man-in-the-middle during pairing. `btspk` prints a
  warning on every `play`. Pair somewhere you trust.

## Troubleshooting

| Symptom | Likely cause and what to do |
|---|---|
| `needs the bootloader firmware flow, which is not supported yet` | The controller is an 8260, 8265, 9260 or 9560. Only the 7260 and 7265 are handled. |
| `not an Intel Bluetooth controller` | Wrong `-u` unit. Check `dmesg` for the `ugen` the controller is on. |
| `info` works, `play` says to hold the pairing button | Stored key missing or rejected. Put the speaker in pairing mode and retry. |
| `patch activation failed; still unpatched ROM` | The controller did not accept the patch. Check the file matches `info`; power-cycle the machine and retry. |
| `no answer after reset` / `... after activation` | The controller did not return. Check `dmesg` for it re-attaching as a different `ugen` unit and use `-u`. |
| `Inappropriate ioctl for device` | The controller left the USB bus (it was reset or unplugged). Rerun the command. |
| `the device did not answer; is it on and in range?` | Speaker off, asleep, or connected to another phone. |
| `the device accepts bitpool a to b` | `-p` is outside the speaker's range. |
| `controller stopped returning ACL credits` | Link lost without a disconnect event, or the controller hung. Power-cycle. |
| Heartbeat shows `0 packets sent` | Nothing is playing into sndio, or `snd/mon` is not enabled in `sndiod`. |
| Short windows (`413 packets`) or high `ACL waited` with credits at 0 | Radio interference or distance. Try `-p 40`, 5 GHz Wi-Fi, or a closer speaker; raise `-F` or `-b` if you hear glitches. |
| `media channel closed by the device` | The speaker closed the stream (for example a button press). |

## Limitations

- **Firmware flow.** The patch sequence implemented so far is the ROM and
  `.bseq` flow used by the 7260. Supporting every `iwm(4)` device is the
  goal; newer parts may need a different flow.
- **A2DP source with SBC only.** No AAC, aptX, LDAC, or sink role.
- **No AVRCP, no SDP.** Remote-control and service-discovery requests from
  the speaker are refused. Speakers that insist on SDP may not work.
- **One device at a time.** No reconnect loop, no multi-point.
- **Just Works pairing only.**
- **The patch is not persistent.** Reload it after every power-off.
- **Speaker differences.** Speakers may negotiate differently, for example
  by rejecting a configuration; the error code is reported.
