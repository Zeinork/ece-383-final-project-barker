# Connections and command protocol

| Link | Server endpoint | Tunnel/client endpoint |
|---|---|---|
| Pi sonar to Omen | Pi `127.0.0.1:8766` | Omen local SSH forward `127.0.0.1:8876` |
| Omen fusion to Linux | Omen `127.0.0.1:8767` | SSH reverse forward on Linux `127.0.0.1:8767` |
| Linux commands to Pi | Pi `127.0.0.1:8768` | Linux local SSH forward `127.0.0.1:8768` |

The optional Omen bridge uses an extra local forward on the existing Pi SSH
connection (Omen `8878` to Pi `8768`) and an extra reverse forward on the existing
Linux SSH connection (Linux `8768` to Omen `8878`). Linux then selects
`--face-tunnel existing` and uses the same face protocol/endpoint. It requires
no direct SSH path or Pi key on Linux. Choose one mouth route per run.

Use the existing SSH accounts/keys and verify host keys interactively before
launching with batch mode. All servers bind to loopback by default. A forwarded
port belongs to the machine/network namespace where that SSH client is running.
Run the Linux mouth tunnel and controller in the same network namespace; use
the course's host-networked container when relying on host localhost forwards.

Vision/range packets retain their original schema and policy. Pi, Omen and
Linux need synchronized system clocks: the existing fusion policy permits
source ages up to 0.5 s, at most 0.05 s into the future, and camera/sonar sample
separation up to 0.15 s. Gazebo simulated timestamps are not substituted into
those packets. Synthetic controller demos bypass the live receiver explicitly.

## Mouth connection

TCP carries UTF-8 JSON, one object per newline, at about 10 Hz. Linux sends:

```json
{"v":1,"type":"face_command","session":"unique-connection-id","seq":1,"sent_at":1796600000.0,"active":false}
```

`sent_at` is the sending system's current Unix timestamp in seconds (the value
above is illustrative). `active` must be a JSON boolean. Each connection starts
inactive and has a new session. Sequence numbers strictly increase. The Pi
rejects stale, repeated, malformed or out-of-order commands and fails closed.
Only one controller may own the mouth connection at a time.

For each accepted command the Pi acknowledges:

```json
{"v":1,"type":"face_status","session":"unique-connection-id","seq":1,"ready":true,"active":false,"reason":"idle"}
```

`ready` means the service/worker can accept commands; it does not measure
speaker audibility or the physical mouth position. Runtime playback/servo
failures revoke readiness. `active` describes the service command state.

`True` keeps the current sequence running. `False` cancels its recording,
scheduled servo events and pauses, then closes the mouth. The next activation
starts with the first insult. After the three insults and final statement,
the sequence repeats while enabled.

The Pi uses its own monotonic receipt timeout (default 0.5 s) and closes on
disconnect. Source timestamps additionally prevent queued old commands from
renewing the lease. The Linux client requires fresh matching acknowledgements
and also expires `True` if the main behavior loop stops calling `set_active`.
These timers are software response limits; buffered Bluetooth audio and the
servo's mechanical travel add latency that must be checked with the real head.
