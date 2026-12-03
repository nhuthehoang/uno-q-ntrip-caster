# UNO Q NTRIP Caster

A small self-hosted NTRIP caster that runs on the Arduino UNO Q. Rovers connect
straight to the board on port 2101, with no middleman in the cloud.

Version 1.1

```
simpleRTK2B ─▶ STM32 sketch ─▶ Router Bridge ─▶ caster (main.py, :2101) ─┬─▶ rovers (NTRIP v1 / v2)
                                                    ▲                    ├─▶ status page in a browser
              remote bases ──SOURCE / POST──────────┘                    └─▶ uplink (optional) ─▶ another caster
```

The sketch is the same one `rtk_base_caster` uses: it reads ZED-F9P UART1 on
D0/D1 and only forwards CRC-checked RTCM. The difference is on the Linux side.
Instead of pushing the stream to someone else's caster, the UNO Q now *is* the
caster.

## What it does

| | |
|---|---|
| **Rovers** | NTRIP v1 (`ICY 200 OK`) and v2 (HTTP/1.1 chunked) on one port. Basic auth. |
| **Bases** | NTRIP v1 `SOURCE` and v2 `POST`, so other base stations can push to your caster. |
| **Source table** | Built from the live stream. The position comes from RTCM 1005/1006, the message list and rates (`1074(1)`) from what actually arrives, the constellations from the MSM types, and the bitrate is measured. Only online mounts are listed. |
| **Mount sources** | `bridge` (the sketch), `serial` (a receiver on USB), `push` (a remote base), `relay` (pull a stream from another caster and re-serve it). |
| **Uplinks** | Optionally push any mount point on to another caster as well. None are configured by default. |
| **Status page** | Open `http://<uno-q>:2101/` in a browser to see mount points, signals, rovers, **each rover's fix state (RTK fixed/float) and baseline distance** from the GGA it sends back, and uplink state. Machine-readable at `/status.json`. |
| **Protection** | Per-IP connection rate limit with a temporary ban, rovers that can't keep up get dropped (no unbounded buffering), and header size and time limits. |

Standard library only.

## Changes in 1.1

- Removed the built-in RTK2GO uplink and its password file. `uplinks` is now empty
  by default.
- Replaced site-specific names and coordinates with placeholders. The default
  mount point is now `MyBase`; rename it in `caster.json`.
- `uplinks` and `relay` mounts no longer default to any host; set `host`
  explicitly, otherwise they are logged as disabled.

## Install

1. Copy this folder to the board (or zip it and use **Import an App → Import
   from computer** in App Lab). `app.yaml` exposes port `2101`.
2. **Stop any other app that uses the Bridge first** (such as
   `rtk_base_caster`). Only one app can own the Bridge and the sketch.
3. Run it:
   ```bash
   arduino-app-cli app start ~/ArduinoApps/uno_q_caster
   ```

Expect a log along these lines (numbers illustrative):

```
[18:03:18] /MyBase: listening for RTCM on the Router Bridge
[18:03:18] caster listening on port 2101; mount points: /MyBase (bridge)
[18:04:18] /MyBase online | 9488 bit/s | in 70.1 KiB | frames 1266 crc_err 0 | rovers 1 | types 1005x60 1074x60 ...
```

## Connecting a rover

| Setting | Value |
|---|---|
| Caster | the UNO Q's LAN IP, or its Tailscale name/IP when you're away from home |
| Port | `2101` |
| Mount point | `MyBase` |
| Username | any email address (default `email` auth) |
| Password | anything, e.g. `none` |

To reach it from the field, put the UNO Q on your tailnet (`tailscale up` on
the board) and point the rover's phone/hotspot at the board's `100.x` address.
Don't port-forward 2101 on your router unless you mean to run a public caster.
NTRIP Basic auth is sent in clear text.

## caster.json

All settings live in `caster.json` in the app folder. App Lab only syncs the
app folder into the container, so that is also where secrets go. Restart the
app after editing.

| Key | Meaning |
|---|---|
| `port` | Listening port (also change `ports:` in `app.yaml`) |
| `caster` | `identifier`, `operator`, `country`, and `host` / `lat` / `lon` for the `CAS` line (omitted when `host` is empty) |
| `client_auth` | `open`, `email` (any valid email username), or `users` (checked against `users`) |
| `users` | `{"alice": "password"}` for `users` mode |
| `rate_limit` | `connections_per_minute` per IP before a `ban_minutes` ban. Loopback is exempt. |
| `dynamic_mounts` | `{"enabled": true, "password": "…"}` lets any base create a new mount point by pushing to it with that password. Off by default. |
| `mountpoints` | see below |
| `uplinks` | list of `{mountpoint, host, port, remote_mountpoint, password \| password_file, ntrip_version}`. `host` is required. Empty by default. |
| `status_page` | `false` hides the HTML/JSON pages (the source table stays) |

### Mount point options

Common: `source`, `identifier`, `format` (`RTCM 3.3`; anything not starting
`RTCM 3` is passed through unframed), `generator`, `country`, `lat`/`lon`
(overrides the 1005 position in the source table), `client_auth` (per-mount
override), `users` (list of usernames allowed on this mount).

```jsonc
"MyBase":   { "source": "bridge" },                                       // the sketch
"USB_Base":   { "source": "serial", "device": "/dev/ttyACM0", "baud": 38400 }, // needs pyserial
"Friend_Base":{ "source": "push",   "password": "pick-a-long-one" },         // remote base pushes in
"Mirror":     { "source": "relay",  "host": "caster.example.com", "port": 2101,
                "remote_mountpoint": "SomeMount", "username": "you@example.com",
                "remote_password": "none" }                                   // pull and re-serve
```

A push mount with no password refuses every base. Use `password_file` instead
of `password` to keep the secret out of `caster.json`. Only one mount can use
the `bridge` source.

## Pointing a remote base at your caster

Any NTRIP server works: a second UNO Q running `rtk_base_caster` (set
`CASTER_URL` to this board), RTKLIB `str2str`, an Emlid Reach, and so on:

```bash
str2str -in serial://ttyACM0:115200 -out ntrips://:pick-a-long-one@<uno-q>:2101/Friend_Base
```

## Running without App Lab

`python3 python/main.py` works on any Linux box, or on Windows for testing.
Without the `arduino` Python package the `bridge` mount stays offline, but
every other source works. `CASTER_CONFIG=/path/to/caster.json` and `PORT=…`
override the defaults.

## Troubleshooting

| Symptom | Cause |
|---|---|
| Rover gets a long text reply / "TCP read error" | It got the source table: wrong mount name, or the mount point is offline. |
| Rover gets `401` | No credentials, or the username isn't an email address in `email` mode. |
| `/MyBase offline`, `frames 0` | The sketch isn't delivering data. Check the App Lab serial console for `[base] frames=`, and see `rtk_base_caster/README.md` for the D0/D1 link checks. |
| Uplink `Mount Point Taken` | Another feeder is using that remote mount point, or the remote caster hasn't timed out the old session yet. |
| Can't reach the status page from another PC | Check that `ports: [2101]` is in `app.yaml` and that the app was restarted after the edit. |
| An IP is being refused silently | It hit the rate limit. Look for `refusing it for N min` in the log. |
