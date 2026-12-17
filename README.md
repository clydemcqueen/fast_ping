# fast_ping

## Goal

Provide a simple way to drive the [Blue Robotics Ping single-beam echosounder](https://bluerobotics.com/store/sonars/echosounders/ping-sonar-r2-rp/) at 20 Hz for use with SURFTRAK.

## Background

The [Ping Protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping1d/) supports 2 modes:
* In _auto_ mode the firmware assumes very little about the environment, and will spend some cycles hunting for reasonable settings (e.g., ping rate, gain, scan start scan length) to get and maintain a bottom "lock". The ping rate can vary but I typically see 6.5 Hz.
* In _manual_ mode the firmware does much less work, so it can send pings faster — at 20 Hz or higher! In this mode the firmware will not adjust the gain or scanning window; the operator must do that.

The [Ping Viewer](https://docs.bluerobotics.com/ping-viewer/) app can display the returns, but more importantly it provides access to the settings. The firmware is put into continuous mode, and the operator can (and must) set the rate, the mode, the gain and the scanning window.

The [BlueOS Ping Service](https://blueos.cloud/docs/stable/usage/advanced/#ping-sonar-devices) attaches to the same fan-out UDP port that Ping Viewer connects to, listens to the messages from the Ping device and sends `DISTANCE_SENSOR` MAVLink messages to ArduSub at a maximum rate of 14 Hz. If the Ping Viewer is _not_ running it will take over and poll the device at 3.3 Hz.

In general, the higher the data rate the better. At 3.3 Hz SURFTRAK can struggle.

## Overview

In practice it seems that the gain and scanning window change very little — if at all — while running SURFTRAK. We can use this fact to implement a new _track_ mode that combines _auto_ and _manual_:
* If confidence is high for N readings, switch to manual
* If confidence is low for M readings, switch to auto

The script will send `DISTANCE_SENSOR` messages at 20 Hz, bypassing the 14 Hz limit in the BlueOS Ping Service.

This can be run as a Python script or as a [BlueOS extension](install.md).

Typical output from the script:
~~~
$ fast-ping
Connecting to BlueOS Bridges at 192.168.2.2:9090 | rate=20 Hz (50 ms) | mode=track | mavlink2rest=http://192.168.2.2:6040/mavlink (Ctrl+C to stop)...
Connected Ping device: type=1 rev=1 fw=3.28.0
Ping settings: mode_auto=1, ping_interval=50 ms, gain=2, voltage_5=4998 mV
Ping speed of sound: 1500.0 m/s (1500000 mm/s)
[CTRL -> MANUAL] mode_auto=0, range=[0, 1268], gain=2
[MANUAL] pkts= 19.0 Hz | pings=  9.0 Hz | mav=  9.0 Hz | dist=  856 mm conf=100% | ping#=39980 gain=2 scan=[0, 1268] mm tx=34 us
[MANUAL] pkts= 20.0 Hz | pings= 20.0 Hz | mav= 20.0 Hz | dist=  835 mm conf=100% | ping#=40000 gain=2 scan=[0, 1268] mm tx=34 us
[MANUAL] pkts= 21.0 Hz | pings= 21.0 Hz | mav= 21.0 Hz | dist=  834 mm conf=100% | ping#=40021 gain=2 scan=[0, 1268] mm tx=34 us
[MANUAL] pkts= 19.0 Hz | pings= 19.0 Hz | mav= 19.0 Hz | dist=  825 mm conf=100% | ping#=40040 gain=2 scan=[0, 1268] mm tx=34 us
[MANUAL] pkts= 20.0 Hz | pings= 20.0 Hz | mav= 20.0 Hz | dist=  842 mm conf=100% | ping#=40060 gain=2 scan=[0, 1268] mm tx=34 us
[MANUAL] pkts= 20.0 Hz | pings= 20.0 Hz | mav= 20.0 Hz | dist=  830 mm conf=100% | ping#=40080 gain=2 scan=[0, 1268] mm tx=34 us
...
^C

--- Ping Message Statistics ---
ID     | Message Name               |   Count | Rate (Hz)
---------------------------------------------------------
1      | ack                        |      72 |      0.06
4      | device_information         |       1 |      0.00
1203   | speed_of_sound             |       1 |      0.00
1210   | general_info               |       1 |      0.00
1300   | profile                    |   20734 |     17.71

Elapsed time: 1170.97 s
Total messages: 20809 (17.77 Hz)
Unique acoustic pings (ping_number): 20734 (17.71 Hz)
Controller (final=AUTO): auto->manual=2, manual->auto=2, range_updates=28, gain_updates=3
DISTANCE_SENSOR (http://192.168.2.2:6040/mavlink): sent=20729 (17.70 Hz), dropped=3, errors=2
mavlink2rest POST RTT (n=20729): min=2.47 ms, mean=6.89 ms, max=55.35 ms
~~~

## Usage

```bash
python3.12 -m venv .venv
.venv/bin/activate
pip install -r requirements.txt
./fast_ping.py
```

| Option | Default | Notes |
|---|---|---|
| `--rate <hz>` | `20.0` | Target ping rate in Hz, `0` requests max hardware speed |
| `--mode {track,auto}` | `track` | `track` uses both auto and manual modes,  `auto` stays in auto mode |
| `--mavlink2rest-url <url>` | `http://192.168.2.2:6040/mavlink` | `mavlink2rest` endpoint |
| `--no-mavlink` | n/a | Disable `DISTANCE_SENSOR` output |
| `--reset` | n/a | Reset all settings on startup |
| `--air` | n/a | Set speed of sound to `343 m/s` (`343000 mm/s`) for in-air testing |

## Testing

```bash
pytest
```
