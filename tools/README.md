# DJI RS 4 Pro position control

From the repo root on Ubuntu, preview an absolute target with Python 3.8+.
No pip dependencies are needed.

```sh
python3 tools/rs4_position.py --yaw 5 --seconds 2
ip -details link show can0
```

The RH-02 should appear as a SocketCAN interface. To enable transmission
on a dedicated gimbal bus, run the following if down or in LISTEN-ONLY mode.
This briefly interrupts traffic. Use `listen-only on` instead to restore passive mode.

```sh
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 listen-only off
sudo ip link set can0 up
```

Balance the rig, unlock the axes and check clearance for the entire path.
Starting near center, send one absolute yaw target of 5 degrees.

```sh
python3 tools/rs4_position.py --yaw 5 --seconds 2 --send
```

Combine any of `--yaw`, `--roll`, `--pitch`. Omitted axes are ignored.
The protocol accepts ±180 degrees in tenths, but actual travel depends on
the rig. Duration is 0.1–25.5 seconds in tenths. A reply confirms command
status only. Check the rig before retrying a timeout.

Based on DJI R SDK §2.3.4.1 and §3 (RS 2 hardware example, with live
RS 4 Pro reply capture). Both reflected CRCs use the demo SDKCRC.py seed.
Run `python3 -m unittest tools.test_rs4_position` to check Figure 35 offline.

Query live angles without requesting motion using `--read attitude` or
`--read joint` (§2.3.4.3). These send CAN queries even without `--send`.
Use `--relative` for incremental moves. Each repeat requests another move.
