# UAVLnQ desktop

This edition integrates the GTK launcher, QGroundControl, ArduCopter SITL, and
the fixed and multi-drone ns-3 missions. Live Network shows positions and link
delivery. Results can reopen saved runs and report per-drone waypoint and RTL
outcomes using the recorded trace and flight logs.
Older run configurations can also show read-only labels for the expected effects
of their recorded scenarios.

## Build and run

Use a Linux x86-64 desktop with Docker, X11 or XWayland, and `xauth`. From the
repository root:

```sh
docker build --platform linux/amd64 -f desktop/Dockerfile.assets -t uavlnq:desktop-assets .
docker build --platform linux/amd64 -f desktop/Dockerfile -t uavlnq:desktop .
docker run --rm --network none uavlnq:desktop --check
bash desktop/run.sh
```

The first build downloads and compiles the pinned ArduPilot and ns-3 sources,
and verifies the QGroundControl download. The container communicates over
its own loopback interface, so QGroundControl uses cached map tiles when
available. The host launcher connects to your local X11 display.

Set `UAVLNQ_DATA_DIR` on the host to use an existing UAVLnQ data directory or
choose another writable location. By default, settings, missions, and captures
are stored in `desktop/uavlnq-docker-data/`. In the multi-drone topology,
choose **Compact formation** for nearby formation slots or **Original routes**
for the spread-out waypoint scenario.

## Share a tested build

Keep the build recipe and source in GitHub. A built image can be published
separately to a container registry such as GitHub Container Registry or Docker
Hub. Share a versioned image reference and pass it to `bash desktop/run.sh IMAGE`.
Keep local run data, captures, and image archives out of Git.
