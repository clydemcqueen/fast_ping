# Installing Fast Ping as a BlueOS Extension

This guide describes how to install **Fast Ping** onto a Raspberry Pi running BlueOS via Pirate Mode, configure it with environment variables, and run the extension web server locally without Docker.

---

## Prerequisites

- BlueOS running on the Raspberry Pi (core >= 1.1).

---

## 1. Install on Raspberry Pi via BlueOS Pirate Mode

1. Open BlueOS in your browser (`http://192.168.2.2` or `http://blueos.local`).
2. **Disable MAVLink distances in BlueOS Ping Service**:
   - Open **Ping Sonar Devices** in the BlueOS sidebar and turn off MAVLink distance forwarding for the Ping1D so it does not conflict with Fast Ping's `DISTANCE_SENSOR` messages.
3. **Enable Pirate Mode**:
   - Click the settings/user profile icon in the top-right header / sidebar and enable **Pirate Mode**.
4. **Add the Custom Extension**:
   - Go to **Extensions** -> **Installed** tab.
   - Click the **+** button in the lower right.
   - Fill in the extension form:
     - **Identifier**: `clydemcqueen.fast_ping`
     - **Name**: `Fast Ping`
     - **Docker Image**: `clydemcqueen/fast_ping`
     - **Docker Tag**: `v0.1.0`
     - **Settings**:
       ```json
       {
         "ExposedPorts": {
           "8080/tcp": {}
         },
         "HostConfig": {
           "ExtraHosts": ["host.docker.internal:host-gateway"],
           "PortBindings": {
             "8080/tcp": [
               {
                 "HostPort": ""
               }
             ]
           }
         },
         "Env": [
           "PING_HOST=host.docker.internal",
           "PING_PORT=9090",
           "MAVLINK2REST_URL=http://host.docker.internal:6040/mavlink",
           "PING_SERVICE_URL=http://host.docker.internal:9110/v1.0/sensors"
         ]
       }
       ```
   - Click **Create**.

BlueOS will pull the image, start it automatically on every boot, and display **Fast Ping** in the BlueOS sidebar.

---

## 2. Environment Variables (Optional Overrides)

All extension runtime options can be overridden in the BlueOS container **Env** settings:

| Variable | Default | Notes |
|---|---|---|
| `PING_HOST` | `host.docker.internal` | BlueOS Bridges host |
| `PING_PORT` | `9090` | BlueOS Bridges UDP port for Ping1D |
| `PING_RATE` | `20.0` | Target ping rate in Hz (`0` = max speed) |
| `PING_MODE` | `track` | `track` (Auto ↔ Manual) or `auto` |
| `MAVLINK2REST_URL` | `http://host.docker.internal:6040/mavlink` | `mavlink2rest` POST endpoint |
| `NO_MAVLINK` | `false` | Set `true` to disable `DISTANCE_SENSOR` output |
| `PING_AIR` | `false` | Set `true` for 343 m/s speed of sound (in-air testing) |
| `PING_RESET` | `false` | Set `true` to force 1500 m/s speed of sound on startup |
| `PING_SERVICE_URL` | `http://host.docker.internal:9110/v1.0/sensors` | Set empty to disable conflict polling |
| `AUTO_START` | `true` | Set `false` to start paused until clicked in GUI |

---

## 3. Local Testing Without Docker

You can test the extension web server and GUI directly from your topside laptop against a BlueOS Pi:

```bash
.venv/bin/python -m extension.server \
  --ping-host 192.168.2.2 \
  --mavlink2rest-url http://192.168.2.2:6040/mavlink \
  --ping-service-url http://192.168.2.2:9110/v1.0/sensors
```

Then open `http://localhost:8080` in a browser.
