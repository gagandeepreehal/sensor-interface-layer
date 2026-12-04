# eCAL wire format v1

Each publication contains a four-byte unsigned big-endian JSON header length, a
UTF-8 JSON object of exactly that length, and zero or more payload bytes. The
header includes `version` equal to `1`. Consumers should use the length and
parse the object without depending on field order, whitespace, or decimal
formatting. eCAL timestamps are separate from the fields in this header.

| Stream | JSON fields besides `version` | Payload |
|---|---|---|
| Camera | `camera` (name), `sequence`, `host_ns`, `encoding: "jpeg"` | JPEG image |
| Camera group | `frames` (array of objects with `camera`, `sequence`, `host_ns`), `skew_ns` | Empty |
| NMEA GGA | `host_ns`, `utc_time_of_day` (raw NMEA text), `quality`, `latitude_deg`, `longitude_deg`, `altitude_msl_m`, `satellites`, `hdop` | Empty |
| Trimble GSOF | `host_ns`, `transaction`, `page`, `last_page`, `records` (array of record IDs). Position record 2 adds `latitude_deg`, `longitude_deg`, `ellipsoid_height_m`. Position-time record 1 adds `gps_time_of_week_ms`, `gps_week`, `satellites`, `position_flags`. | Complete validated GSOF report page |
| MIP IMU | `host_ns`, `acceleration_mps2`, `angular_velocity_rad_s` | Empty |
| Ouster IMU | `host_ns`, `acceleration_mps2`, `angular_velocity_rad_s`, `sensor_index`, `host_packet_ns` | Empty |
| Ouster range | `host_ns`, `sensor_column_ns` (one timestamp per column), `shape` (rows, columns), `encoding: "range_mm_uint32_le"` | Row-major little-endian uint32 first-return range in millimetres |

A GGA receiver reporting quality zero produces null coordinates and altitude.
Altitude and HDOP can also be null when absent. IMU vectors use sensor X, Y and
Z order. A MIP sample may have a null vector when that field is absent.

`host_ns` measures a monotonic clock on the capture host. Camera timestamps
are taken as frames return from the capture driver. Other adapters timestamp
decoded samples or scans. `host_packet_ns` and `sensor_column_ns` retain the
Ouster SDK's packet-receipt and sensor time separately. A consumer comparing
sensor clocks needs the configured sensor timestamp mode.

For example, a camera group can carry the following JSON with no payload.

```json
{"version":1,"frames":[{"camera":"front","sequence":12,"host_ns":650000000},{"camera":"rear","sequence":11,"host_ns":654000000}],"skew_ns":4000000}
```
