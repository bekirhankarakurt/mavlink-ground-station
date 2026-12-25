# Changelog

All notable changes to this project are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- MAVLink parameter protocol: PARAM_REQUEST_LIST/READ, PARAM_VALUE and PARAM_SET, with bytewise (PX4) and
  C-cast (ArduPilot) encodings, `--param-encoding` override, type-limit checks and retries.
- Parameter save, load and compare using the QGroundControl `.params` format. Load validates every name
  before the first PARAM_SET.
- Script steps `params-save:FILE`, `params-load:FILE`, `params-diff:FILE`, `param-get:NAME` and
  `param-set:NAME=VALUE`.
- `mavsim` holds a typed parameter table and answers list, read and set. Packet loss applies to these
  replies as well.
- Mission download (MISSION_REQUEST_LIST/COUNT/REQUEST_INT/ITEM_INT/ACK) with timeout, bounded retries and a
  700-item limit. Replies are accepted only from the command peer and target.
- Script steps `verify:FILE` (compare the vehicle's mission with a file) and `download:FILE` (save it).
- `mavsim` answers mission download requests.

### Fixed
- `mavsim` acknowledges a repeated final mission item, so an upload whose MISSION_ACK was lost completes
  instead of timing out.
- Mission upload accepts requests and acknowledgements only from the command peer and target, and only if they
  are addressed to this station, as mission download already did.
- Mission upload ignores an accepting MISSION_ACK until every item was requested and sent, so a late duplicate
  from the previous upload no longer completes the next one. A refusing MISSION_ACK still ends the upload at any time.

## [1.0.0] - 2026-11-04

### Added
- MAVLink v2 frame parser and serializer with X.25 CRC and `CRC_EXTRA` validation for the common dialect.
- Typed codecs for HEARTBEAT, SYS_STATUS, PING, GPS_RAW_INT, ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD,
  COMMAND_LONG/ACK, MISSION_COUNT/REQUEST/REQUEST_INT/ITEM_INT/ACK/CURRENT and STATUSTEXT.
- `mavgcs` terminal ground station: live dashboard and log output, arm/disarm/takeoff/land/RTL/mission
  start with ACK tracking and retries, scripted flights (`--script`).
- Link-quality statistics: packet loss from sequence gaps, message and byte rates, CRC errors, ping latency.
- Mission upload from a plain-text waypoint file with timeout and retry.
- Telemetry recording and replay in the QGroundControl-compatible `.tlog` layout.
- `mavsim` vehicle simulator with PX4-style modes, mission execution and a deterministic packet-loss model.
- Unit tests, simulator-backed station tests and a UDP end-to-end test, run through CTest.

[1.0.0]: https://github.com/bekirhankarakurt/mavlink-ground-station/releases/tag/v1.0.0
