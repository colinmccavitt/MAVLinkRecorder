# MAVLink Recorder

A basic MAVLink data logging tool with SITL integration.

## Features

- **Portable Configuration**: Configurable binary and parameter paths
- **Default Romeo Airport**: Pre-configured for Romeo State Airport (42.791470, -82.973982, 728ft MSL, heading 360°)
- **Filtered Recordings**: Automatic creation of individual message type recordings in subfolders
- **Multiple SITL Modes**: Proxy server and local binary support
- **GPS Fix Filtering**: Navigation data filtered when GPS fix is not solid (requires 3D fix or better)
- **Data Logging**: MAVLink message capture with decoding

## Quick Start

```bash
# Basic usage with defaults (Romeo Airport)
python MAVLinkRecorder.py --local --plane

# With custom paths
python MAVLinkRecorder.py --local --plane \
    --binary-path "/path/to/sitl/binaries" \
    --param-path "/path/to/parameters"

# Proxy mode
python MAVLinkRecorder.py --proxy --copter --sysid 2

# Terminate existing processes before starting
python MAVLinkRecorder.py --terminate --local --plane
```

## Installation

```bash
# Python 3.10+ recommended
python -m venv .venv
.\.venv\Scripts\activate  # Windows PowerShell
pip install -r requirements.txt
```

Optional (SITL binaries): Place ArduPilot SITL binaries and parameter files in `SITLBinaries/`. You can override paths via `--binary-path` and `--param-path`.

## Project Structure

```
MAVLinkRecorder/
├── mavlink/                  # Decoder, recorder, and filtering logic
├── sitl/                     # Local/proxy SITL management
├── Analysis/                 # Jitter analysis tools (pandas/matplotlib)
├── logs/                     # Generated logs and filtered CSVs (gitignored)
├── Missions/                 # Example missions (e.g., romeo.waypoints)
├── MAVLinkRecorder.py        # Entrypoint script
├── requirements.txt          # Python dependencies
└── README.md
```

## Command Line Options

### Path Configuration
- `--binary-path PATH`: SITL binaries directory (autodetected by default)
- `--param-path PATH`: Parameter files directory (autodetected by default)

### Vehicle Types
- `--plane`: ArduPlane (default location: Romeo State Airport)
- `--copter`: ArduCopter
- `--rover`: ArduRover
- `--sub`: ArduSub

### Connection Modes
- `--local`: Use local SITL binaries
- `--proxy`: Use proxy server SITL
- `--port PORT`: Direct connection to existing SITL

### Recording Options
- `--terminate`: Terminate all running ArduPilot processes before starting
- `--duration SEC`: Recording duration in seconds (infinite by default)
- `--foreground`: Run SITL in foreground mode
- `--sysid ID`: System ID for port calculation (default: 1)
- `--verbose`: Enable verbose logging

## Installation Notes (Windows)

- Ensure Git and Python 3.10+ are installed and on PATH.
- If running local SITL, ensure the required ArduPilot binaries exist in `SITLBinaries/` or point to them via `--binary-path`.
- Parameter presets can be stored in `SITLBinaries/Parameters/` and selected with `--parm`.

## GPS Fix Filtering

The recorder automatically filters navigation data when GPS fix quality is poor:

- **GPS Fix Types**: 0=No GPS, 1=No fix, 2=2D fix, 3=3D fix, 4+=Enhanced fixes
- **Solid Fix Requirement**: Navigation data requires GPS fix type ≥ 3 (3D position or better)
- **Filtered Messages**: GLOBAL_POSITION_INT, LOCAL_POSITION_NED, VFR_HUD, etc. when GPS fix is weak
- **GPS_RAW_INT Always Included**: GPS status messages are always recorded for fix tracking
- **Debug Logging**: Use `--verbose` to see GPS fix changes and filtering notifications

## Output Structure

```
logs/
├── mavlink_raw_data_local_TIMESTAMP.json   # Raw MAVLink data
└── filtered/                               # Filtered by message type
    ├── GLOBAL_POSITION_INT/
    │   └── GLOBAL_POSITION_INT_local_TIMESTAMP.csv
    ├── ATTITUDE_QUATERNION/
    │   └── ATTITUDE_QUATERNION_local_TIMESTAMP.csv
    ├── HEARTBEAT/
    │   └── HEARTBEAT_local_TIMESTAMP.csv
    └── ... (all captured message types)
```

## Development

```bash
# Setup
python -m venv .venv
.\.venv\Scripts\activate
pip install -r requirements.txt

# Run
python MAVLinkRecorder.py --local --plane -v

# Lint/format (choose your tools; examples)
python -m pip install ruff mypy black pytest
ruff check .
mypy .
pytest -q
```

## Testing

```bash
pytest -q
```

## License

This project is licensed under the MIT License. See `LICENSE` for details.

## Default Configuration

- **Location**: Romeo State Airport, Michigan
  - Latitude: 42.79147000529745
  - Longitude: -82.97398213543028
  - Altitude: 221.8944m (728ft MSL)
  - Heading: 360°
- **System ID**: 1 (ports: SITL=5701, GCS=6201)
- **Vehicle**: ArduPlane
- **Mode**: Local SITL

## Port Assignment

The system uses deterministic port assignment based on System ID:

- **SITL_TCP** = 5700 + sysid
- **GCS_PORT** = 6200 + sysid

Example for sysid=1:
- SITL listens on port 5701
- GCS connects to port 6201
