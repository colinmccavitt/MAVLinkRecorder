from dataclasses import dataclass


@dataclass
class AppConfig:
    proxy: bool
    local: bool
    vehicle_plane: bool
    vehicle_copter: bool
    vehicle_rover: bool
    vehicle_sub: bool
    ip: str
    port: int
    sysid: int
    binary_path: str
    param_path: str
    lat: float
    lon: float
    alt: float
    yaw: float
    startloc: str | None
    parm: str
    mission: str | None
    autostart: bool
    terminate: bool
    navonly: bool
    duration: float | None
    verbose: bool
    foreground: bool
    no_foreground: bool


def build_arg_parser():
    import argparse
    parser = argparse.ArgumentParser(
        description=(
            'MAVLink Recorder with SITL Integration - Basic MAVLink Data Logging\n'
            'Default location: Romeo State Airport (42.791470, -82.973982, 728ft MSL, heading 360°)'
        )
    )

    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument('--proxy', action='store_true', help='Use proxy server SITL')
    mode_group.add_argument('--local', action='store_true', help='Use local SITL binary (default)')

    vehicle_group = parser.add_mutually_exclusive_group()
    vehicle_group.add_argument('--copter', action='store_true', help='ArduCopter vehicle')
    vehicle_group.add_argument('--plane', action='store_true', help='ArduPlane vehicle (default)')
    vehicle_group.add_argument('--rover', action='store_true', help='ArduRover vehicle')
    vehicle_group.add_argument('--sub', action='store_true', help='ArduSub vehicle')

    parser.add_argument('--ip', type=str, default='127.0.0.1', help='Proxy server IP address (default: 127.0.0.1)')
    parser.add_argument('--port', type=int, default=3000, help='Proxy server port (default: 3000)')

    parser.add_argument('--sysid', type=int, default=1, help='System ID for deterministic port calculation (default: 1)')
    parser.add_argument('--binary-path', type=str, default='SITLBinaries', help='Path to SITL binaries directory (default: SITLBinaries)')
    parser.add_argument('--param-path', type=str, default='SITLBinaries\\Parameters', help='Path to parameter files directory (default: SITLBinaries\\Parameters)')

    parser.add_argument('--lat', type=float, default=42.791470, help='Latitude in decimal degrees (default: Romeo Airport)')
    parser.add_argument('--lon', type=float, default=-82.973982, help='Longitude in decimal degrees (default: Romeo Airport)')
    parser.add_argument('--alt', type=float, default=225.0, help='Altitude in meters (default: Romeo Airport 225m)')
    parser.add_argument('--yaw', type=float, default=360.0, help='Heading in degrees (default: 360°)')
    parser.add_argument('--startloc', type=str, help='Predefined location (e.g., "romeo" for Romeo State Airport)')

    parser.add_argument('--parm', type=str, default='plane.parm', help='Parameter file name (default: plane.parm)')
    parser.add_argument('--mission', type=str, default='romeo', help='Mission name or path (default: romeo → Missions/romeo.waypoints)')
    parser.add_argument('--autostart', action='store_true', help='Auto-upload mission (if provided), arm and start AUTO; otherwise arm and TAKEOFF')
    parser.add_argument('--terminate', action='store_true', help='Terminate all running ArduPilot processes before starting')
    parser.add_argument('-n', '--navonly', action='store_true', help='Reduce MAVLink traffic to navigation-only (disable non-essential messages)')
    parser.add_argument('-d', '--duration', type=float, help='Recording duration in seconds (default: infinite - press ESC to stop)')
    parser.add_argument('-v', '--verbose', action='store_true', help='Verbose output')
    parser.add_argument('--foreground', action='store_true', default=True, help='Run SITL in foreground (default: True)')
    parser.add_argument('--no-foreground', action='store_true', help='Run SITL in background mode')

    return parser


def parse_args_to_config():
    parser = build_arg_parser()
    args = parser.parse_args()

    config = AppConfig(
        proxy=args.proxy,
        local=args.local,
        vehicle_plane=args.plane,
        vehicle_copter=args.copter,
        vehicle_rover=args.rover,
        vehicle_sub=args.sub,
        ip=args.ip,
        port=args.port,
        sysid=args.sysid,
        binary_path=args.binary_path,
        param_path=args.param_path,
        lat=args.lat,
        lon=args.lon,
        alt=args.alt,
        yaw=args.yaw,
        startloc=args.startloc,
        parm=args.parm,
        mission=args.mission,
        autostart=args.autostart,
        terminate=args.terminate,
        navonly=args.navonly,
        duration=args.duration,
        verbose=args.verbose,
        foreground=args.foreground,
        no_foreground=args.no_foreground,
    )

    # Validate configuration
    validate_config(config)

    return config


def validate_config(config: AppConfig) -> None:
    """
    Validate AppConfig for consistency and requirements.

    Args:
        config: Configuration to validate

    Raises:
        ValueError: If configuration is invalid
    """
    import logging
    logger = logging.getLogger(__name__)

    # Validate SITL mode
    if not config.proxy and not config.local:
        config.local = True  # Default to local
        logger.info("ℹ️ No SITL mode specified, defaulting to --local")

    if config.proxy and config.local:
        raise ValueError("Cannot specify both --proxy and --local")

    # Validate vehicle type
    vehicle_count = sum([config.vehicle_plane, config.vehicle_copter,
                        config.vehicle_rover, config.vehicle_sub])
    if vehicle_count > 1:
        raise ValueError("Cannot specify multiple vehicle types")
    elif vehicle_count == 0:
        config.vehicle_plane = True  # Default to plane
        logger.info("ℹ️ No vehicle type specified, defaulting to --plane")

    # Validate coordinates
    if not (-90 <= config.lat <= 90):
        raise ValueError(f"Latitude {config.lat} is out of valid range [-90, 90]")
    if not (-180 <= config.lon <= 180):
        raise ValueError(f"Longitude {config.lon} is out of valid range [-180, 180]")
    if config.alt < -1000 or config.alt > 100000:
        raise ValueError(f"Altitude {config.alt} is out of reasonable range [-1000, 100000] meters")

    # Validate system ID
    if not (1 <= config.sysid <= 255):
        raise ValueError(f"System ID {config.sysid} must be between 1 and 255")

    # Validate proxy settings
    if config.proxy:
        if not config.ip or not config.port:
            raise ValueError("--proxy requires --ip and --port")
        if not (1 <= config.port <= 65535):
            raise ValueError(f"Port {config.port} is out of valid range [1, 65535]")

    # Validate duration
    if config.duration is not None and config.duration <= 0:
        raise ValueError(f"Duration {config.duration} must be positive")

    # Validate paths if local mode
    if config.local:
        from pathlib import Path
        if config.binary_path and not Path(config.binary_path).exists():
            logger.warning(f"⚠️ Binary path {config.binary_path} does not exist")
        if config.param_path and not Path(config.param_path).exists():
            logger.warning(f"⚠️ Parameter path {config.param_path} does not exist")

    # Validate mission file if specified
    if config.mission:
        from pathlib import Path
        mission_path = Path("Missions") / f"{config.mission}.waypoints"
        if not mission_path.exists():
            logger.warning(f"⚠️ Mission file {mission_path} does not exist")

    # Check for conflicting options
    if config.no_foreground and not config.foreground:
        config.foreground = False

    logger.info("✅ Configuration validation passed")


