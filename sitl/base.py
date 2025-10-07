"""
Base interface for SITL (Software In The Loop) managers.
"""
from abc import ABC, abstractmethod
from typing import Optional
from pathlib import Path


class SITLManagerBase(ABC):
    """
    Abstract base class for SITL instance management.

    Provides common interface for both local and proxy SITL managers.
    """

    def __init__(self, system_id: int = 1):
        self.system_id = system_id
        self.process = None
        self.vehicle_type = None
        self.parm_file = None
        self.resolved_param_path: Optional[Path] = None

        # Port configuration (Single Source of Truth)
        self.base_port = 5670 + system_id
        self.sitl_tcp_port = self.base_port  # SERIAL0 binds directly to base-port
        self.gcs_port = 6200 + system_id     # GCS external port

    @abstractmethod
    async def create_sitl(self,
                         vehicle_type: str = "ArduPlane",
                         parm_file: Optional[str] = None,
                         lat: float = 42.791470,
                         lon: float = -82.973982,
                         alt: float = 225.0,
                         yaw: float = 360.0,
                         foreground: bool = False) -> bool:
        """
        Create a SITL instance.

        Args:
            vehicle_type: Type of ArduPilot vehicle (ArduPlane, ArduCopter, etc.)
            parm_file: Parameter file name
            lat/lon/alt/yaw: Initial location and heading
            foreground: Whether to run SITL in foreground

        Returns:
            True if successful, False otherwise
        """
        pass

    @abstractmethod
    async def cleanup(self) -> None:
        """Clean up SITL resources."""
        pass

    def get_sitl_binary_path(self, vehicle_type: str) -> Path:
        """
        Get the path to the SITL binary for the given vehicle type.

        Args:
            vehicle_type: Type of ArduPilot vehicle

        Returns:
            Path to the binary

        Raises:
            FileNotFoundError: If binary not found
        """
        import platform

        # Map vehicle types to executable names
        if platform.system() == "Windows":
            executables = {
                'ArduCopter': 'ArduCopter.exe',
                'ArduPlane': 'ArduPlane.exe',
                'ArduRover': 'ArduRover.exe',
                'ArduSub': 'ArduSub.exe',
                'ArduHeli': 'ArduHeli.exe'
            }
        else:  # Linux/macOS
            executables = {
                'ArduCopter': 'arducopter',
                'ArduPlane': 'arduplane',
                'ArduRover': 'ardurover',
                'ArduSub': 'ardusub'
            }

        exe_name = executables.get(vehicle_type)
        if not exe_name:
            raise ValueError(f"Unknown vehicle type: {vehicle_type}")

        binary_dir = Path("SITLBinaries")
        if platform.system() == "Windows":
            binary_path = binary_dir / "windows-x64" / exe_name
        else:
            binary_path = binary_dir / exe_name

        if not binary_path.exists():
            raise FileNotFoundError(f"SITL binary not found: {binary_path}")

        return binary_path

    def find_parameter_file(self, vehicle_type: str, parm_name: Optional[str] = None) -> Path:
        """
        Find parameter file using priority: param_overrides -> param_defaults -> vehicle default.

        Args:
            vehicle_type: Type of ArduPilot vehicle
            parm_name: Specific parameter file name (optional)

        Returns:
            Path to the parameter file

        Raises:
            FileNotFoundError: If no suitable parameter file found
        """
        import logging
        logger = logging.getLogger(__name__)

        # Normalize vehicle type for directory structure
        vehicle_dir_map = {
            'ArduCopter': 'copter',
            'ArduPlane': 'plane',
            'ArduRover': 'rover',
            'ArduSub': 'sub'
        }
        vehicle_dir = vehicle_dir_map.get(vehicle_type, vehicle_type.lower())

        # Default parm files by vehicle
        default_parms = {
            'copter': 'copter.parm',
            'plane': 'plane.parm',
            'rover': 'rover.parm',
            'sub': 'sub.parm'
        }

        param_dir = Path("SITLBinaries") / "Parameters"

        if parm_name:
            # 1. Check param_overrides/{vehicle_dir}/{parm_name}
            override_path = param_dir / "param_overrides" / vehicle_dir / parm_name
            if override_path.exists():
                logger.info(f"🎛️  Using parameter override: {override_path}")
                return override_path

            # 2. Check param_overrides/custom/{parm_name}
            custom_path = param_dir / "param_overrides" / "custom" / parm_name
            if custom_path.exists():
                logger.info(f"🎛️  Using custom parameter: {custom_path}")
                return custom_path

        # 3. Check param_defaults/{vehicle_dir}.parm
        default_path = param_dir / "param_defaults" / f"{vehicle_dir}.parm"
        if default_path.exists():
            logger.info(f"🎛️  Using default parameter: {default_path}")
            return default_path

        # 4. Fall back to vehicle default
        fallback_parm = default_parms.get(vehicle_dir, f"{vehicle_dir}.parm")
        fallback_path = param_dir / "param_defaults" / fallback_parm
        if fallback_path.exists():
            logger.info(f"🎛️  Using fallback parameter: {fallback_path}")
            return fallback_path

        raise FileNotFoundError(f"Could not find parameter file for {vehicle_type} (searched: {parm_name})")

    def _get_sitl_model(self, vehicle_type: str) -> str:
        """
        Get the SITL model name for the given vehicle type.

        Args:
            vehicle_type: Type of ArduPilot vehicle

        Returns:
            SITL model string
        """
        model_map = {
            'ArduCopter': 'quad',
            'ArduPlane': 'plane',
            'ArduRover': 'rover',
            'ArduSub': 'sub'
        }
        return model_map.get(vehicle_type, 'quad')

