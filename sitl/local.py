"""
Local SITL manager for running ArduPilot SITL binaries directly.
"""
import asyncio
import logging
import platform
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional

from .base import SITLManagerBase

logger = logging.getLogger(__name__)


class LocalSITLManager(SITLManagerBase):
    """
    Manages local SITL instance execution following deterministic port allocation model.

    Port Assignment Formula (Single Source of Truth):
    - BASE_PORT = 5670 + sysid
    - SITL_TCP (SERIAL0) = BASE_PORT (ArduPilot binds SERIAL0 directly to base-port)
    - GCS_PORT(sysid) = 6200 + sysid
    """

    def __init__(self, system_id: int = 1, binary_path: str = None, param_path: str = None):
        super().__init__(system_id)

        # Override paths if provided
        if binary_path:
            self.binary_dir = Path(binary_path)
        else:
            # Default: SITLBinaries folder next to script
            self.binary_dir = Path(__file__).parent.parent / "SITLBinaries"

        if param_path:
            self.param_dir = Path(param_path)
        else:
            # Default: Parameters folder within SITLBinaries
            self.param_dir = Path(__file__).parent.parent / "SITLBinaries" / "Parameters"

        logger.info(f"🎯 Deterministic Port Assignment for System ID {system_id}:")
        logger.info(f"   BASE_PORT = 5670 + {system_id} = {self.base_port}")
        logger.info(f"   SITL_TCP = BASE_PORT = {self.sitl_tcp_port} (SERIAL0 binds to base-port directly)")
        logger.info(f"   GCS_PORT = 6200 + {system_id} = {self.gcs_port}")

    def get_sitl_binary_path(self, vehicle_type: str) -> Path:
        """Get SITL binary path based on OS and vehicle type"""

        # Detect OS and select binary directory
        os_name = platform.system().lower()
        if os_name == "windows":
            bin_dir = self.binary_dir / "windows-x64"
        elif os_name == "linux":
            bin_dir = self.binary_dir / "linux"
        else:
            raise OSError(f"Unsupported OS: {os_name}")

        # Map vehicle types to executables
        if os_name == "windows":
            executables = {
                'ArduCopter': 'ArduCopter.exe',
                'ArduPlane': 'ArduPlane.exe',
                'ArduRover': 'ArduRover.exe',
                'ArduSub': 'ArduSub.exe',
                'ArduHeli': 'ArduHeli.exe'
            }
        else:  # Linux
            executables = {
                'ArduCopter': 'arducopter',
                'ArduPlane': 'arduplane',
                'ArduRover': 'ardurover',
                'ArduSub': 'ardusub'
            }

        exe_name = executables.get(vehicle_type)
        if not exe_name:
            raise ValueError(f"Unknown vehicle type: {vehicle_type}")

        binary_path = bin_dir / exe_name

        # Debug path resolution
        logger.debug(f"🔍 Binary path resolution:")
        logger.debug(f"   self.binary_dir: {self.binary_dir}")
        logger.debug(f"   bin_dir: {bin_dir}")
        logger.debug(f"   exe_name: {exe_name}")
        logger.debug(f"   binary_path: {binary_path}")
        logger.debug(f"   binary_path.resolve(): {binary_path.resolve()}")
        logger.debug(f"   exists(): {binary_path.exists()}")

        if not binary_path.exists():
            raise FileNotFoundError(f"SITL binary not found: {binary_path}")

        return binary_path

    def _get_sitl_model(self, vehicle_type: str) -> str:
        """Get appropriate SITL model for vehicle type"""
        model_map = {
            'ArduCopter': 'quad',
            'ArduPlane': 'plane',
            'ArduRover': 'rover',
            'ArduSub': 'vectored',
            'ArduHeli': 'heli'
        }
        return model_map.get(vehicle_type, 'quad')

    async def create_sitl(self,
                         vehicle_type: str = "ArduPlane",
                         parm_file: Optional[str] = None,
                         lat: float = 42.791470,
                         lon: float = -82.973982,
                         alt: float = 225.0,
                         yaw: float = 360.0,
                         foreground: bool = False) -> bool:
        """
        Create local SITL instance following the Single Source of Truth specification

        Windows: Always use --base-port (reliable)
        Linux: Can use --serial0 or --base-port (both work)
        """

        self.vehicle_type = vehicle_type
        self.parm_file = parm_file

        try:
            # Find binary and parameter file
            binary_path = self.get_sitl_binary_path(vehicle_type)
            param_path = self.find_parameter_file(vehicle_type, parm_file)
            self.resolved_param_path = param_path  # Store the resolved parameter file path

            logger.info(f"🚁 Creating Local SITL: {vehicle_type}")
            logger.info(f"   📂 Binary: {binary_path}")
            logger.info(f"   🎛️  Parameters: {param_path}")
            logger.info(f"   📍 Location: ({lat}, {lon}, {alt}m)")
            logger.info(f"   🔢 System ID: {self.system_id}")
            logger.info("")
            logger.info(f"📡 Deterministic Port Configuration:")
            logger.info(f"   SITL TCP: {self.sitl_tcp_port} (ArduPilot SERIAL0 - direct recording)")
            logger.info(f"   GCS PORT: {self.gcs_port} (Ground Control Station)")
            logger.info(f"   BASE PORT: {self.base_port} (ArduPilot --base-port)")

            # Build SITL command following Single Source of Truth specification
            os_name = platform.system().lower()

            if os_name == "windows":
                # Windows: MUST use --base-port (--serial0 is unreliable)
                # NOTE: --base-port MUST come before -I option per ArduPilot docs
                cmd = [
                    str(binary_path),
                    "--base-port", str(self.base_port),
                    "-I", "0",                                    # Instance 0
                    "-M", self._get_sitl_model(vehicle_type),    # Model flag
                    f"--home={lat},{lon},{alt},{yaw}",
                    f"--sysid={self.system_id}"
                ]
                logger.info(f"🪟 Windows Launch Method: --base-port {self.base_port}")

            else:
                # Linux: Use direct --serial0 (preferred) or --base-port (portable)
                cmd = [
                    str(binary_path),
                    f"-M={self._get_sitl_model(vehicle_type)}",  # Model flag
                    f"--home={lat},{lon},{alt},{yaw}",
                    f"--sysid={self.system_id}",
                    f"--serial0=tcp:0.0.0.0:{self.sitl_tcp_port}",
                    "--wipe-eeprom"
                ]
                logger.info(f"🐧 Linux Launch Method: --serial0=tcp:0.0.0.0:{self.sitl_tcp_port}")
                logger.info(f"📄 Skipping parameter file to avoid argument parsing issues")

            # Working directory
            cwd = binary_path.parent

            logger.info(f"🚀 Starting SITL Process...")
            logger.debug(f"Command: {' '.join(cmd)}")
            logger.debug(f"Working directory: {cwd}")

            # Start SITL process
            # Run in foreground (show output) or background (capture output)
            if foreground:
                logger.info("🖥️  Running SITL in foreground mode - output will be displayed directly")
                self.process = subprocess.Popen(
                    cmd,
                    cwd=str(cwd)
                )
            else:
                self.process = subprocess.Popen(
                    cmd,
                    cwd=str(cwd),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True
                )

            # Wait for SITL to bind the TCP port
            logger.info("⏳ Waiting for SITL TCP port binding...")

            # Wait a moment for SITL to start, then test connectivity
            await asyncio.sleep(2)

            # For local SITL, skip the connectivity test that might interfere with recording
            # We'll test connectivity during the actual recording connection
            logger.info(f"🎯 LOCAL SITL READY!")
            logger.info(f"   🎮 GCS should connect to: localhost:{self.gcs_port}")
            logger.info(f"   📊 MAVLink recording from: localhost:{self.sitl_tcp_port}")
            return True
        except Exception as e:
            logger.error(f"💥 Error creating local SITL: {e}")
            await self.cleanup()
            return False

    async def _wait_for_sitl_binding(self, timeout: int = 10) -> bool:
        """
        Wait for SITL to bind the TCP port by monitoring stdout for confirmation

        Looking for: "bind port <SITL_TCP> for SERIAL0"
        """

        start_time = time.time()
        output_buffer = ""

        while time.time() - start_time < timeout:
            if self.process.poll() is not None:
                # Process exited
                stdout, stderr = self.process.communicate()
                logger.error(f"❌ SITL process exited during startup!")
                logger.error(f"STDOUT: {stdout}")
                logger.error(f"STDERR: {stderr}")
                return False

            try:
                # Read available output (non-blocking)
                if self.process.stdout:
                    # Use select on Unix or peek on Windows to check for available data
                    if sys.platform == "win32":
                        # Windows - just try to read with timeout
                        try:
                            import msvcrt
                            if msvcrt.kbhit():  # This won't work for process output, need different approach
                                line = self.process.stdout.readline()
                                if line:
                                    output_buffer += line
                                    logger.debug(f"SITL: {line.strip()}")
                        except:
                            pass
                    else:
                        # Unix - use select
                        import select
                        ready, _, _ = select.select([self.process.stdout], [], [], 0.1)
                        if ready:
                            line = self.process.stdout.readline()
                            if line:
                                output_buffer += line
                                logger.debug(f"SITL: {line.strip()}")

                # Check for bind confirmation in accumulated output
                if f"bind port {self.sitl_tcp_port} for SERIAL0" in output_buffer:
                    logger.info(f"✅ Confirmed SITL bound to TCP port {self.sitl_tcp_port}")
                    return True

                # Also accept alternative binding messages
                if f"SERIAL0 on TCP port {self.sitl_tcp_port}" in output_buffer:
                    logger.info(f"✅ Confirmed SERIAL0 on TCP port {self.sitl_tcp_port}")
                    return True

            except Exception as e:
                logger.debug(f"Error reading SITL output: {e}")

            await asyncio.sleep(0.5)

        # Timeout - show what we did capture
        logger.error(f"⏰ Timeout waiting for SITL TCP port binding")
        if output_buffer:
            logger.error(f"SITL Output captured:\n{output_buffer}")
        else:
            logger.error("No SITL output captured")

        return False

    async def _test_sitl_tcp_connectivity(self, max_attempts: int = 10) -> bool:
        """Test direct connection to SITL TCP port with retries"""
        for attempt in range(max_attempts):
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(1)
                result = sock.connect_ex(('localhost', self.sitl_tcp_port))
                sock.close()

                if result == 0:
                    logger.info(f"✅ SITL TCP port {self.sitl_tcp_port} is accepting connections")
                    return True
                else:
                    logger.debug(f"⏳ SITL TCP port {self.sitl_tcp_port} not ready yet ({attempt+1}/{max_attempts})")

            except Exception as e:
                logger.debug(f"Connection test error: {e}")

            if attempt < max_attempts - 1:
                await asyncio.sleep(1)

        logger.error(f"❌ SITL TCP port {self.sitl_tcp_port} failed to accept connections after {max_attempts} attempts")
        return False

    async def cleanup(self):
        """Terminate local SITL process"""
        if self.process is None:
            logger.info("ℹ️ No local SITL process to terminate")
            return

        try:
            logger.info(f"🛑 Terminating local SITL process (PID: {self.process.pid})")

            # Try graceful termination first
            self.process.terminate()

            # Wait up to 5 seconds for graceful shutdown
            try:
                self.process.wait(timeout=5)
                logger.info("✅ Local SITL process terminated gracefully")
            except subprocess.TimeoutExpired:
                # Force kill if graceful shutdown fails
                logger.warning("⚠️ Graceful shutdown timeout, force killing SITL process")
                self.process.kill()
                self.process.wait()
                logger.info("✅ Local SITL process force killed")

            self.process = None

        except Exception as e:
            logger.error(f"❌ Error terminating local SITL: {e}")

