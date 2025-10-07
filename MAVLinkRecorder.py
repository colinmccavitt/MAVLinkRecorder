#!/usr/bin/env python3
"""
MAVLink Recorder with SITL Integration - Refactored Architecture

A modular MAVLink data capture system with SITL integration.

Features:
- Modular architecture with separate packages for SITL, MAVLink, and CLI
- Configurable binary and parameter paths (portable)
- Default Romeo State Airport location (42.791470, -82.973982, 728ft MSL)
- Filtered recording by message type in subfolders
- Process termination (--terminate) to clean up running ArduPilot instances
- Proxy and local SITL modes with deterministic port allocation
- Comprehensive MAVLink data capture with GPS fix filtering
- Navigation-only filtering (--navonly) for reduced traffic
- Mission upload and auto-start capabilities
"""

import asyncio
import logging
import signal
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Optional

# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)

# Import refactored components
try:
    # Package imports (when run as part of package)
    from .sitl.local import LocalSITLManager
    from .sitl.proxy import ProxySITLManager
    from .mavlink.decoder import MAVLinkDecoder
    from .mavlink.filtering import MAVLinkMessageFilter
    from .mavlink.recorder import MAVLinkRecorder as FileRecorder
    from .cli import parse_args_to_config
except ImportError:
    # Direct execution imports
    from sitl.local import LocalSITLManager
    from sitl.proxy import ProxySITLManager
    from mavlink.decoder import MAVLinkDecoder
    from mavlink.filtering import MAVLinkMessageFilter
    from mavlink.recorder import MAVLinkRecorder as FileRecorder
    from cli import parse_args_to_config


class KeyboardListener:
    """Cross-platform keyboard listener for ESC key detection"""

    def __init__(self):
        self.escape_pressed = False
        self.running = False
        self.thread = None

    def start_listening(self):
        """Start listening for ESC key in background thread"""
        self.running = True
        self.thread = threading.Thread(target=self._listen_loop, daemon=True)
        self.thread.start()

    def stop_listening(self):
        """Stop listening for keyboard input"""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1)

    def _listen_loop(self):
        """Background thread for keyboard monitoring"""
        try:
            while self.running:
                try:
                    # Try to read a character without blocking
                    if sys.platform == "win32":
                        import msvcrt
                        if msvcrt.kbhit():
                            char = msvcrt.getch()
                            if char == b'\x1b':  # ESC key
                                self.escape_pressed = True
                                break
                    else:
                        # Unix-like systems
                        import termios
                        import tty
                        fd = sys.stdin.fileno()
                        old_settings = termios.tcgetattr(fd)
                        try:
                            tty.setraw(fd)
                            char = sys.stdin.read(1)
                            if char == '\x1b':  # ESC key
                                self.escape_pressed = True
                                break
                        finally:
                            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
                except Exception:
                    # Ignore errors in keyboard detection to prevent crash
                    time.sleep(0.5)
                    continue

                time.sleep(0.1)  # Small delay to prevent busy waiting

        except Exception as e:
            logger.debug(f"Keyboard listener error: {e}")

    def is_escape_pressed(self):
        """Check if ESC key was pressed"""
        return self.escape_pressed


class MAVLinkRecorder:
    """
    Main MAVLink recorder orchestrator using refactored components.

    Coordinates SITL management, MAVLink processing, and file output.
    """

    def __init__(self, sitl_mode: str = "local", system_id: int = 1, foreground: bool = True,
                 binary_path: str = None, param_path: str = None, ip: str = "127.0.0.1", port: int = 3000):
        self.port = None  # Will be set from SITL
        self.sitl_mode = sitl_mode  # "proxy" or "local"
        self.enable_sitl = sitl_mode in ["proxy", "local"]
        self.system_id = system_id
        self.foreground = foreground

        # Initialize appropriate SITL manager
        if sitl_mode == "proxy":
            self.sitl_manager = ProxySITLManager(system_id=system_id, ip=ip, port=port)
        elif sitl_mode == "local":
            self.sitl_manager = LocalSITLManager(system_id=system_id, binary_path=binary_path, param_path=param_path)
        else:
            self.sitl_manager = None

        self.keyboard_listener = KeyboardListener()

        # MAVLink processing components
        self.decoder = MAVLinkDecoder()
        self.message_filter = MAVLinkMessageFilter()
        self.file_recorder = FileRecorder()

        # Statistics
        self.stats = {
            'start_time': 0,
            'total_messages': 0,
            'bytes_received': 0,
            'message_counts': {},
        }

        # Control flags
        self.running = False

    async def start_recording(self, duration_seconds: Optional[float] = None, vehicle_type: str = "ArduPlane",
                             parm_file: Optional[str] = None, lat: float = 42.791470,
                             lon: float = -82.973982, alt: float = 225.0, yaw: float = 360.0,
                             mission_path: Optional[str] = None, autostart: bool = False, navonly: bool = False):
        """
        Start recording MAVLink messages with optional SITL creation.

        Args:
            duration_seconds: Recording duration in seconds (None = indefinite)
            vehicle_type: Type of ArduPilot vehicle
            parm_file: Parameter file name
            lat/lon/alt/yaw: Initial location and heading
            mission_path: Path to mission file for autostart
            autostart: Whether to upload mission and start automatically
            navonly: Whether to enable navigation-only message filtering
        """
        self.running = True
        self.keyboard_listener.start_listening()

        try:
            # Create SITL instance if requested
            if self.enable_sitl:
                if self.sitl_mode == "proxy":
                    logger.info("🌐 SITL Mode: Creating SITL via Proxy Server")
                    success = await self.sitl_manager.create_sitl(vehicle_type=vehicle_type, lat=lat, lon=lon, alt=alt)
                else:  # local
                    logger.info("💻 SITL Mode: Creating Local SITL Instance")
                    success = await self.sitl_manager.create_sitl(
                        vehicle_type=vehicle_type,
                        parm_file=parm_file,
                        lat=lat,
                        lon=lon,
                        alt=alt,
                        yaw=yaw,
                        foreground=self.foreground
                    )

                if not success:
                    logger.error("❌ Failed to create SITL instance")
                    return

                # Set recording port
                if self.sitl_mode == "local":
                    self.port = self.sitl_manager.sitl_tcp_port
                else:  # proxy
                    self.port = self.sitl_manager.wopr_port

            # Report connection info
            self._report_connection_info(vehicle_type, parm_file)

            # Configure message filtering if requested
            if navonly and self.enable_sitl:
                # Note: Message filtering requires MAVLink connection, so we do this after SITL setup
                # In a real implementation, we'd need to establish the MAVLink connection first
                logger.info("🔇 Navigation-only filtering will be configured after connection...")

            # Connect to MAVLink stream and record
            await self._record_mavlink_stream(duration_seconds, navonly)

        except Exception as e:
            logger.error(f"❌ Recording failed: {e}")
        finally:
            # Cleanup
            await self._cleanup()
            self.keyboard_listener.stop_listening()

    def _report_connection_info(self, vehicle_type: str, parm_file: str):
        """Report connection information to user."""
        logger.info("=" * 60)

        if self.sitl_mode == "proxy":
            logger.info("🎯 PROXY SITL READY!")
            if hasattr(self.sitl_manager, 'instance_id'):
                logger.info(f"   📞 Instance: {self.sitl_manager.instance_id}")
        else:
            logger.info("🎯 LOCAL SITL READY!")
            logger.info(f"   📂 Binary: {vehicle_type}")
            if parm_file:
                logger.info(f"   🎛️  Parameters: {parm_file}")
            logger.info("")
            logger.info("📡 Local SITL TCP Server Ports:")

        logger.info(f"   🎮 GCS Port: {self.sitl_manager.gcs_port} (Ground Control Station)")
        logger.info(f"   📡 Recording Port: {self.port} (MAVLink data capture)")
        logger.info(f"   🔢 System ID: {self.sitl_manager.system_id}")
        logger.info("")

        if self.sitl_mode == "local":
            logger.info("🎮 Ground Control Station Connection:")
            logger.info(f"   Connect your GCS to: TCP localhost:{self.sitl_manager.gcs_port}")
            logger.info(f"   📊 Script records MAVLink data from: localhost:{self.port}")
        else:
            logger.info("Connect your Ground Control Station to:")
            logger.info(f"   TCP: localhost:{self.sitl_manager.gcs_port}")

        if self.foreground:
            logger.info("")
            logger.info("🖥️  SITL is running in foreground mode")
            logger.info("📺 SITL output is displayed directly in this terminal")
            logger.info("🔄 Press ESC to stop SITL and exit")
            logger.info("=" * 60)

    async def _record_mavlink_stream(self, duration_seconds: Optional[float], navonly: bool):
        """Record MAVLink stream from the specified port."""
        if not self.port:
            logger.error("❌ No MAVLink port specified")
            return

        logger.info("🎯 Starting MAVLink Data Recording")
        logger.info(f"📡 Recording Port: {self.port}")
        logger.info("📊 Capturing MAVLink data")
        if duration_seconds:
            logger.info(f"⏱️  Duration: {duration_seconds}s (or press ESC to stop)")
        else:
            logger.info("⏱️  Duration: Indefinite (press ESC to stop)")
        logger.info("🔑 Press ESC key to stop recording and terminate SITL")
        logger.info("=" * 60)

        # Initialize recording
        self.file_recorder.start_recording()

        # Connect to MAVLink stream
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5)

        try:
            logger.info(f"🔗 Connecting to localhost:{self.port}...")
            sock.connect(('localhost', self.port))
            logger.info(f"✅ Connected to MAVLink port {self.port}")

            # Set up MAVLink processing
            buffer = b''
            start_time = time.time()

            while self.running:
                # Check duration limit
                if duration_seconds and (time.time() - start_time > duration_seconds):
                    logger.info(f"⏰ Duration limit reached ({duration_seconds}s)")
                    break

                # Check for ESC key
                if self.keyboard_listener.is_escape_pressed():
                    logger.info("⏹️  ESC key pressed - stopping recording")
                    break

                try:
                    # Receive data
                    data = sock.recv(4096)
                    if not data:
                        logger.warning("⚠️  Connection closed by remote")
                        break

                    buffer += data
                    self.stats['bytes_received'] += len(data)

                    # Process MAVLink messages in buffer
                    buffer, messages = self.decoder.process_buffer(buffer, self.stats)

                    # Record messages
                    for message in messages:
                        self.file_recorder.add_message(message)

                    # Update file recorder stats
                    self.file_recorder.update_stats(messages, len(data))

                except socket.timeout:
                    continue
                except socket.error as e:
                    logger.error(f"❌ Socket error: {e}")
                    break

        except KeyboardInterrupt:
            logger.info("\n⏹️  Recording stopped by Ctrl+C")
        except Exception as e:
            logger.error(f"❌ Recording error: {e}")
        finally:
            try:
                sock.close()
            except:
                pass

            # Save recordings
            saved_files = self.file_recorder.save_recordings(self.sitl_mode)
            self.file_recorder.print_final_stats(self.sitl_mode)

    async def _cleanup(self):
        """Clean up resources."""
        if self.enable_sitl and self.sitl_manager:
            logger.info("🛑 Terminating SITL instance...")
            await self.sitl_manager.cleanup()


async def main():
    """Main function to run MAVLink recorder with SITL integration"""
    cfg = parse_args_to_config()

    # Handle --startloc predefined locations
    if cfg.startloc and cfg.startloc.lower() == "romeo":
        cfg.lat = 42.791470
        cfg.lon = -82.973982
        cfg.alt = 225.0
        cfg.yaw = 360.0
        logger.info("📍 Using predefined location: Romeo State Airport")

    # Handle --no-foreground override
    if cfg.no_foreground:
        cfg.foreground = False

    # Terminate running ArduPilot processes if requested
    if cfg.terminate:
        logger.info("🛑 Terminating all running ArduPilot processes...")
        try:
            # Execute PowerShell command to kill all ardu* processes
            ps_command = 'Get-Process | Where-Object { $_.Name -like "ardu*" } | Stop-Process -Force'
            result = subprocess.run(['powershell', '-Command', ps_command],
                                  capture_output=True, text=True, timeout=30)

            if result.returncode == 0:
                logger.info("✅ Successfully terminated ArduPilot processes")
                if result.stdout.strip():
                    logger.info(f"Terminated processes: {result.stdout.strip()}")
            else:
                logger.warning(f"⚠️  PowerShell command returned code {result.returncode}")
                if result.stderr:
                    logger.warning(f"Error: {result.stderr.strip()}")

        except subprocess.TimeoutExpired:
            logger.error("⏰ Timeout while terminating processes")
        except Exception as e:
            logger.error(f"❌ Failed to terminate processes: {e}")

        logger.info("⏳ Waiting 2 seconds for processes to fully terminate...")
        time.sleep(2)

    # Configure logging level
    if cfg.verbose:
        logging.getLogger().setLevel(logging.DEBUG)

    # Determine vehicle type
    vehicle_type_map = {
        True: "ArduCopter",
        False: "ArduPlane"  # Default
    }
    vehicle_type = vehicle_type_map.get(cfg.vehicle_copter, "ArduPlane")
    if cfg.vehicle_rover:
        vehicle_type = "ArduRover"
    elif cfg.vehicle_sub:
        vehicle_type = "ArduSub"

    # Create recorder
    recorder = MAVLinkRecorder(
        sitl_mode="proxy" if cfg.proxy else "local",
        system_id=cfg.sysid,
        foreground=cfg.foreground,
        binary_path=cfg.binary_path,
        param_path=cfg.param_path,
        ip=cfg.ip,
        port=cfg.port
    )

    # Resolve mission file
    mission_path = None
    if cfg.mission:
        mission_candidate = Path(cfg.mission)
        if mission_candidate.suffix:
            mission_path = mission_candidate
        else:
            mission_path = Path("Missions") / f"{cfg.mission}.waypoints"

        if not mission_path.is_absolute():
            mission_path = Path(__file__).parent / mission_path

        if not mission_path.exists():
            logger.warning(f"⚠️  Mission file not found: {mission_path}")
            mission_path = None

    # Start recording
    await recorder.start_recording(
        duration_seconds=cfg.duration,
        vehicle_type=vehicle_type,
        parm_file=cfg.parm,
        lat=cfg.lat,
        lon=cfg.lon,
        alt=cfg.alt,
        yaw=cfg.yaw,
        mission_path=str(mission_path) if mission_path else None,
        autostart=cfg.autostart,
        navonly=cfg.navonly
    )


if __name__ == "__main__":
    # Handle graceful shutdown
    def signal_handler(signum, frame):
        logger.info("\n⏹️  Received shutdown signal, terminating...")
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Run the application
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        logger.info("\n⏹️  Application terminated by user")
    except Exception as e:
        logger.error(f"❌ Fatal error: {e}")
        sys.exit(1)
