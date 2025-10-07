"""
Proxy SITL manager for creating SITL instances via proxy server.
"""
import json
import logging
from typing import Optional

import requests

from .base import SITLManagerBase

logger = logging.getLogger(__name__)


class ProxySITLManager(SITLManagerBase):
    """
    Manages SITL instance creation and cleanup via proxy server.
    """

    def __init__(self, system_id: int = 1, ip: str = "127.0.0.1", port: int = 3000):
        super().__init__(system_id)
        self.server_url = f"http://{ip}:{port}"
        self.instance_id = None
        self.wopr_port = None
        # self.gcs_port is set in base class
        self.proxy_instance_id = None

    async def create_sitl(self,
                         vehicle_type: str = "ArduPlane",
                         parm_file: Optional[str] = None,
                         lat: float = 42.791470,
                         lon: float = -82.973982,
                         alt: float = 225.0,
                         yaw: float = 360.0,
                         foreground: bool = False) -> bool:
        """
        Create SITL instance via proxy server and return connection info.
        """
        callsign = "MAVLINK_RECORDER"  # Use consistent callsign

        payload = {
            "vehicleType": vehicle_type,
            "vehicleVariant": f"{vehicle_type.lower()}.parm",
            "callsign": callsign,
            "systemId": self.system_id,  # Use deterministic system ID
            "speedup": 1,
            "lat": lat,
            "lon": lon,
            "alt": alt,
            "yaw": yaw
        }

        try:
            logger.info(f"🚁 Creating SITL instance: {vehicle_type} at ({lat}, {lon}, {alt}m)")
            logger.info(f"📡 Server: {self.server_url}")

            # Make streaming request to proxy endpoint
            url = f"{self.server_url}/api/proxy/instances/start-stream"
            headers = {
                'Content-Type': 'application/json',
                'Accept': 'text/event-stream',
                'Cache-Control': 'no-cache'
            }

            response = requests.post(
                url,
                json=payload,
                headers=headers,
                stream=True,
                timeout=180  # 3 minute timeout
            )

            if response.status_code != 200:
                logger.error(f"❌ HTTP {response.status_code}: {response.text}")
                return False

            # Process Server-Sent Events stream
            return await self._process_sse_stream(response)

        except requests.exceptions.Timeout:
            logger.error("⏰ Request timeout - SITL creation took too long")
            return False
        except requests.exceptions.RequestException as e:
            logger.error(f"🌐 Request failed: {e}")
            return False

    async def _process_sse_stream(self, response) -> bool:
        """
        Process Server-Sent Events stream from SITL creation.
        """
        try:
            for line in response.iter_lines(decode_unicode=True):
                if not line:
                    continue

                # Parse SSE data
                if line.startswith('data: '):
                    data_str = line[6:]  # Remove 'data: ' prefix

                    try:
                        data = json.loads(data_str)
                        status = data.get('status', '')
                        phase = data.get('phase', '')
                        message = data.get('message', '')

                        logger.info(f"📡 SSE Update: {status} - {message}")

                        # Extract port information when available
                        if 'woprPort' in data:
                            self.wopr_port = int(data['woprPort'])
                        # Set GCS port deterministically from system ID
                        self.gcs_port = 6200 + self.system_id
                        if 'instanceId' in data:
                            self.instance_id = data['instanceId']
                        if 'systemId' in data:
                            self.system_id = int(data['systemId'])
                        if 'proxyInstanceID' in data:
                            self.proxy_instance_id = data['proxyInstanceID']

                        # Check for ready status
                        if status == 'ready':
                            logger.info(f"🎯 SITL READY!")
                            logger.info(f"   Instance ID: {self.instance_id}")
                            logger.info(f"   WOPR Port: {self.wopr_port}")
                            logger.info(f"   GCS Port: {self.gcs_port}")
                            logger.info(f"   System ID: {self.system_id}")
                            return True

                        # Check for failure
                        if status == 'failed' or phase == 'failed':
                            logger.error(f"❌ SITL creation failed: {message}")
                            return False

                    except json.JSONDecodeError as e:
                        logger.warning(f"⚠️ Failed to parse SSE data: {data_str}")
                        continue

            logger.error("❌ SSE stream ended without ready status")
            return False

        except Exception as e:
            logger.error(f"💥 Error processing SSE stream: {e}")
            return False

    async def cleanup(self):
        """Terminate SITL instance via proxy server."""
        if not self.proxy_instance_id:
            logger.info("ℹ️ No SITL instance to terminate")
            return

        try:
            logger.info(f"🛑 Terminating SITL instance {self.proxy_instance_id}")
            url = f"{self.server_url}/api/proxy/instances/terminate"

            payload = {
                "proxyInstanceID": self.proxy_instance_id
            }

            response = requests.post(url, json=payload, timeout=30)

            if response.status_code == 200:
                logger.info("✅ SITL instance terminated successfully")
            else:
                logger.warning(f"⚠️ SITL termination returned: HTTP {response.status_code}")

        except Exception as e:
            logger.error(f"❌ Error terminating SITL: {e}")

