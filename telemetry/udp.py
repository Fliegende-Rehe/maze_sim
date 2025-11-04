import asyncio
from .base import BaseTelemetryReceiver


class CallbackDatagramProtocol(asyncio.DatagramProtocol):
    def __init__(self, on_datagram_received) -> None:
        super().__init__()
        self.on_datagram_received = on_datagram_received

    def datagram_received(self, data, addr):
        self.on_datagram_received(data, addr)


class UDPTelemetryReceiver(BaseTelemetryReceiver):
    def __init__(self, tel_host: str = "0.0.0.0", tel_port: int = 5600):
        super().__init__(tel_host, tel_port)
        self.transport = None
        self.protocol = None
    
    async def __aenter__(self):
        await self.connect()
        return self
    
    async def __aexit__(self, exc_type, exc_value, traceback):
        if self.transport:
            self.transport.close()

    async def connect(self):
        """Establish UDP connection"""
        loop = asyncio.get_event_loop()
        self.transport, self.protocol = await loop.create_datagram_endpoint(
            lambda: CallbackDatagramProtocol(self.on_datagram_received),
            local_addr=(self.tel_host, self.tel_port)
        )
        print(f"[telemetry] UDP receiver listening on {self.tel_host}:{self.tel_port}")
    
    def on_datagram_received(self, data, addr):
        """Callback when a UDP datagram is received"""
        self._parse_and_save(data)
