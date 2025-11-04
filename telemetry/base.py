import asyncio
from .utils import Telemetry, parse_telemetry


class BaseTelemetryReceiver:
    def __init__(self, tel_host: str = "0.0.0.0", tel_port: int = 5600):
        self.tel_host = tel_host
        self.tel_port = tel_port

        self.telemetry: Telemetry | None = None
        self.event = asyncio.Event()
    
    def _parse_and_save(self, data: bytes):
        telemetry = parse_telemetry(data)
        if telemetry is None:
            return
        self.telemetry = telemetry
        self.event.set()

    def __aiter__(self):
        return self

    async def __anext__(self):
        while True:
            await self.event.wait()
            self.event.clear()
            if self.telemetry is None:
                continue
            return self.telemetry

    async def __aenter__(self):
        raise NotImplementedError

    async def __aexit__(self, exc_type, exc_value, traceback):
        raise NotImplementedError
