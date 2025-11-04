import asyncio
import struct
from .base import BaseTelemetryReceiver
from typing import Optional


class TCPTelemetryReceiver(BaseTelemetryReceiver):
    def __init__(self, tel_host: str, tel_port: int):
        super().__init__(tel_host, tel_port)
        self.reader: asyncio.StreamReader | None = None
        self.writer: asyncio.StreamWriter | None = None

        self.task: asyncio.Task | None = None

    async def __aenter__(self):
        self.task = asyncio.create_task(self._connect())
        return self

    async def __aexit__(self, exc_type, exc_value, traceback):
        print("[telemetry] closing TCP connection...")
        if self.task:
            self.task.cancel()

    async def _connect(self):
        """Establish TCP connection and wait for client"""
        server = await asyncio.start_server(
            self._handle_client, self.tel_host, self.tel_port
        )
        print(
            f"[telemetry] waiting for TCP connection on {self.tel_host}:{self.tel_port}..."
        )
        # Wait for first connection
        async with server:
            await server.start_serving()
            # The _handle_client will be called when a client connects
            # We need to wait for the connection to be established
            while self.reader is None:
                await asyncio.sleep(0.1)
            
            await self._serve()
        print("[telemetry] TCP server closed.")

    async def _serve(self):
        """Continuously receive and optionally process telemetry data"""
        while True:
            await self._recv()

    async def _handle_client(self, reader, writer):
        """Handle incoming TCP client connection"""
        addr = writer.get_extra_info("peername")
        print(f"[telemetry] connected from {addr}")
        self.reader = reader
        self.writer = writer

    async def _recv_all(self, size: int) -> Optional[bytes]:
        """Receive exactly size bytes from TCP stream"""
        if self.reader is None:
            return None
        buf = b""
        while len(buf) < size:
            chunk = await self.reader.read(size - len(buf))
            if not chunk:
                return None
            buf += chunk
        return buf

    async def _recv(self):
        """Receive telemetry data over TCP"""
        if self.reader is None:
            return None
        try:
            size_bytes = await self.reader.read(4)
            if not size_bytes:
                return None
            size = struct.unpack("<I", size_bytes)[0]
            data = await self._recv_all(size)
            if not data:
                return None
            self._parse_and_save(data)
        except Exception as e:
            print(f"[telemetry] error receiving TCP data: {e}")
            return None
