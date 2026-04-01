import time
import threading
import queue
from dataclasses import dataclass
from typing import Optional

from pymodbus.client import ModbusSerialClient

import logging

logging.getLogger("pymodbus").disabled = True
logging.getLogger("pymodbus.logging").disabled = True


@dataclass
class Telemetry:
    direction: int
    count: int
    recv_time: float


class ModbusWorker:
    def __init__(self):
        self.client: Optional[ModbusSerialClient] = None
        self.thread: Optional[threading.Thread] = None
        self.stop_evt = threading.Event()

        self.telemetry_q: "queue.Queue[Telemetry]" = queue.Queue()
        self.status_q: "queue.Queue[str]" = queue.Queue()

        self._lock = threading.Lock()

        self._port = None
        self._baud = None
        self._slave_id = None
        self._poll_ms = 50
        self._ireg_state = 0
        self._ireg_count_lo = 1
        self._ireg_count_hi = 2

    def connect(
        self,
        port: str,
        baud: int,
        slave_id: int,
        timeout: float,
        poll_ms: int,
        ireg_state: int,
        ireg_count_lo: int,
        ireg_count_hi: int,
    ):
        self.disconnect()

        self._port = port
        self._baud = baud
        self._slave_id = slave_id
        self._poll_ms = poll_ms
        self._ireg_state = ireg_state
        self._ireg_count_lo = ireg_count_lo
        self._ireg_count_hi = ireg_count_hi

        self.client = ModbusSerialClient(
            port=port,
            baudrate=baud,
            parity="N",
            stopbits=1,
            bytesize=8,
            timeout=timeout,
        )

        if not self.client.connect():
            self.client = None
            raise RuntimeError(f"Failed to open Modbus serial client on {port}")

        self.stop_evt.clear()
        self.thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.thread.start()
        self.status_q.put(f"Connected: {port} @ {baud}")

    def disconnect(self):
        self.stop_evt.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        self.thread = None

        if self.client:
            try:
                self.client.close()
            except Exception:
                pass
        self.client = None
        self.status_q.put("Disconnected")

    def write_command(self, reg_addr: int, value: int):
        with self._lock:
            if not self.client:
                raise RuntimeError("Modbus client not connected")
            rr = self.client.write_register(address=reg_addr, value=value, slave=self._slave_id)
            if rr.isError():
                raise RuntimeError(f"Modbus write error: {rr}")

    def zero_encoder(self, reg_addr: int):
        self.write_command(reg_addr, 1)

    def _reader_loop(self):
        while not self.stop_evt.is_set():
            try:
                with self._lock:
                    if not self.client:
                        time.sleep(0.05)
                        continue

                    rr = self.client.read_input_registers(
                        address=self._ireg_state,
                        count=3,
                        slave=self._slave_id,
                    )

                if rr.isError():
                    self.status_q.put(f"Read error: {rr}")
                    time.sleep(self._poll_ms / 1000.0)
                    continue

                regs = rr.registers
                direction = regs[0]
                lo = regs[1]
                hi = regs[2]
                raw = (hi << 16) | lo
                if raw & 0x80000000:
                    raw -= 0x100000000

                self.telemetry_q.put(
                    Telemetry(
                        direction=direction,
                        count=raw,
                        recv_time=time.time(),
                    )
                )

            except Exception as e:
                self.status_q.put(f"Modbus exception: {e}")

            time.sleep(self._poll_ms / 1000.0)