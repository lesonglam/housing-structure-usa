from time import sleep
from pymodbus.client import ModbusSerialClient

PORT = "COM3"          # change this
BAUD = 115200
SLAVE_ID = 1

IREG_START = 0
IREG_COUNT = 3

client = ModbusSerialClient(
    port=PORT,
    baudrate=BAUD,
    parity="N",
    stopbits=1,
    bytesize=8,
    timeout=0.2,
)

if not client.connect():
    raise RuntimeError(f"Could not open Modbus RTU client on {PORT}")

print(f"Connected to {PORT} @ {BAUD}, slave={SLAVE_ID}")

try:
    while True:
        rr = client.read_input_registers(
            address=IREG_START,
            count=IREG_COUNT,
            slave=SLAVE_ID,
        )

        if rr.isError():
            print("Read error:", rr)
        else:
            regs = rr.registers
            heartbeat = regs[0]
            lo = regs[1]
            hi = regs[2]
            counter32 = (hi << 16) | lo

            print(
                f"heartbeat={heartbeat:5d} | "
                f"lo={lo:5d} hi={hi:5d} | "
                f"counter32={counter32}"
            )

        sleep(1.0)

finally:
    client.close()