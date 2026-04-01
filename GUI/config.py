# config.py

# ---------------- Modbus ----------------
MODBUS_SLAVE_ID = 1
DEFAULT_BAUD = 115200 
SERIAL_TIMEOUT_S = 0.5

GUI_POLL_MS = 100

# Register map
HREG_COMMAND = 0
HREG_ZERO = 1

IREG_STATE = 0
IREG_COUNT_LO = 1
IREG_COUNT_HI = 2

CMD_STOP = 0
CMD_FWR = 1
CMD_REV = 2

# ---------------- Encoder scaling ----------------
# Set this to your linear encoder scale
# Example:
# if your encoder gives 1000 counts per inch, use 1000.0
ENCODER_COUNTS_PER_INCH = 5090.0

# Optional zero offset in counts
ENCODER_ZERO_OFFSET_COUNTS = 0

# If forward motion makes counts go down instead of up
INVERT_POSITION = False

# Physical travel limits
MIN_INCHES = 0.0
MAX_INCHES = 16.0

# Control tolerance
TOL_INCHES = 0.03

# Re-send command while moving
COMMAND_REPEAT_MS = 120

# If telemetry is stale for too long, stop
TELEMETRY_TIMEOUT_S = 2.0

# Require fresh telemetry before Start
REQUIRE_TELEMETRY_BEFORE_START = True