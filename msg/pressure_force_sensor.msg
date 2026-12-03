# Pressure-type Force sensor readings
#
# This custom uORB message is used by the force_sensor module to publish
# sensor values read from an external device connected via the TELEM1
# port. A timestamp is required so that the PX4 logger can record the topic.

uint64 timestamp               # [us] Time since system boot.
int32 data1                 # Sensor 1 reading (0-9999)
int32 data2                 # Sensor 2 reading (0-9999)
int32 data3                 # Sensor 3 reading (0-9999)
int32 data4                 # Sensor 4 reading (0-9999)

uint8 ORB_QUEUE_LENGTH = 1
# uint8 ORB_QUEUE_LENGTH = 8     # allow a small queue in case of delays
