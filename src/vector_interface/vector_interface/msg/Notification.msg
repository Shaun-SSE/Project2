builtin_interfaces/Time stamp

# Notification code format:
#
# |  4 bits   |   4 bits   |  8 bits  |
# |  System   | Subsystem  | Error ID |
uint16 code

# Severity of the notification
uint8 INFO=0
uint8 WARN=1
uint8 ERROR=2
uint8 severity

# Message describing the notification
string message

# Array of key/value pairs associated with the notification
diagnostic_msgs/KeyValue[] values