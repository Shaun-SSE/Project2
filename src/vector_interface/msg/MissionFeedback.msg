builtin_interfaces/Time stamp

# Mission progress
string mission_name
int32 mission_index
float64 mission_progress  # [ % ]

uint8 STATUS_UNINITIALIZED = 0
uint8 STATUS_EXECUTING = 1
uint8 STATUS_SUCCEEDED = 2
uint8 STATUS_ABORTED = 3
uint8 status
