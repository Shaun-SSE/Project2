builtin_interfaces/Time stamp

# Parameters send to the charger
bool enabled_set
float32 voltage_set
float32 current_set

# Parameters received from the charger
bool enabled_actual
float32 voltage_actual
float32 current_actual
uint16 power
uint8 temperature_heat_sink
uint8 temperature_pad

# Error and warnings
uint32 error_code
string error_message
uint32 warning_code
string warning_message