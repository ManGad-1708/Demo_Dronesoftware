# Output of discovery (BUILD_PLAN 3.1). Latched topic /sar/capability_manifest.
std_msgs/Header header
string airframe_name
string frame_type
uint8 motor_count
uint8 battery_cells
string estimator
string obstacle_sensor
float32 d_sense_m
float32 perception_latency_s
float32 max_tilt_deg
string[] sensor_types
string[] allowed_missions
string[] warnings
string yaml            # the full manifest (sar_autonomy.discovery.CapabilityManifest.to_dict)
