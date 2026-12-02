# A confirmed or candidate victim (BUILD_PLAN 4.2), world ENU.
std_msgs/Header header
uint32 track_id
geometry_msgs/Point position
float32 confidence
uint32 hits
string[] sources       # "rgb", "thermal"
bool confirmed
float32[] crop         # thermal crop, row-major
uint16 crop_rows
uint16 crop_cols
