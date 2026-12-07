# Latest source image stamp. Zero when no source observation exists.
std_msgs/Header header
# ROS simulation clock sampled at the publication, independent of the image stamp.
builtin_interfaces/Time published_at
# Descending intersection time. The intersection fields apply only when has_intersection.
builtin_interfaces/Time contact_at
# Physical table-top plane (z = 0.76 m), projected from the predicted ball center.
geometry_msgs/Point landing
uint8 NONE=0
uint8 LEFT=1
uint8 CENTER=2
uint8 RIGHT=3
uint8 region
bool has_intersection
bool valid
# True on the single immutable decision event for a throw.
bool decision
uint64 throw_id
uint32 sample_count
float64 span_s
# A negative value means there is no fit.
float64 rmse_m
uint32 stable_count
string status
