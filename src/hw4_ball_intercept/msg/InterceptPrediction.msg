std_msgs/Header header                     # Timestamp of newest image used
builtin_interfaces/Time published_at      # Simulation clock at publication
uint64 throw_id
uint8 PRE_BOUNCE=1
uint8 POST_BOUNCE=2
uint8 phase
bool valid
bool event                                # At most one stable event per phase and throw
string status
uint32 sample_count
float64 fit_rmse_m
float64 plane_x_m
bool has_first
builtin_interfaces/Time first_at
geometry_msgs/Point first_landing         # Physical tabletop point (z=0.76)
geometry_msgs/Vector3 incoming_velocity
builtin_interfaces/Time trajectory_at     # Anchor for the bounce model or visual fit
geometry_msgs/Point trajectory_center
geometry_msgs/Vector3 trajectory_velocity
bool has_net_crossing
builtin_interfaces/Time net_at
geometry_msgs/Point net_center
bool net_clear                            # Predicted geometric clearance
bool net_observed                         # Vision confirms exit on receiving side
bool has_second
bool second_on_table
builtin_interfaces/Time second_at
geometry_msgs/Point second_landing        # Plane z=0.76, even when outside the table
builtin_interfaces/Time intercept_at
geometry_msgs/Point intercept
geometry_msgs/Vector3 intercept_velocity
float64 remaining_s                       # Predicted intercept time minus actual publish clock
