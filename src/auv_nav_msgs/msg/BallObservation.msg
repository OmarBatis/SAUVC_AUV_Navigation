# One ball observation from the separate ball-perception module (not the
# three-class Flare/Gate/Drum detector). Position is metric, in base_link.
builtin_interfaces/Time observed_at
string camera                      # front | down | back | up
string label                       # payload_ball | golf_ball
string context                     # in_claw | in_drum | on_floor | on_flare | free | unknown
string flare_colour                # golf balls: colour of the rod below (red|yellow|blue|unknown)
geometry_msgs/Point position       # base_link [m]
float64[9] position_covariance     # [m^2]
float64 pixel_u
float64 pixel_v
float64 pixel_radius
float64 confidence                 # 0..1 evidence score (not a calibrated probability)
string method
