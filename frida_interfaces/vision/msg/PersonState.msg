# One person seen by vision, in the frame of PeopleState.header
int32 id                        # stable while tracked; -1 = no tracking
geometry_msgs/Point position    # torso
geometry_msgs/Vector3 facing    # unit vector of where the body faces; all zero = unknown
bool seated
