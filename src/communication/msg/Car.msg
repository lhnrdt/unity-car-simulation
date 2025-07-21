# Car.msg
# Information about a single detected car
bool isObstacle
float32 distance
geometry_msgs/Point position 
geometry_msgs/PolygonStamped bbox  # Bounding box polygon in image coordinates 