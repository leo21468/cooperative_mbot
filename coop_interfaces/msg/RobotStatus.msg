uint8 IDLE=0
uint8 MOVING=1
uint8 REACHED=2
uint8 FAILED=3

uint8 robot_id
uint8 state
bool localized         # true when the pose below is trusted (map TF fresh, or odom source)
uint32 target_id       # current or last task
float64 x              # map-frame pose
float64 y
float64 theta
