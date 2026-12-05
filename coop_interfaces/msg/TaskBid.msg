uint8 EUCLID=0         # straight-line distance
uint8 PATH=1           # A* path length on the shared map

uint32 target_id
uint8 robot_id
uint8 cost_type
float64 cost           # metres, lower wins (= straight or path length depending on cost_type)
float64 straight_line  # always filled, for comparing the two bid types in the report
