uint8 T=0
uint8 O=1
uint8 X=2
uint8 UNKNOW=3

std_msgs/Header header        # use header.frame_id for the marker frame
uint8 type                   # one of the constants above
uint64 id
geometry_msgs/Point position # x,y,z
geometry_msgs/Vector3 normal # nx,ny,nz