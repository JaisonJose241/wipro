string name                       # ex: "cereal_box"
geometry_msgs/PoseStamped pose    # item centre in base_link
geometry_msgs/Vector3 size        # in m: x depth, y width, z height
string grasp_type                 # "suction" or "fingers"
float32 confidence