# A single object candidate detected by the perception pipeline
# Corresponds to VOSA's centroid from clustering.py

std_msgs/Header header

# Object identity
string object_id            # Unique ID (e.g., "bottle_0", "cup_1")
string class_name           # Semantic class name from YOLO (e.g., "bottle")
float32 confidence          # Detection confidence [0.0, 1.0]

# 3D position in robot base frame
geometry_msgs/Point position    # Centroid position (x, y, z) in base frame

# Optional bounding box size estimate
geometry_msgs/Vector3 bbox_size # Approximate object dimensions (w, h, d)
