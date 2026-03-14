# Intent score for a single object candidate
# Implements VOSA confidence = w1 * dot(u_h, u_r) + w2 * exp(-dist)

string object_id                # Matching ObjectCandidate.object_id
float32 raw_confidence          # Raw confidence score [0.0, 1.0]
float32 smoothed_confidence     # EMA-smoothed confidence
float32 cosine_similarity       # Directional agreement component
float32 distance_score          # Distance proximity component
float32 alpha                   # Computed autonomy level [0.0, alpha_max]
geometry_msgs/Vector3 direction # Unit vector from EE to object (in base frame)
float32 distance                # Euclidean distance from EE to object (meters)
