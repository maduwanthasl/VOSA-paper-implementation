# Array of intent scores for all candidates
# Published by vosa_intent at each scoring cycle

std_msgs/Header header
IntentScore[] scores
string inferred_target_id       # ID of the highest-scoring candidate
float32 inferred_confidence     # Confidence of the inferred target
int32 inferred_index            # Index into scores array
