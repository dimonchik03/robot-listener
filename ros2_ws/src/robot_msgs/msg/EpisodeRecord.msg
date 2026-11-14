# One "come here" episode, published once at episode end. This is the primary
# machine-readable artifact of the evaluation chapter: the pytest harness
# subscribes to it directly and episode_logger mirrors it to CSV/JSONL, so no
# metric is ever recovered by parsing log text.
std_msgs/Header header

string run_id
uint32 episode_index
string outcome              # ok | failed | stopped_by_user | episode_timeout

# --- DoA angular error -------------------------------------------------------
float32 azimuth_base_deg
float32 gt_azimuth_deg
float32 doa_error_deg
float32 sigma_deg
float32 resultant_r
uint16 n_frames_raw
uint16 n_frames_gated
string gate_reject_reason
float32 yaw_drift_deg

# --- Grounding ---------------------------------------------------------------
uint8 status
string detail
uint8 n_scans_in_window
uint8 n_scans_used
bool scan_window_substituted
uint16 n_clusters
uint16 n_candidates
float32 s_max
float32 s_second
uint8 chosen_k_scans
bool chosen_paired
bool map_veto_applied
bool tf_fallback_latest

# --- Position error ----------------------------------------------------------
geometry_msgs/Point person_estimate
geometry_msgs/Point gt_person
float32 person_error_m
string fix_kind             # cluster | bearing_only | triangulated

# --- Utterance economy -------------------------------------------------------
uint16 utterance_index
uint16 n_utterances_total
string rung_used
bool bonus_round_used

# --- Latency (seconds, sim clock) --------------------------------------------
float32 latency_utt_end_to_goal_accept_s
float32 latency_utt_end_to_first_motion_s
float32 latency_ground_s

# --- Arrival -----------------------------------------------------------------
geometry_msgs/Point final_position
float32 final_yaw
float32 arrival_error_m
float32 arrival_bearing_err_deg

# --- Configuration under test (so a CSV row is self-describing) --------------
float32 cfg_doa_sigma_deg
float32 cfg_doa_bias_deg
float32 cfg_distance_m
string cfg_scenario
int32 cfg_seed
