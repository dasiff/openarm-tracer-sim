Build task 2 (Dec 28): throwaway study scripts and their outputs, copied from ~/scratch/m7 (outside the repo; they import from the branch's src but are not part of it).
turned_hotplate.py/.out.txt  noise-free hotplate locator error at yaw 0..90 for the three seed parking poses (old box centre vs new footprint fit)
bias_check.py/.out.txt       150 noisy looks per pose and yaw, four versions of the box-centre bias term (as is, removed, x r, r squared / 0.035)
replay_fusion.py             replays the logged hotplate reads of a whole-task run through the real PerceptionFusion with the four bias versions (as_is reproduces the log)
seed_obs.py, seed_obs_var.py true-distance observer used by the seed runs (distances, speeds, contacts and forces, hotplate displacement and tilt); summ.py prints the per-seed table
