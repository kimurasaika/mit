// fall_tree_model.h - the fall decision tree (generated model).
//
// SafeFlowFall by Korn (team): decision tree trained on the UCI Simulated Falls
// and Daily Living Activities dataset (CC BY 4.0), 25 Hz.
//
// Copied from SafeFlowFall/fall_model.h, which train_fall_device.py generated
// ("Do not edit by hand"). Port changes are names only: the macros got a
// FALL_TREE_ prefix (config.h already has FALL_* constants for the threshold
// rule in motion.h), fallPredict() is fallTreePredict() in namespace core.
// Every split, threshold and leaf is unchanged. To retrain, regenerate the
// original file and repeat the renames.
//
// Decision tree, depth 4, accelerometer only, 25 Hz, window 4 s + 4 s.
// Every threshold is below 2 g (largest raw-g split: drop_to_peak_g 1.309 g),
// so the +-8 g LIS3DH range does not limit any split (see fall_tree.h).
#pragma once

#define FALL_TREE_N_FEATURES 6
#define FALL_TREE_TRIGGER_G 1.80f
#define FALL_TREE_PRE_S 4
#define FALL_TREE_POST_S 4

namespace core {

// Feature order: peak_g, min_before_g, drop_to_peak_g, std_g, post_std_g, orientation_change_deg
static inline int fallTreePredict(const float* f) {
  if (f[2] <= 1.309440f) {  // drop_to_peak_g
    if (f[2] <= 1.059865f) {  // drop_to_peak_g
      if (f[0] <= 1.754366f) {  // peak_g
        if (f[4] <= 0.136202f) {  // post_std_g
          return 0;
        } else {
          return 0;
        }
      } else {
        if (f[1] <= 0.822790f) {  // min_before_g
          return 0;
        } else {
          return 0;
        }
      }
    } else {
      if (f[3] <= 0.170120f) {  // std_g
        if (f[3] <= 0.131663f) {  // std_g
          return 0;
        } else {
          return 1;
        }
      } else {
        if (f[1] <= 0.561927f) {  // min_before_g
          return 1;
        } else {
          return 0;
        }
      }
    }
  } else {
    if (f[5] <= 16.411915f) {  // orientation_change_deg
      if (f[4] <= 0.216605f) {  // post_std_g
        if (f[3] <= 0.408147f) {  // std_g
          return 1;
        } else {
          return 0;
        }
      } else {
        if (f[3] <= 0.216262f) {  // std_g
          return 1;
        } else {
          return 0;
        }
      }
    } else {
      if (f[3] <= 0.143563f) {  // std_g
        if (f[5] <= 97.704144f) {  // orientation_change_deg
          return 0;
        } else {
          return 1;
        }
      } else {
        if (f[3] <= 0.542842f) {  // std_g
          return 1;
        } else {
          return 0;
        }
      }
    }
  }
}

}  // namespace core
