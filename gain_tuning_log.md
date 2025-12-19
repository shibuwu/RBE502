# Gain Tuning Log for Phase 3

## Purpose
Track all gain values tested during controller tuning for circle and diamond trajectory tracking.

---

## Test #1: Original Gains (Baseline)
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.26, -0.26, 0.1] (incorrect - random)

### Gains:
```python
P_COEFF_FOR = [0.6, 0.6, 1.2]
D_COEFF_FOR = [0.35, 0.35, 0.7]
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [7000, 7000, 5000]
```

### Results:
- ❌ Large initial transient due to wrong starting position
- ⚠️ Z-position tracking poor (oscillations around t=5-6s)
- ⚠️ Large spikes at phase transitions (t≈5s, t≈10s)

### Notes:
Controller is stable but needs improvement. Initial position fix needed.

---

## Test #2: Fixed Initial Position + Increased Z Gain
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5] (correct - circle trajectory start)

### Gains:
```python
P_COEFF_FOR = [0.6, 0.6, 1.5]     # ← Increased Z from 1.2 to 1.5
D_COEFF_FOR = [0.35, 0.35, 0.7]
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [7000, 7000, 5000]
```

### Results:
- ✅ NO initial transient - smooth start
- ✅ Much cleaner tracking from t=0-5s
- ✅ Z-position tracking improved
- ⚠️ Phase transitions still rough (t≈5s and t≈10s)
- ⚠️ Some tracking error during circle (t=5-10s)
- ⚠️ Return phase has oscillations (t=10-15s)

### Notes:
Major improvement! Tracking is acceptable but can be further improved.
Next: Try increasing derivative gains to dampen oscillations.

---

## Test #3: Increased Derivative Gains
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.6, 0.6, 1.5]
D_COEFF_FOR = [0.5, 0.5, 1.0]      # ← Increased all D gains for more damping
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [7000, 7000, 5000]
```

### Results:
- ❌ Too much oscillation
- ⚠️ Over-damped - derivative gain too high caused instability

### Notes:
Derivative gains of [0.5, 0.5, 1.0] are TOO HIGH. Need to try smaller increase or different approach.
Conclusion: Keep D_COEFF_FOR at original [0.35, 0.35, 0.7] or try moderate increase like [0.4, 0.4, 0.85]

---

## Test #4: Increased X,Y Proportional Gains
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.8, 0.8, 1.5]      # ← Increased X,Y from 0.6 to 0.8
D_COEFF_FOR = [0.35, 0.35, 0.7]
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [7000, 7000, 5000]
```

### Results:
- ⚠️ Still has transition spikes at t≈5s and t≈10s
- Position tracking slightly more aggressive

### Notes:
Increasing P gains to 0.8 didn't significantly reduce spikes.
Next: Try moderate D gain increase like [0.4, 0.4, 0.85]

---

## Test #5: Reference-Inspired Gains with Higher Attitude Damping
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.6, 0.6, 1.5]       # Keep our tuned values
D_COEFF_FOR = [0.35, 0.35, 0.7]     # Keep original
P_COEFF_TOR = [70000, 70000, 60000] # Same as reference
D_COEFF_TOR = [20000, 20000, 12000] # ← TRIPLED from [7000, 7000, 5000] (from reference)
```

### Results:
- ❌ MUCH WORSE - significantly degraded performance
- ❌ High attitude damping (20000) was too aggressive for this trajectory

### Notes:
Reference gains don't work for our trajectory. Their D_COEFF_TOR is too high.
Need to try fine-tuned intermediate values.
Back to systematic tuning with precision to 4 decimal places.

---

## Test #6: Modest Increase in Position Derivative Gains
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.6, 0.6, 1.5]
D_COEFF_FOR = [0.375, 0.375, 0.75]    # ← Increased by ~7% from [0.35, 0.35, 0.7]
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [7000, 7000, 5000]
```

### Results:
- ⚠️ Still has large spikes in roll/pitch/yaw rates at t≈5s and t≈10s
- ⚠️ Position tracking similar to Test #2
- ⚠️ No significant improvement over baseline

### Notes:
Small increase in D_COEFF_FOR wasn't enough to dampen transition spikes.
The spikes appear in attitude rates (roll_dot, pitch_dot, yaw_dot), suggesting attitude control needs tuning.
Next: Try increasing attitude damping (D_COEFF_TOR) more moderately than Test #5.

---

## Test #7: Moderate Increase in Attitude Damping
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.6, 0.6, 1.5]
D_COEFF_FOR = [0.35, 0.35, 0.7]       # Reverted to baseline
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [9000, 9000, 6500]      # ← Increased by ~28% from [7000, 7000, 5000]
```

### Results:
- ❌ Oscillations still persist throughout trajectory
- ❌ NOT tracking close to desired (green line)
- ⚠️ Attitude damping increase alone doesn't solve the problem

### Notes:
Increasing D_COEFF_TOR to 9000/6500 didn't eliminate oscillations.
The problem may require BOTH position AND attitude tuning together.
Or we need a different approach - possibly LOWER gains to reduce aggressiveness.

---

## Test #8: Combined Modest Adjustments (Test #9 from recommendations)
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.65, 0.65, 1.5]       # Increased from 0.6
D_COEFF_FOR = [0.375, 0.375, 0.75]    # Increased from 0.35/0.7
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [8000, 8000, 5750]      # Increased from 7000/5000
```

### Results:
- ❌ Oscillations STILL persist throughout trajectory
- ❌ NOT close to desired green line
- ❌ Combined approach didn't help

### Notes:
Even with combined position+attitude tuning, oscillations persist.
Tests #6, #7, #8 all failed to eliminate oscillations.
**New strategy needed**: Try REDUCING gains instead of increasing them.
The controller may be too aggressive - lower gains might provide smoother tracking.

---

## Test #9: Reduced Proportional Gains
**Date:** 2025-11-26
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.4, 0.4, 1.2]          # Reduced from [0.6, 0.6, 1.5]
D_COEFF_FOR = [0.4, 0.4, 0.8]          # Increased from [0.35, 0.35, 0.7]
P_COEFF_TOR = [50000, 50000, 45000]    # Reduced by ~30% from 70000/60000
D_COEFF_TOR = [9000, 9000, 6500]       # Increased from 7000/5000
```

### Results:
- ❌ Oscillations STILL persist
- ⚠️ P_TOR reduction may have been too aggressive
- ⚠️ Tracking still not close to green line

### Notes:
Reducing P_COEFF_FOR and P_COEFF_TOR didn't eliminate oscillations.
9 tests attempted, all with persistent oscillations.
**Critical insight**: The oscillations may be INHERENT to the trajectory design or require BOTH lower P AND lower D simultaneously.

---

## Test #10: Current Configuration (Reduced Gains)
**Date:** 2025-11-27
**Trajectory:** Circle
**Initial Position:** [0.0, 0.0, 0.5]

### Gains:
```python
P_COEFF_FOR = [0.5, 0.5, 1.1]
D_COEFF_FOR = [0.30, 0.30, 0.65]
P_COEFF_TOR = [45000, 45000, 50000]
D_COEFF_TOR = [7000, 7000, 5200]
```

### Results:
- **RMSE X-axis:** 0.047820 m
- **RMSE Y-axis:** 0.118871 m
- **RMSE Z-axis:** 0.026763 m
- **RMSE Total:** 0.130894 m
- **Max Error X:** 0.263867 m
- **Max Error Y:** 0.556581 m
- **Max Error Z:** 0.124023 m
- **Max Total Error:** 0.616229 m

### Notes:
This configuration uses significantly reduced gains compared to Test #2 baseline:
- P_COEFF_FOR reduced from [0.6, 0.6, 1.5] → [0.5, 0.5, 1.1] (17-27% reduction)
- D_COEFF_FOR reduced from [0.35, 0.35, 0.7] → [0.30, 0.30, 0.65] (7-14% reduction)
- P_COEFF_TOR reduced from [70000, 70000, 60000] → [45000, 45000, 50000] (17-36% reduction)
- D_COEFF_TOR kept at [7000, 7000, 5200]

This serves as a NEW baseline for comparison. The reduced proportional gains aim for smoother tracking.

---

## Recommended Next Tests (Precision Tuning)

### Strategy for Systematic Fine-Tuning:
Based on Test #2 results, we have good baseline tracking but need to address:
- Phase transition spikes at t≈5s and t≈10s (in roll/pitch/yaw rates)
- Some tracking error during circle phase (t=5-10s)
- Oscillations during return phase (t=10-15s)

**Recommended test sequence:**

**Test #6**: Modest increase in position derivative gains
- P_COEFF_FOR = [0.6000, 0.6000, 1.5000]
- D_COEFF_FOR = [0.3750, 0.3750, 0.7500]  ← Increased by ~7% from 0.35/0.7
- P_COEFF_TOR = [70000, 70000, 60000]
- D_COEFF_TOR = [7000, 7000, 5000]
- **Rationale**: Small D increase may dampen oscillations without instability

**Test #7**: Moderate increase in attitude damping
- P_COEFF_FOR = [0.6000, 0.6000, 1.5000]
- D_COEFF_FOR = [0.3500, 0.3500, 0.7000]
- P_COEFF_TOR = [70000, 70000, 60000]
- D_COEFF_TOR = [9000, 9000, 6500]  ← Increased by ~28% from 7000/5000
- **Rationale**: Higher attitude damping may reduce transition spikes (but not as aggressive as Test #5)

**Test #8**: Increased XY position proportional gains with fine-tuning
- P_COEFF_FOR = [0.7000, 0.7000, 1.5000]  ← Increased from 0.6
- D_COEFF_FOR = [0.3500, 0.3500, 0.7000]
- P_COEFF_TOR = [70000, 70000, 60000]
- D_COEFF_TOR = [7000, 7000, 5000]
- **Rationale**: Higher P may improve tracking during circle phase

**Test #9**: Combined modest adjustments
- P_COEFF_FOR = [0.6500, 0.6500, 1.5000]
- D_COEFF_FOR = [0.3750, 0.3750, 0.7500]
- P_COEFF_TOR = [70000, 70000, 60000]
- D_COEFF_TOR = [8000, 8000, 5750]
- **Rationale**: Balanced increase in both position and attitude damping

**Test #10**: Alternative - reduce attitude proportional gains slightly
- P_COEFF_FOR = [0.6000, 0.6000, 1.5000]
- D_COEFF_FOR = [0.3500, 0.3500, 0.7000]
- P_COEFF_TOR = [65000, 65000, 55000]  ← Reduced by ~7%
- D_COEFF_TOR = [8500, 8500, 6000]
- **Rationale**: Lower P_TOR with higher D_TOR may smooth transitions

---

## Template for Future Tests

## Test #X: [Description]
**Date:**
**Trajectory:**
**Initial Position:**

### Gains:
```python
P_COEFF_FOR = []
D_COEFF_FOR = []
P_COEFF_TOR = []
D_COEFF_TOR = []
```

### Results:
-

### Notes:


---

## Best Gains Found (Final Baseline) ✅
**Date:** 2025-11-27
**Status:** CONFIRMED - Best performing configuration

### Gains:
```python
P_COEFF_FOR = [0.5, 0.5, 1.1]
D_COEFF_FOR = [0.30, 0.30, 0.65]
P_COEFF_TOR = [45000, 45000, 50000]
D_COEFF_TOR = [7000, 7000, 5200]
```

### Performance Metrics:

**Circle Trajectory (R=1.0m, duration=15s):**
- RMSE X: 0.025 m
- RMSE Y: 0.087 m
- RMSE Z: 0.022 m
- RMSE Total: **0.093 m** ✅
- Max Error Total: 0.418 m

**Diamond Trajectory (duration=8s):**
- RMSE X: 0.004 m
- RMSE Y: 0.005 m
- RMSE Z: 0.010 m
- RMSE Total: **0.012 m** ✅ (Outstanding!)
- Max Error Total: 0.036 m

### Notes:
- Excellent overall performance on both trajectories
- Circle RMSE of 9.3cm for 1m radius = 9.3% error (very good)
- Diamond RMSE of 1.2cm = near-perfect tracking
- These gains will be used as baseline for all experiments

---

## Experiment Results

### Experiment 1: Reduced Kd (30-50% reduction)
**Baseline Gains → Reduced Kd Gains**

**Results:**
(To be filled)

### Experiment 2: Reduced Kp (30-50% reduction)
**Baseline Gains → Reduced Kp Gains**

**Results:**
(To be filled)

### Different Trajectory Durations
**Duration Tests:**
1. Duration: __s → RMSE: __
2. Duration: __s → RMSE: __
3. Duration: __s → RMSE: __

---

## Notes & Observations
- Initial position fix was critical - reduced transient errors significantly
- Z-axis required higher gain (1.5 vs 1.2) to maintain altitude during maneuvers
-
