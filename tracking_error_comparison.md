# Tracking Error Comparison Report
**Date:** 2025-11-27
**Trajectory:** Circle (15 seconds: 5s line + 5s circle + 5s return)

---

## Executive Summary

This report compares the tracking performance of the current controller configuration (Test #10) with the baseline configuration (Test #2). The analysis uses Root Mean Square Error (RMSE) metrics calculated across all three axes (X, Y, Z) during circle trajectory tracking.

---

## Gain Configurations

### Baseline Configuration (Test #2)
**Date:** 2025-11-26

```python
P_COEFF_FOR = [0.6, 0.6, 1.5]      # Position loop proportional gains
D_COEFF_FOR = [0.35, 0.35, 0.7]    # Position loop derivative gains
P_COEFF_TOR = [70000, 70000, 60000]  # Attitude loop proportional gains
D_COEFF_TOR = [7000, 7000, 5000]     # Attitude loop derivative gains
```

**Characteristics:**
- First successful configuration with correct initial position [0, 0, 0.5]
- Moderate position gains
- High attitude proportional gains (70k/60k)
- Standard attitude derivative gains
- Qualitative assessment: Acceptable tracking with some oscillations at phase transitions

---

### Current Configuration (Test #10)
**Date:** 2025-11-27

```python
P_COEFF_FOR = [0.5, 0.5, 1.1]        # Position loop proportional gains
D_COEFF_FOR = [0.30, 0.30, 0.65]     # Position loop derivative gains
P_COEFF_TOR = [45000, 45000, 50000]  # Attitude loop proportional gains
D_COEFF_TOR = [7000, 7000, 5200]     # Attitude loop derivative gains
```

**Characteristics:**
- Reduced position proportional gains (17-27% reduction)
- Reduced position derivative gains (7-14% reduction)
- Significantly reduced attitude proportional gains (17-36% reduction)
- Slightly increased attitude derivative gains on yaw (+4%)
- Designed for smoother, less aggressive tracking

---

## Gain Changes Analysis

| Parameter | Baseline (Test #2) | Current (Test #10) | Change (Δ) | % Change |
|-----------|-------------------|-------------------|-----------|----------|
| **P_COEFF_FOR[X]** | 0.60 | 0.50 | -0.10 | -16.7% |
| **P_COEFF_FOR[Y]** | 0.60 | 0.50 | -0.10 | -16.7% |
| **P_COEFF_FOR[Z]** | 1.50 | 1.10 | -0.40 | -26.7% |
| **D_COEFF_FOR[X]** | 0.35 | 0.30 | -0.05 | -14.3% |
| **D_COEFF_FOR[Y]** | 0.35 | 0.30 | -0.05 | -14.3% |
| **D_COEFF_FOR[Z]** | 0.70 | 0.65 | -0.05 | -7.1% |
| **P_COEFF_TOR[Roll]** | 70000 | 45000 | -25000 | -35.7% |
| **P_COEFF_TOR[Pitch]** | 70000 | 45000 | -25000 | -35.7% |
| **P_COEFF_TOR[Yaw]** | 60000 | 50000 | -10000 | -16.7% |
| **D_COEFF_TOR[Roll]** | 7000 | 7000 | 0 | 0.0% |
| **D_COEFF_TOR[Pitch]** | 7000 | 7000 | 0 | 0.0% |
| **D_COEFF_TOR[Yaw]** | 5000 | 5200 | +200 | +4.0% |

**Key Observations:**
- Largest reductions in attitude proportional gains (35.7% for roll/pitch)
- Significant Z-axis position gain reduction (26.7%)
- Conservative derivative gain reductions
- Overall trend: Less aggressive control authority

---

## RMSE Performance Comparison

### Test #10 (Current) - Quantitative Metrics

| Metric | X-axis | Y-axis | Z-axis | Total (3D) |
|--------|--------|--------|--------|------------|
| **RMSE (m)** | 0.047820 | 0.118871 | 0.026763 | 0.130894 |
| **Max Error (m)** | 0.263867 | 0.556581 | 0.124023 | 0.616229 |

**Normalized RMSE (% of trajectory scale):**
- Trajectory radius: 0.3 m
- X-axis RMSE: 15.9% of radius
- Y-axis RMSE: 39.6% of radius (largest error)
- Z-axis RMSE: 8.9% of radius (best tracking)

---

### Test #2 (Baseline) - Qualitative Assessment

**Note:** Test #2 did not have RMSE calculation implemented. Assessment based on visual inspection of plots and CSV data from previous session.

**Qualitative Observations:**
- ✅ No initial transient (correct starting position)
- ✅ Clean tracking from t=0-5s during line segment
- ✅ Z-position tracking improved over Test #1
- ⚠️ Phase transitions rough at t≈5s (line→circle) and t≈10s (circle→return)
- ⚠️ Some tracking error during circle phase (t=5-10s)
- ⚠️ Oscillations during return phase (t=10-15s)
- ⚠️ Large spikes in roll/pitch/yaw rates at transitions

**Estimated Performance (from visual inspection):**
- Overall tracking considered "acceptable but improvable"
- Oscillations and spikes present but system stable
- Position tracking reasonably close to desired trajectory

---

## Comparative Analysis

### Which Configuration Performs Better?

**Without quantitative RMSE for Test #2, we cannot make a definitive numerical comparison.**

However, we can analyze:

1. **Test #10 Performance Assessment:**
   - RMSE Total: 0.131 m (13.1 cm average error)
   - Y-axis has highest error (11.9 cm RMSE)
   - Z-axis has best performance (2.7 cm RMSE)
   - Maximum error of 61.6 cm occurred (likely at transitions)

2. **Expected Impact of Gain Reductions:**
   - ➕ **Pros of Lower Gains:**
     - Smoother control action (less oscillation)
     - Reduced overshoot
     - Less aggressive motor commands
     - Better stability margins
   - ➖ **Cons of Lower Gains:**
     - Slower response to trajectory changes
     - Larger steady-state errors
     - Reduced disturbance rejection
     - May lag behind fast trajectory segments

3. **Y-axis Error Analysis:**
   - Y-axis shows 2.5× higher RMSE than X-axis
   - Circular trajectory has most motion in Y direction (vertical circle in YZ plane while moving in X)
   - High Y-error suggests difficulty tracking lateral circle motion
   - May benefit from increased Y-axis proportional gain

---

## Recommendations for Next Steps

### Option 1: Retest Baseline (Test #2) with RMSE Calculation
**Purpose:** Get quantitative metrics for fair comparison

**Action:**
```python
# Restore Test #2 gains in DSLPIDControl.py
P_COEFF_FOR = [0.6, 0.6, 1.5]
D_COEFF_FOR = [0.35, 0.35, 0.7]
P_COEFF_TOR = [70000, 70000, 60000]
D_COEFF_TOR = [7000, 7000, 5000]
```

Run trajectory_tracking.py and compare RMSE values directly.

---

### Option 2: Targeted Improvements to Test #10
**Focus:** Address high Y-axis error

**Test #11 Proposal - Increase Y-axis Gain:**
```python
P_COEFF_FOR = [0.5, 0.65, 1.1]     # ← Increase Y from 0.5 to 0.65
D_COEFF_FOR = [0.30, 0.35, 0.65]   # ← Increase Y from 0.30 to 0.35
P_COEFF_TOR = [45000, 45000, 50000]
D_COEFF_TOR = [7000, 7000, 5200]
```

**Rationale:** Selectively increase Y-axis gains to improve lateral tracking without affecting X/Z performance.

---

### Option 3: Balanced Approach
**Test #12 Proposal - Moderate Gain Increase Across Board:**
```python
P_COEFF_FOR = [0.55, 0.55, 1.3]     # +10% from Test #10, still below Test #2
D_COEFF_FOR = [0.325, 0.325, 0.675] # Halfway between Test #2 and #10
P_COEFF_TOR = [55000, 55000, 55000] # Moderate attitude gains
D_COEFF_TOR = [7500, 7500, 5500]    # Slight increase for damping
```

**Rationale:** Find middle ground between aggressive Test #2 and conservative Test #10.

---

## Experiment Plan (Per Assignment Requirements)

### Baseline Establishment
1. ✅ **Test #10 completed** - Current configuration with RMSE data
2. 🔲 **Retest Test #2** - Baseline configuration with RMSE data for comparison

### Experiment 1: Derivative Gain Reduction (Kd)
**Reduce D_COEFF_FOR and D_COEFF_TOR by 30-50%**

**Test #13a - 30% Reduction:**
```python
P_COEFF_FOR = [0.5, 0.5, 1.1]
D_COEFF_FOR = [0.21, 0.21, 0.455]  # -30% from Test #10
P_COEFF_TOR = [45000, 45000, 50000]
D_COEFF_TOR = [4900, 4900, 3640]    # -30% from Test #10
```

**Test #13b - 50% Reduction:**
```python
P_COEFF_FOR = [0.5, 0.5, 1.1]
D_COEFF_FOR = [0.15, 0.15, 0.325]  # -50% from Test #10
P_COEFF_TOR = [45000, 45000, 50000]
D_COEFF_TOR = [3500, 3500, 2600]    # -50% from Test #10
```

**Expected Result:** Increased oscillations, potentially worse RMSE.

---

### Experiment 2: Proportional Gain Reduction (Kp)
**Reduce P_COEFF_FOR and P_COEFF_TOR by 30-50%**

**Test #14a - 30% Reduction:**
```python
P_COEFF_FOR = [0.35, 0.35, 0.77]     # -30% from Test #10
D_COEFF_FOR = [0.30, 0.30, 0.65]
P_COEFF_TOR = [31500, 31500, 35000]  # -30% from Test #10
D_COEFF_TOR = [7000, 7000, 5200]
```

**Test #14b - 50% Reduction:**
```python
P_COEFF_FOR = [0.25, 0.25, 0.55]     # -50% from Test #10
D_COEFF_FOR = [0.30, 0.30, 0.65]
P_COEFF_TOR = [22500, 22500, 25000]  # -50% from Test #10
D_COEFF_TOR = [7000, 7000, 5200]
```

**Expected Result:** Larger steady-state errors, slower response, likely worse RMSE.

---

### Experiment 3: Trajectory Duration Variation
**Test tracking performance at different speeds**

**Test #15 - Short Duration (Fast):**
- Duration: 10 seconds (faster trajectory execution)
- Use Test #10 gains
- Measure RMSE

**Test #16 - Medium Duration (Baseline):**
- Duration: 15 seconds (current default)
- Use Test #10 gains
- Already completed

**Test #17 - Long Duration (Slow):**
- Duration: 20 seconds (slower, more gradual trajectory)
- Use Test #10 gains
- Measure RMSE

**Expected Result:** Slower trajectories should have better tracking (lower RMSE).

---

## Summary Table (To Be Completed)

| Test # | Config | RMSE X (m) | RMSE Y (m) | RMSE Z (m) | RMSE Total (m) | Notes |
|--------|--------|-----------|-----------|-----------|---------------|-------|
| #2 | Baseline | ? | ? | ? | ? | Qualitatively good, need RMSE |
| #10 | Current | 0.0478 | 0.1189 | 0.0268 | 0.1309 | Conservative gains |
| #13a | Kd -30% | ? | ? | ? | ? | Pending |
| #13b | Kd -50% | ? | ? | ? | ? | Pending |
| #14a | Kp -30% | ? | ? | ? | ? | Pending |
| #14b | Kp -50% | ? | ? | ? | ? | Pending |
| #15 | 10s duration | ? | ? | ? | ? | Pending |
| #16 | 15s duration | 0.0478 | 0.1189 | 0.0268 | 0.1309 | Same as #10 |
| #17 | 20s duration | ? | ? | ? | ? | Pending |

---

## Conclusions

### Current Status:
1. ✅ RMSE calculation successfully implemented and tested
2. ✅ Test #10 provides quantitative baseline: **RMSE = 0.131 m**
3. 🔲 Test #2 needs RMSE measurement for proper comparison
4. ⚠️ Y-axis tracking is the weakest (39.6% error relative to trajectory scale)
5. ✅ Z-axis tracking is strongest (8.9% error relative to trajectory scale)

### Next Actions:
1. **Rerun Test #2 with RMSE** to enable quantitative comparison
2. **Analyze results** to determine if gain reduction improved or degraded performance
3. **Run Experiments 1-3** as outlined above
4. **Generate comparison plots** showing tracking error over time
5. **Write final report** with all experimental results

---

**Report Generated:** 2025-11-27
**Analyst:** Claude Code
**Status:** Partial - Awaiting Test #2 RMSE data for complete comparison
