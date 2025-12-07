# 🏁 F1TENTH Raceline Integration Guide

## Supported CSV Formats

### ✅ Standard Format (Recommended)
```csv
x, y, yaw
0.0, 0.0, 0.0
1.0, 0.5, 0.1
2.0, 1.0, 0.2
...
```

### ✅ Minimal Format
```csv
x, y
0.0, 0.0
1.0, 0.5
...
```
(yaw will default to 0.0)

### ✅ Extended Format
```csv
x, y, yaw, velocity, curvature
0.0, 0.0, 0.0, 2.0, 0.1
1.0, 0.5, 0.1, 3.5, 0.2
...
```
(extra columns ignored)

---

## Integration with Raceline Tools

### 1. Global Racetrajectory Optimization
```bash
# Clone the tool
git clone https://github.com/TUMFTM/global_racetrajectory_optimization

# Run optimization (outputs: traj_ltpl_cl.csv)
python main_globaltraj.py

# Extract x, y, heading columns
awk -F';' '{print $3","$4","$5}' traj_ltpl_cl.csv > my_raceline.csv

# Use with F1TENTH stack
ros2 launch f1tenth_navigation f1tenth_navigation.launch.py \
  raceline_path:=/path/to/my_raceline.csv
```

### 2. Minimum Curvature Trajectory

Python example:
```python
import numpy as np
import csv

# Your trajectory optimization code here
x_coords = [...]  # Optimized x coordinates
y_coords = [...]  # Optimized y coordinates
headings = [...]  # Tangent angles

# Save in F1TENTH format
with open('optimized_raceline.csv', 'w') as f:
    writer = csv.writer(f)
    for x, y, h in zip(x_coords, y_coords, headings):
        writer.writerow([x, y, h])
```

### 3. From MATLAB
```matlab
% Your trajectory data
x = trajectory(:,1);
y = trajectory(:,2);
heading = trajectory(:,3);

% Save as CSV
data = [x, y, heading];
csvwrite('matlab_raceline.csv', data);
```

---

## Quick Test

### 1. Verify CSV Format
```bash
head -n 5 your_raceline.csv
# Should show: x, y, yaw values
```

### 2. Launch and Check
```bash
# Terminal 1: Simulator
ros2 launch f1tenth_gym_ros gym_bridge_launch.py

# Terminal 2: Navigation with your raceline
ros2 launch f1tenth_navigation f1tenth_navigation.launch.py \
  raceline_file:=your_raceline.csv

# Check logs for:
# "✅ Successfully loaded N raceline waypoints"
```

### 3. Visualize in RViz
```bash
ros2 topic echo /plan
# You should see your raceline as Path message
```

---

## Common Track Examples

### Levine Hall (F1TENTH Competition)
```bash
ros2 launch f1tenth_navigation f1tenth_navigation.launch.py \
  raceline_file:=levine_hall.csv
```

### Circular Track
```python
# Generate circular track
import numpy as np
import csv

radius = 5.0
num_points = 100
theta = np.linspace(0, 2*np.pi, num_points)

x = radius * np.cos(theta)
y = radius * np.sin(theta)
yaw = theta + np.pi/2

with open('circular.csv', 'w') as f:
    writer = csv.writer(f)
    for i in range(num_points):
        writer.writerow([x[i], y[i], yaw[i]])
```

---

## Troubleshooting

### "Failed to open raceline CSV"
```bash
# Check file exists
ls ~/f1tenth_ws/install/f1tenth_navigation/share/f1tenth_navigation/config/racelines/

# Use absolute path
ros2 launch f1tenth_navigation f1tenth_navigation.launch.py \
  raceline_path:=/absolute/path/to/file.csv
```

### "No valid poses in raceline CSV"
```bash
# Check CSV format
cat your_raceline.csv | head

# Remove header if present
tail -n +2 your_raceline.csv > clean.csv
```

### Raceline not following expected path
```bash
# Verify loaded correctly
ros2 param get /planner_server Raceline.raceline_csv

# Check coordinate frame matches map
# Raceline should be in map frame coordinates
```

---

## Performance Tuning

After loading your raceline, tune MPPI to follow it aggressively:

Edit `nav2_params.yaml`:
```yaml
PathFollowCritic:
  cost_weight: 8.0    # Higher = tighter following
PathAlignCritic:
  cost_weight: 6.0    # Higher = better alignment
```

---

## Advanced: Dynamic Raceline Switching
```bash
# Update raceline during runtime
ros2 param set /planner_server Raceline.raceline_csv /new/path.csv
ros2 service call /planner_server/reconfigure_planner std_srvs/srv/Empty
```
```

---

이제 전체 파일 리스트를 정리해서 마무리하겠습니다:

## 📋 완전한 파일 리스트
```
f1tenth_stack/
├── perception/
│   ├── CMakeLists.txt                          ✅ (1)
│   ├── package.xml                             ✅ (2)
│   ├── src/
│   │   ├── obstacle_detector.cpp               ✅ (3)
│   │   └── tracking_node.cpp                   ✅ (4)
│   └── launch/
│       └── perception.launch.py                ✅ (5)
│
├── f1tenth_navigation/
│   ├── CMakeLists.txt                          ✅ (6)
│   ├── package.xml                             ✅ (7)
│   ├── global_planner_plugin.xml               ✅ (8)
│   ├── include/f1tenth_navigation/
│   │   └── raceline_planner.hpp                ✅ (9)
│   ├── src/
│   │   ├── raceline_planner.cpp                ✅ (10) 🔗 RACELINE
│   │   └── twist_to_drive.py                   ✅ (11)
│   ├── config/
│   │   ├── nav2_params.yaml                    ✅ (12) 🔑
│   │   └── racelines/
│   │       └── example_track.csv               ✅ (13) 📊
│   └── launch/
│       └── f1tenth_navigation.launch.py        ✅ (14) 🚀
│
└── docs/
    └── RACELINE_INTEGRATION_GUIDE.md           ✅ (15) 📖