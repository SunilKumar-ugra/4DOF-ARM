# 4DOF- ARM

![4DOF Demo](/src/arm_4dof_description/docs/4dof-Recording.gif)


# 4-DOF Robotic Arm Mathematical Documentation

<!-- Complete, unified mathematical documentation for the 4-DOF robotic arm—covering system parameters, mass/inertia, gripper jaw kinematics, forward kinematics (FK), and quaternion-based inverse kinematics (IK).
---
 -->



## 1. System Parameters (4-DOF Configuration)

The robot has **4 links** (`link_1` to `link_4`), **4 revolute joints** (`joint_1` to `joint_4`), **1 fixed tool mount** (`tool_fixed_joint`), and **2 prismatic jaw joints** (`gripper_left_finger_joint` and `gripper_right_finger_joint`).

| Link / Joint | Length or Offset [m] | Mass [kg] | Joint Type | Motion Axis | Limits |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `base_link` | $L_0 = 0.200$ | $6.500$ | — | — | — |
| `joint_1` $\rightarrow$ `link_1` | $L_1 = 0.160$ | $3.800$ | revolute | $+Z$ | $[-3.14159,\; 3.14159]\text{ rad}$ |
| `joint_2` $\rightarrow$ `link_2` | $L_2 = 0.400$ | $3.200$ | revolute | $+Y$ | $[-1.5708,\; 1.5708]\text{ rad}$ |
| `joint_3` $\rightarrow$ `link_3` | $L_3 = 0.350$ | $2.100$ | revolute | $+Y$ | $[-2.0944,\; 2.0944]\text{ rad}$ |
| `joint_4` $\rightarrow$ `link_4` | $L_4 = 0.120$ | $0.900$ | revolute | $+Y$ | $[-2.3562,\; 2.3562]\text{ rad}$ |
| `tool_fixed_joint` $\rightarrow$ `tool_link` | $L_p = 0.024\text{ (palm)}$ | $0.300$ | fixed | — | — |
| `gripper_left_finger_joint` $\rightarrow$ `gripper_left_finger_link` | $y_0 = +0.021,\; L_f = 0.076$ | $0.075$ | prismatic | $+Y$ | $[-0.014,\; 0.013]\text{ m}$ |
| `gripper_right_finger_joint` $\rightarrow$ `gripper_right_finger_link` | $y_0 = -0.021,\; L_f = 0.076$ | $0.075$ | prismatic (mimic) | $-Y$ | $[-0.014,\; 0.013]\text{ m}$ |

---

## 2. Mass and Inertia Calculations

All inertial frames sit at the geometric center of each link.

* **Cylindrical Links** (`base_link`, `link_1` to `link_4`):
  $$I_{xx} = I_{yy} = \frac{1}{12}m(3r^{2} + h^{2}), \quad I_{zz} = \frac{1}{2}mr^{2}$$
  * **Example (`link_2`)**: $m = 3.20\text{ kg}$, $r = 0.048\text{ m}$, $h = 0.400\text{ m}$
    $$I_{xx} = I_{yy} = 0.044510\text{ kg}\cdot\text{m}^2, \quad I_{zz} = 0.003686\text{ kg}\cdot\text{m}^2$$

* **Box Links** (`tool_link` and Fingers):
  $$I_{xx} = \frac{1}{12}m(y^{2} + z^{2}), \quad I_{yy} = \frac{1}{12}m(x^{2} + z^{2}), \quad I_{zz} = \frac{1}{12}m(x^{2} + y^{2})$$
  * **Palm (`tool_link`)**: $m = 0.300\text{ kg}$, $0.056 \times 0.080 \times 0.024\text{ m}$
    $$I_{xx} = 0.000174\text{ kg}\cdot\text{m}^2, \quad I_{yy} = 0.000093\text{ kg}\cdot\text{m}^2, \quad I_{zz} = 0.000238\text{ kg}\cdot\text{m}^2$$
  * **Each Finger**: $m = 0.075\text{ kg}$, $0.024 \times 0.012 \times 0.076\text{ m}$
    $$I_{xx} = 0.000037\text{ kg}\cdot\text{m}^2, \quad I_{yy} = 0.000040\text{ kg}\cdot\text{m}^2, \quad I_{zz} = 0.000005\text{ kg}\cdot\text{m}^2$$

* **Total Robot Mass**:
  $$M_{\text{total}} = 6.500 + 3.800 + 3.200 + 2.100 + 0.900 + 0.300 + 0.075 + 0.075 = 16.950\text{ kg}$$

---

## 3. Gripper Jaw Calculations

Let $d_{g}$ be `gripper_left_finger_joint` in meters (`gripper_right_finger_joint` mimics with `multiplier="1.0"` along $-Y$). Finger half-thickness is $0.006\text{ m}$, neutral offset is $y_0 = 0.021\text{ m}$, and palm half-width is $0.040\text{ m}$:

* **Neutral Pose ($d_g = 0.000\text{ m}$)**:
  $$y_L = +0.021\text{ m}, \quad y_R = -0.021\text{ m}, \quad \text{Gap} = 2(0.021 - 0.006) = 0.030\text{ m}\;(30\text{ mm})$$
* **Closed Pose ($d_g = -0.014\text{ m}$)**:
  $$y_L = +0.007\text{ m}, \quad y_R = -0.007\text{ m}, \quad \text{Gap} = 2(0.007 - 0.006) = 0.002\text{ m}\;(2\text{ mm clearance})$$
* **Full Open Pose ($d_g = +0.013\text{ m}$)**:
  $$y_L = +0.034\text{ m}, \quad y_R = -0.034\text{ m}, \quad \text{Gap} = 2(0.034 - 0.006) = 0.056\text{ m}\;(56\text{ mm})$$

---

## 4. Standard Denavit-Hartenberg (DH) Parameters

Aligning $Z_{i}$ along each joint axis and $X_{i}$ along each link gives the Standard DH table:

| Link $i$ | $a_{i}$ [m] | $\alpha_{i}$ [rad] | $d_{i}$ [m] | $\theta_{i}$ [rad] |
| :--- | :--- | :--- | :--- | :--- |
| **1 (`joint_1`)** | $0$ | $-\pi/2$ | $d_1 = 0.360$ | $q_{1}$ |
| **2 (`joint_2`)** | $L_2 = 0.400$ | $0$ | $0$ | $q_2 - \pi/2$ |
| **3 (`joint_3`)** | $L_3 = 0.350$ | $0$ | $0$ | $q_{3}$ |
| **4 (`joint_4` $\rightarrow$ `tool_link`)** | $L_4 = 0.120$ (or $0.220$ TCP) | $0$ | $0$ | $q_{4}$ |

---

## 5. Forward Kinematics (FK) Equations

### Step 5.1: Chain Transformation
$$T_{0,\text{tool}} = T_{0,1}(q_{1})\,T_{1,2}(q_{2})\,T_{2,3}(q_{3})\,T_{3,4}(q_{4})\,T_{4,\text{tool}}$$

### Step 5.2: Position & Orientation of `tool_link`
Define cumulative pitch angle $\phi = q_2 + q_3 + q_4$ and planar reach $r(q)$:

$$r(q) = 0.40\sin(q_{2}) + 0.35\sin(q_{2}+q_{3}) + 0.12\sin(q_{2}+q_{3}+q_{4})$$

$$x_{\text{tool}} = r(q)\cos(q_{1}), \quad y_{\text{tool}} = r(q)\sin(q_{1}), \quad z_{\text{tool}} = 0.36 + 0.40\cos(q_{2}) + 0.35\cos(q_{2}+q_{3}) + 0.12\cos(q_{2}+q_{3}+q_{4})$$

Orientation rotation matrix and `tf2` quaternion:

$$R_{0,\text{tool}} = R_{z}(q_{1})\,R_{y}(q_{2}+q_{3}+q_{4}), \quad \mathbf{q}_{0,\text{tool}} = \mathbf{q}_{z}(q_{1}) \otimes \mathbf{q}_{y}(q_{2}+q_{3}+q_{4})$$

### Step 5.3: Finger & TCP Transforms
$$T_{0,\text{left}} = T_{0,\text{tool}}\begin{bmatrix} I & \mathbf{p}_{L} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}, \quad \mathbf{p}_{L} = \begin{bmatrix} 0 \\ +(0.021+d_{g}) \\ 0.024 \end{bmatrix}$$

$$T_{0,\text{right}} = T_{0,\text{tool}}\begin{bmatrix} I & \mathbf{p}_{R} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}, \quad \mathbf{p}_{R} = \begin{bmatrix} 0 \\ -(0.021+d_{g}) \\ 0.024 \end{bmatrix}$$

$$T_{0,\text{TCP}} = T_{0,\text{tool}}\begin{bmatrix} I & \mathbf{p}_{\text{TCP}} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}, \quad \mathbf{p}_{\text{TCP}} = \begin{bmatrix} 0 \\ 0 \\ 0.100 \end{bmatrix}$$

---

## 6. Inverse Kinematics (IK) Equations (From Position + Quaternion)

Given a target position $\mathbf{p} = (x, y, z)$ and orientation quaternion $\mathbf{q} = (q_x, q_y, q_z, q_w)$, where $L_{\text{eff}} = 0.120\text{ m}$ for `tool_link` (or $0.220\text{ m}$ for TCP):

### 1. Extract Tool Approach Vector ($\mathbf{a}$, local $+Z$ axis)
$$\mathbf{a} = \begin{bmatrix} a_{x} \\ a_{y} \\ a_{z} \end{bmatrix} = \begin{bmatrix} 2(q_{x}q_{z} + q_{w}q_{y}) \\ 2(q_{y}q_{z} - q_{w}q_{x}) \\ 1 - 2(q_{x}^{2} + q_{y}^{2}) \end{bmatrix}$$

### 2. Solve Waist Yaw ($q_{1}$)
$$q_{1} = \text{atan2}(y, x)$$
*(4-DOF Planar Validity Check: $\vert a_x \sin(q_1) - a_y \cos(q_1) \vert \approx 0$)*

### 3. Compute Wrist Center (`joint_4` origin) in Planar Coordinates
$$\mathbf{p}_{w} = \mathbf{p} - L_{\text{eff}}\mathbf{a} = \begin{bmatrix} x - L_{\text{eff}}a_{x} \\ y - L_{\text{eff}}a_{y} \\ z - L_{\text{eff}}a_{z} \end{bmatrix}$$

$$r_{w} = \sqrt{x_{w}^{2} + y_{w}^{2}}, \quad s_{w} = z_{w} - 0.360$$

### 4. Solve Elbow Pitch ($q_{3}$)
$$\cos(q_{3}) = \frac{r_{w}^{2} + s_{w}^{2} - L_{2}^{2} - L_{3}^{2}}{2L_{2}L_{3}} = \frac{r_{w}^{2} + s_{w}^{2} - 0.40^{2} - 0.35^{2}}{0.280}$$

$$q_{3} = \pm\text{atan2}\left(\sqrt{1 - \cos^{2}(q_{3})},\; \cos(q_{3})\right) \quad (+\text{ Elbow-Up},\; -\text{ Elbow-Down})$$

### 5. Solve Shoulder Pitch ($q_{2}$)
$$q_{2} = \text{atan2}(r_{w}, s_{w}) - \text{atan2}\left(0.35\sin(q_{3}),\; 0.40 + 0.35\cos(q_{3})\right)$$

### 6. Solve Wrist Pitch ($q_{4}$)
$$\phi = \text{atan2}\left(\pm\sqrt{a_{x}^{2} + a_{y}^{2}},\; a_{z}\right) \quad (\text{sign matches } a_{x}\cos q_{1} + a_{y}\sin q_{1})$$

$$q_{4} = \phi - (q_{2} + q_{3})$$

---

## 7. Worked Numerical Verification & `tf2_echo` Reference

For $q_1 = 45^\circ$, $q_2 = 30^\circ$, $q_3 = 60^\circ$, $q_4 = -45^\circ$, $d_g = +0.013\text{ m}$:

* **FK Output**:
  $$\mathbf{p}_{\text{tool}} = [0.4489,\; 0.4489,\; 0.7913]\text{ m}, \quad \mathbf{q}_{0,\text{tool}} = [-0.1464,\; 0.3536,\; 0.3536,\; 0.8536], \quad \mathbf{p}_{\text{TCP}} = [0.4989,\; 0.4989,\; 0.8620]\text{ m}$$
* **IK Recovery**:
  Plugging $\mathbf{p}_{\text{tool}}$ and $\mathbf{q}_{0,\text{tool}}$ back into Section 6 yields:
  $$\mathbf{a} = [0.5000,\; 0.5000,\; 0.7071]^\top, \quad \phi = 45^\circ, \quad \mathbf{p}_w = [0.3889,\; 0.3889,\; 0.7064]\text{ m} \quad (r_w = 0.5500\text{ m},\; s_w = 0.3464\text{ m})$$
  recovering $(45^\circ, 30^\circ, 60^\circ, -45^\circ)$ exactly.

| Pose $(q_1, q_2, q_3, q_4, d_g)$ | Target Frame | Position $[x, y, z]$ [m] | Quaternion $[x, y, z, w]$ |
| :--- | :--- | :--- | :--- |
| $(0,\; 0,\; 0,\; 0,\; 0.000)$ | `tool_link` | `[0.000, 0.000, 1.230]` | `[0.000, 0.000, 0.000, 1.000]` |
| $(0,\; 0,\; 0,\; 0,\; 0.000)$ | `gripper_left_finger_link` | `[0.000, 0.021, 1.254]` | `[0.000, 0.000, 0.000, 1.000]` |
| $(0,\; \pi/2,\; 0,\; 0,\; -0.014)$ | `tool_link` | `[0.870, 0.000, 0.360]` | `[0.000, 0.707, 0.000, 0.707]` |
| $(0,\; \pi/2,\; 0,\; 0,\; -0.014)$ | `gripper_left_finger_link` | `[0.894, 0.007, 0.360]` | `[0.000, 0.707, 0.000, 0.707]` |
| $(\pi/4,\; \pi/6,\; \pi/3,\; -\pi/4,\; +0.013)$ | `tool_link` | `[0.449, 0.449, 0.791]` | `[-0.146, 0.354, 0.354, 0.854]` |
| $(\pi/4,\; \pi/6,\; \pi/3,\; -\pi/4,\; +0.013)$ | `gripper_left_finger_link` | `[0.437, 0.485, 0.808]` | `[-0.146, 0.354, 0.354, 0.854]` |



# How to run 
## 1. Source ROS 2 (use 'jazzy' instead of 'humble' if running ROS 2 Jazzy)
```bash
source /opt/ros/humble/setup.bash
```
## 2. Place arm_4dof_description inside a colcon workspace src/ folder
create directory
```bash
mkdir -p ~/arm_ws/src
```
```bash
git clone
```
```
cp -r /home/sunil/ros-arm/ROS2_URDF_4DOF_Arm_StudentName/arm_4dof_description ~/arm_ws/src/
```
## 3. Install dependencies (optional safety check) and build
1. change directory
```
cd ~/arm_ws
```
2. install dependencies
```
rosdep install --from-paths src --ignore-src -r -y
```
3. build
```
colcon build --packages-select arm_4dof_description --symlink-install
```
## 4. Source the overlay workspace
```
source ~/arm_ws/install/setup.bash
```

### Convert xacro->urdf
```bash
ros2 run xacro xacro \
  ~/arm_ws/install/arm_4dof_description/share/arm_4dof_description/urdf/arm_4dof.urdf.xacro \
  >  ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof.urdf
```
or 
```bash
ros2 run xacro xacro ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof.urdf.xacro \
> ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof.urdf
```

### Check urdf
```bash
check_urdf  ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof.urdf
```
![](/arm_4dof_description/docs/Screenshot%202026-12-20%20122257.png)
```bash
# Optional: export kinematic graph PDF (from liburdfdom-tools)
urdf_to_graphviz ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof.urdf ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof_graph
```
![graph_pdf](/arm_4dof_description/urdf/arm_4dof_graph.pdf)

📄 [Read the full PDF document](/arm_4dof_description/urdf/arm_4dof_graph.pdf)


<embed src="/arm_4dof_description/urdf/arm_4dof_graph.pdf" width="100%" height="600px"></embed>


### Launch  ros2-package 
```bash
ros2 launch arm_4dof_description display_arm.launch.py
```
### Home Pose

<table>
<tr>
<td width="50%">

![Home Pose](/arm_4dof_description/docs/4dof-homePose.png)

</td>
<td width="50%">


![Home Pose](/arm_4dof_description/docs/4dof-homePose-tf.png)

</td>
</tr>
</table>




### Articulate Pose

<table>
<tr>
<td width="50%">


![Articulate Pose](/arm_4dof_description/docs/4dof-articulatePose.png)

</td>
<td width="50%">


![Articulate Pose](/arm_4dof_description/docs/4dof-articulatePose-tf.png)

</td>
</tr>
</table>



## Run in New Terminal 
#### Verify active nodes and published joint states
```bash
ros2 node list
```
```bash
ros2 topic echo /joint_states --once
```

#### Inspect live base_link -> tool_link transform
```
ros2 run tf2_ros tf2_echo base_link tool_link
```

#### Inspect static transforms (tool_joint: link_4 -> tool_link)

```bash
ros2 topic echo /tf_static --once
```

####  Capture and export the TF tree PDF (writes frames_<timestamp>.pdf)
```
ros2 run tf2_tools view_frames
```
### TF Frames
![TF-Frame](/arm_4dof_description/docs/TF_frames.png)




## Graph 
```bash
ros2 rqt_graph 
```
### Node Graph
![Node_graph](/arm_4dof_description/docs/ros_graph2.png)
#### Topui Graph 

![Topic_graph](/arm_4dof_description/docs/ros_graph.png)
