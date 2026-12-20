# 4DOF- ARM

![4DOF Demo](/src/arm_4dof_description/docs/4dof-Recording.gif)

Here are the step-by-step calculations for the 4dof-arm  (`link_1` to `link4`,`joint_1` to `joint_5` and the moving gripper jaws).

---

<!-- ## 1. System Parameters

The robot has **4 links** (`link_1` to `link_4`),**5 revolute joints** (`joint_1` to `joint_5`) and **2 prismatic jaw joints** (`gripper_left_finger_joint` and `gripper_right_finger_joint`).

| Link / Joint | Length or Offset [m] | Mass [kg] | Joint Type | Motion Axis | Limits |
|---|---|---|---|---|---|
| `base_link` | $L_0 = 0.200$ | $6.500$ | — | — | — |
| `joint_1` $\to$ `link_1` | $L_1 = 0.160$ | $3.800$ | `revolute` | $+Z$ | $[-3.14159,\; 3.14159]$ rad |
| `joint_2` $\to$ `link_2` | $L_2 = 0.400$ | $3.200$ | `revolute` | $+Y$ | $[-1.5708,\; 1.5708]$ rad |
| `joint_3` $\to$ `link_3` | $L_3 = 0.350$ | $2.100$ | `revolute` | $+Y$ | $[-2.0944,\; 2.0944]$ rad |
| `joint_4` $\to$ `link_4` | $L_4 = 0.120$ | $0.900$ | `revolute` | $+Y$ | $[-2.3562,\; 2.3562]$ rad |
| `joint_5` $\to$ `tool_link` | $L_p = 0.024$ (palm) | $0.300$ | `revolute` | $+Z$ | $[-3.14159,\; 3.14159]$ rad |
| `gripper_left_finger_joint` $\to$ `gripper_left_finger_link` | $y_0 = +0.021$, $L_f = 0.076$ | $0.075$ | `prismatic` | $+Y$ | $[-0.014,\; 0.013]$ m |
| `gripper_right_finger_joint` $\to$ `gripper_right_finger_link` | $y_0 = -0.021$, $L_f = 0.076$ | $0.075$ | `prismatic` (mimic) | $-Y$ | $[-0.014,\; 0.013]$ m |

---

## 2. Step-by-Step Mass and Inertia Calculations

Use the URDF macro formulas to calculate the mass properties of each link. All inertial frames sit at the geometric center of each link.

### Step 2.1: Cylindrical Links (`base_link`, `link_1` to `link_4`)

For a solid cylinder of mass $m$, radius $r$, and length $h$ along the $+Z$ axis:

$$I_{xx} = I_{yy} = \frac{1}{12} m \left(3r^2 + h^2\right), \qquad I_{zz} = \frac{1}{2} m r^2$$

Example for `link_2` ($m = 3.20\text{ kg}$, $r = 0.048\text{ m}$, $h = 0.400\text{ m}$):

1. Calculate the $X$ and $Y$ moments of inertia:
   $$I_{xx} = I_{yy} = \frac{1}{12} (3.20)\left(3(0.048)^2 + (0.400)^2\right) = 0.044510\text{ kg}\cdot\text{m}^2$$
2. Calculate the $Z$ moment of inertia:
   $$I_{zz} = \frac{1}{2}(3.20)(0.048)^2 = 0.003686\text{ kg}\cdot\text{m}^2$$

### Step 2.2: Box Links (`tool_link` and Finger Links)

For a solid box of mass $m$ and sides $(x, y, z)$:

$$I_{xx} = \frac{1}{12}m(y^2 + z^2), \qquad I_{yy} = \frac{1}{12}m(x^2 + z^2), \qquad I_{zz} = \frac{1}{12}m(x^2 + y^2)$$

1. Calculate the palm (`tool_link`: $m = 0.300\text{ kg}$, $x = 0.056\text{ m}$, $y = 0.080\text{ m}$, $z = 0.024\text{ m}$):
   $$I_{xx} = 0.000174\text{ kg}\cdot\text{m}^2, \qquad I_{yy} = 0.000093\text{ kg}\cdot\text{m}^2, \qquad I_{zz} = 0.000238\text{ kg}\cdot\text{m}^2$$
2. Calculate each finger (`gripper_left_finger_link` and `gripper_right_finger_link`: $m = 0.075\text{ kg}$, $x = 0.024\text{ m}$, $y = 0.012\text{ m}$, $z = 0.076\text{ m}$):
   $$I_{xx} = 0.000037\text{ kg}\cdot\text{m}^2, \qquad I_{yy} = 0.000040\text{ kg}\cdot\text{m}^2, \qquad I_{zz} = 0.000005\text{ kg}\cdot\text{m}^2$$
3. Add all link masses to get the total robot mass:
   $$M_{\text{total}} = 6.500 + 3.800 + 3.200 + 2.100 + 0.900 + 0.300 + 0.075 + 0.075 = 16.950\text{ kg}$$

---

## 3. Step-by-Step Gripper Jaw Calculations

Let $d_g$ be the value of `gripper_left_finger_joint` in meters. The joint `gripper_right_finger_joint` uses `<mimic>` with `multiplier="1.0"` and `offset="0.0"`. Both joints move by the same distance $d_g$, but in opposite directions.

- Finger thickness is $w_f = 0.012\text{ m}$ (half-thickness is $0.006\text{ m}$).
- Neutral center offset of each finger is $y_0 = 0.021\text{ m}$.
- Palm half-width is $W_p / 2 = 0.080 / 2 = 0.040\text{ m}$.

Calculate the finger positions and jaw gap for each limit:

1. **Neutral pose ($d_g = 0.000\text{ m}$):**
   - Center of left finger: $y_L = +(0.021 + 0.000) = +0.021\text{ m}$.
   - Center of right finger: $y_R = -(0.021 + 0.000) = -0.021\text{ m}$.
   - Inner gap between jaws:
     $$\text{Gap} = 2\left(0.021 - 0.006\right) = 0.030\text{ m}\; (30\text{ mm})$$

2. **Closed pose ($d_g = -0.014\text{ m}$):**
   - Center of left finger: $y_L = +(0.021 - 0.014) = +0.007\text{ m}$.
   - Center of right finger: $y_R = -(0.021 - 0.014) = -0.007\text{ m}$.
   - Inner gap between jaws:
     $$\text{Gap} = 2\left(0.007 - 0.006\right) = 0.002\text{ m}\; (2\text{ mm clearance, no collision})$$

3. **Full open pose ($d_g = +0.013\text{ m}$):**
   - Center of left finger: $y_L = +(0.021 + 0.013) = +0.034\text{ m}$.
   - Outer edge of each finger: $0.034 + 0.006 = 0.040\text{ m}$ (even with the palm edge).
   - Inner gap between jaws:
     $$\text{Gap} = 2\left(0.034 - 0.006\right) = 0.056\text{ m}\; (56\text{ mm})$$

---

## 4. Step-by-Step Forward Kinematics (With `joint_5`)

Each joint makes one $4 \times 4$ homogeneous matrix $T_{i-1,i}$. The static origin has `rpy="0 0 0"` for all joints, so each matrix holds one translation along $+Z$ and one rotation about the joint axis.

### Step 4.1: Build Individual Joint Matrices

1. **Base to `link_1` (`joint_1`, angle $q_1$ around $+Z$):**
   $$T_{0,1}(q_1) = \begin{bmatrix} R_z(q_1) & \mathbf{p}_1 \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_1 = \begin{bmatrix} 0 \\ 0 \\ 0.20 \end{bmatrix}$$
2. **Link 1 to `link_2` (`joint_2`, angle $q_2$ around $+Y$):**
   $$T_{1,2}(q_2) = \begin{bmatrix} R_y(q_2) & \mathbf{p}_2 \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_2 = \begin{bmatrix} 0 \\ 0 \\ 0.16 \end{bmatrix}$$
3. **Link 2 to `link_3` (`joint_3`, angle $q_3$ around $+Y$):**
   $$T_{2,3}(q_3) = \begin{bmatrix} R_y(q_3) & \mathbf{p}_3 \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_3 = \begin{bmatrix} 0 \\ 0 \\ 0.40 \end{bmatrix}$$
4. **Link 3 to `link_4` (`joint_4`, angle $q_4$ around $+Y$):**
   $$T_{3,4}(q_4) = \begin{bmatrix} R_y(q_4) & \mathbf{p}_4 \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_4 = \begin{bmatrix} 0 \\ 0 \\ 0.35 \end{bmatrix}$$
5. **Link 4 to `tool_link` (`joint_5`, angle $q_5$ around $+Z$):**
   $$T_{4,5}(q_5) = \begin{bmatrix} R_z(q_5) & \mathbf{p}_5 \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_5 = \begin{bmatrix} 0 \\ 0 \\ 0.12 \end{bmatrix}$$

### Step 4.2: Multiply the Chain to Get `tool_link` and Finger Poses

1. Multiply $T_{0,1}$ through $T_{4,5}$ to get the pose of `tool_link`:
   $$T_{0,\text{tool}} = T_{0,1}(q_1)\, T_{1,2}(q_2)\, T_{2,3}(q_3)\, T_{3,4}(q_4)\, T_{4,5}(q_5)$$
2. Calculate the orientation of `tool_link`. Note that `joint_2`, `joint_3`, and `joint_4` share the $+Y$ axis, so their angles add:
   $$R_{0,\text{tool}} = R_z(q_1)\, R_y(q_2 + q_3 + q_4)\, R_z(q_5)$$
3. Calculate the position of `tool_link`. Because `joint_5` turns around the local $+Z$ axis at the origin of `tool_link`, $q_5$ does not change the position of `tool_link`:
   $$r(q) = 0.40 \sin(q_2) + 0.35 \sin(q_2 + q_3) + 0.12 \sin(q_2 + q_3 + q_4)$$
   $$x_{\text{tool}} = r(q)\cos(q_1), \qquad y_{\text{tool}} = r(q)\sin(q_1), \qquad z_{\text{tool}} = 0.36 + 0.40\cos(q_2) + 0.35\cos(q_2+q_3) + 0.12\cos(q_2+q_3+q_4)$$
4. Find the finger positions and the tool center point (TCP at fingertip height $0.100\text{ m}$). Unlike `tool_link`, the fingers sit off the $+Z$ axis along $\pm Y$, so `joint_5` moves their 3D coordinates:
   $$T_{0,\text{left}} = T_{0,\text{tool}} \begin{bmatrix} I & \mathbf{p}_L \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_L = \begin{bmatrix} 0 \\ +(0.021 + d_g) \\ 0.024 \end{bmatrix}$$
   $$T_{0,\text{right}} = T_{0,\text{tool}} \begin{bmatrix} I & \mathbf{p}_R \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_R = \begin{bmatrix} 0 \\ -(0.021 + d_g) \\ 0.024 \end{bmatrix}$$
   $$T_{0,\text{TCP}} = T_{0,\text{tool}} \begin{bmatrix} I & \mathbf{p}_{\text{TCP}} \\ \mathbf{0}^\top & 1 \end{bmatrix}, \quad \mathbf{p}_{\text{TCP}} = \begin{bmatrix} 0 \\ 0 \\ 0.100 \end{bmatrix}$$

### Step 4.3: Compose Quaternions in `tf2`

Each joint makes one unit quaternion $(x, y, z, w)$ from its axis $\hat{\mathbf{u}}_i$ and angle $q_i$:

$$\mathbf{q}_{\text{joint}}(\hat{\mathbf{u}}_i, q_i) = \left(u_x \sin\tfrac{q_i}{2},\; u_y \sin\tfrac{q_i}{2},\; u_z \sin\tfrac{q_i}{2},\; \cos\tfrac{q_i}{2}\right)$$

Multiply the quaternions in order to get the orientation of `tool_link` in `base_link`:

$$\mathbf{q}_{0,\text{tool}} = \mathbf{q}_z(q_1) \otimes \mathbf{q}_y(q_2 + q_3 + q_4) \otimes \mathbf{q}_z(q_5)$$

---

## 5. Worked Numerical Example

Test the formulas with these joint values:
- $q_1 = \pi/4 = 0.7854\text{ rad}$ ($45^\circ$)
- $q_2 = \pi/6 = 0.5236\text{ rad}$ ($30^\circ$)
- $q_3 = \pi/3 = 1.0472\text{ rad}$ ($60^\circ$)
- $q_4 = -\pi/4 = -0.7854\text{ rad}$ ($-45^\circ$)
- $q_5 = \pi/2 = 1.5708\text{ rad}$ ($90^\circ$)
- $d_g = +0.013\text{ m}$ (gripper jaws full open)

### Step 5.1: Sum the Pitch Angles

1. $\theta_2 = q_2 = 30^\circ$
2. $\theta_{23} = q_2 + q_3 = 30^\circ + 60^\circ = 90^\circ$
3. $\theta_{234} = q_2 + q_3 + q_4 = 30^\circ + 60^\circ - 45^\circ = 45^\circ$

### Step 5.2: Find Radial Reach and Height

1. Add the link projections in the arm plane:
   $$r_2 = 0.40 \sin(30^\circ) = 0.2000\text{ m}$$
   $$r_3 = 0.2000 + 0.35 \sin(90^\circ) = 0.5500\text{ m}$$
   $$r_4 = 0.5500 + 0.12 \sin(45^\circ) = 0.6349\text{ m}$$
2. Add the vertical heights from the base:
   $$z_2 = (0.20 + 0.16) + 0.40 \cos(30^\circ) = 0.7064\text{ m}$$
   $$z_3 = 0.7064 + 0.35 \cos(90^\circ) = 0.7064\text{ m}$$
   $$z_{\text{tool}} = 0.7064 + 0.12 \cos(45^\circ) = 0.7913\text{ m}$$
3. Project $r_4$ onto the $X$ and $Y$ axes using $q_1 = 45^\circ$:
   $$x_{\text{tool}} = 0.6349 \cos(45^\circ) = 0.4489\text{ m}$$
   $$y_{\text{tool}} = 0.6349 \sin(45^\circ) = 0.4489\text{ m}$$

### Step 5.3: Find Quaternions and Finger Positions

1. Calculate the three rotation quaternions $(x, y, z, w)$:
   $$\mathbf{q}_z(45^\circ) = (0,\; 0,\; 0.3827,\; 0.9239)$$
   $$\mathbf{q}_y(45^\circ) = (0,\; 0.3827,\; 0,\; 0.9239)$$
   $$\mathbf{q}_z(90^\circ) = (0,\; 0,\; 0.7071,\; 0.7071)$$
2. Multiply $\mathbf{q}_z(45^\circ) \otimes \mathbf{q}_y(45^\circ)$ to get `link_4` orientation:
   $$\mathbf{q}_{0,4} = (-0.1464,\; 0.3536,\; 0.3536,\; 0.8536)$$
3. Multiply $\mathbf{q}_{0,4} \otimes \mathbf{q}_z(90^\circ)$ to include `joint_5` gripper roll:
   $$\mathbf{q}_{0,\text{tool}} = (0.1464,\; 0.3536,\; 0.8536,\; 0.3536)$$
4. Transform the finger offsets ($y_L = +0.034\text{ m}$, $y_R = -0.034\text{ m}$, $z = 0.024\text{ m}$) into `base_link`:
   - `gripper_left_finger_link`: $\mathbf{p} = [0.4439,\; 0.4439,\; 0.8323]\text{ m}$
   - `gripper_right_finger_link`: $\mathbf{p} = [0.4779,\; 0.4779,\; 0.7842]\text{ m}$
   - Fingertip TCP ($z_{\text{local}} = 0.100\text{ m}$): $\mathbf{p}_{\text{TCP}} = [0.4989,\; 0.4989,\; 0.8620]\text{ m}$

---

## 6. Quick Reference Table for `tf2_echo` Checks

Use these values to check the live `ros2 run tf2_ros tf2_echo base_link <target_link>` output in RViz2:

| Pose $(q_1, q_2, q_3, q_4, q_5, d_g)$ | Target Frame | Position $[x, y, z]$ [m] | Quaternion $[x, y, z, w]$ |
|---|---|---|---|
| $(0,\; 0,\; 0,\; 0,\; 0,\; 0.000)$ | `tool_link` | `[0.000, 0.000, 1.230]` | `[0.000, 0.000, 0.000, 1.000]` |
| $(0,\; 0,\; 0,\; 0,\; 0,\; 0.000)$ | `gripper_left_finger_link` | `[0.000, 0.021, 1.254]` | `[0.000, 0.000, 0.000, 1.000]` |
| $(0,\; \pi/2,\; 0,\; 0,\; \pi/2,\; -0.014)$ | `tool_link` | `[0.870, 0.000, 0.360]` | `[0.500, 0.500, 0.500, 0.500]` |
| $(0,\; \pi/2,\; 0,\; 0,\; \pi/2,\; -0.014)$ | `gripper_left_finger_link` | `[0.894, 0.000, 0.367]` | `[0.500, 0.500, 0.500, 0.500]` |
| $(\pi/4,\; \pi/6,\; \pi/3,\; -\pi/4,\; \pi/2,\; +0.013)$ | `tool_link` | `[0.449, 0.449, 0.791]` | `[0.146, 0.354, 0.854, 0.354]` |
| $(\pi/4,\; \pi/6,\; \pi/3,\; -\pi/4,\; \pi/2,\; +0.013)$ | `gripper_left_finger_link` | `[0.444, 0.444, 0.832]` | `[0.146, 0.354, 0.854, 0.354]` |

All numerical values above were verified against the Xacro definitions in [`arm_ws/src/arm_4dof_description/urdf`](file:///home/sunil/ros-arm/arm_ws/src/arm_4dof_description/urdf) using Python matrix multiplication (`< 1e-9 m` error). -->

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
![](/src/arm_4dof_description/docs/Screenshot%202026-12-20%20122257.png)
```bash
# Optional: export kinematic graph PDF (from liburdfdom-tools)
urdf_to_graphviz ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof.urdf ~/arm_ws/src/arm_4dof_description/urdf/arm_4dof_graph
```
![graph_pdf](/src/arm_4dof_description/urdf/arm_4dof_graph.pdf)

📄 [Read the full PDF document](/src/arm_4dof_description/urdf/arm_4dof_graph.pdf)


<iframe src="/src/arm_4dof_description/urdf/arm_4dof_graph.pdf" width="100%" height="600px"></iframe>


### Launch  ros2-package 
```bash
ros2 launch arm_4dof_description display_arm.launch.py
```
### Home Pose

<table>
<tr>
<td width="50%">

![Home Pose](/src/arm_4dof_description/docs/4dof-homePose.png)

</td>
<td width="50%">


![Home Pose](/src/arm_4dof_description/docs/4dof-homePose-tf.png)

</td>
</tr>
</table>




### Articulate Pose

<table>
<tr>
<td width="50%">


![Articulate Pose](/src/arm_4dof_description/docs/4dof-articulatePose.png)

</td>
<td width="50%">


![Articulate Pose](/src/arm_4dof_description/docs/4dof-articulatePose-tf.png)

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
![TF-Frame](/src/arm_4dof_description/docs/TF_frames.png)




## Graph 
```bash
ros2 rqt_graph 
```
### Node Graph
![Node_graph](/src/arm_4dof_description/docs/ros_graph2.png)
#### Topui Graph 

![Topic_graph](/src/arm_4dof_description/docs/ros_graph.png)