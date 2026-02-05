## Project Objective

The objective of this project is to develop a **hybrid upper-limb exoskeleton** that assists human arm movement during prolonged or repetitive tasks. The work is structured around three primary goals:

1. **Design and Control Development**
   Design and implement the mechanical structure and control architecture of a hybrid upper-limb exoskeleton.

2. **Human Assistance and Fatigue Reduction**
   Develop an exoskeleton system capable of reducing muscular fatigue, lowering the risk of work-related injuries, and improving performance during tasks that require sustained arm elevation.

3. **Testing and Performance Evaluation**
   Experimentally evaluate the system to assess its effectiveness in reducing physical workload and improving usability in representative task scenarios.

---

## System Concept

The proposed hybrid upper-limb exoskeleton consists of two complementary subsystems:

* **Active subsystem**: Provides dynamic assistance through actuators (motors) that generate joint torques during movement.
* **Passive subsystem**: Provides static or quasi-static support using mechanical elements such as springs to partially compensate for the gravitational load of the arm.

In this project, particular emphasis is placed on the **passive support subsystem**. A static analysis of the human arm is performed to estimate gravitational joint torques and to determine appropriate spring stiffness values. The active subsystem is then used to supplement the passive support during dynamic motions.

---

## Human Arm Modeling and Anthropometric Data

To support the design of the passive assistance mechanism, anthropometric data were obtained from:

> **Plagenhoef, S.**
> *Anatomical Data for Analyzing Human Motion*
> University of Massachusetts Amherst

These data provide information on the **mass distribution** and **center of gravity (CoG)** locations of human arm segments, which are essential for estimating static joint loads.

The following references were used:

1. **Segment Weight Distribution**
   Distribution of body segment weights expressed as a percentage of total body mass. This information is used to estimate the gravitational forces acting on each arm segment.

   <img width="424" height="348" alt="Segment weight distribution" src="https://github.com/user-attachments/assets/527bc07a-33a8-46ec-8c6a-001096a6a219" />

2. **Center of Gravity Locations**
   Location of each segment’s center of mass expressed as a percentage of the segment length measured from the proximal joint.

   <img width="634" height="427" alt="Center of gravity of body segments" src="https://github.com/user-attachments/assets/9797b4d8-bc41-4d79-9ab9-80a7bd1895ca" />

3. **Individual Body Segment Masses**
   Absolute masses of individual body segments, which are used directly in joint torque calculations.

The **upper arm, forearm, and hand** were selected as the primary segments of interest, as these correspond directly to the links supported by the exoskeleton.

---

## Summary of Arm Segment Parameters for Passive Support

Based on the anthropometric data and the mechanical structure of the arm, the parameters used in the passive support analysis are summarized in Table below.

| Segment   | Mass (kg) | Center of Gravity (% of segment length from proximal joint) |
| --------- | --------- | ----------------------------------------------------------- |
| Upper Arm | 3.25      | 43.6%                                                       |
| Forearm   | 1.87      | 43.0%                                                       |
| Hand      | 0.65      | 46.8%                                                       |

These parameters define the **mass distribution and center-of-mass locations** of the arm segments. They are used to compute **gravitational torques at each joint**, which in turn serve as the basis for selecting appropriate **spring stiffness values** for the passive support mechanism.

---

## DH Frame Placement and Forward Kinematics

To perform static force and joint torque analysis, the **forward kinematics** of the human arm were derived using the **Denavit–Hartenberg (DH) convention**.

The figure below illustrates the **DH frame placement** used for the upper-limb model:

<img width="316" height="736" alt="DH frame placement" src="https://github.com/user-attachments/assets/78f87220-7732-4f26-a8a1-7e3e36f00ae1" />

### Purpose of DH Frame Placement

The DH frame assignment serves to:

* Define a consistent coordinate system for each joint and link
* Enable computation of link positions and orientations via forward kinematics
* Express the **center of gravity of each arm segment** in joint coordinates
* Provide a systematic basis for **static joint torque calculations**

---

## DH Parameters for Static Joint Effort Analysis

Separate DH models were defined for the **upper arm** and **forearm** in order to compute the spatial location of each segment’s center of mass relative to the base frame.

### Upper Arm DH Model

The frame placement for the upper arm segment is shown below:

<img width="342" height="736" alt="Upper arm frame placement" src="https://github.com/user-attachments/assets/261328ca-fe45-469d-806f-ba716f4dc1ce" />

The corresponding DH parameters for the upper arm center-of-mass frame are given in Table below.

|     Frame | Rx (α) | Tx (a) | Rz (θ)   | Tz (d) |
| --------: | -----: | -----: | -------- | -----: |
|         1 |   −π/2 |      0 | θ₀ − π/2 |      0 |
|         2 |   −π/2 |      0 | θ₁       |      0 |
| Upper Arm |      0 |  −Lcm₁ | θ₂ − π/2 |      0 |

Here, **Lcm₁** denotes the distance from the shoulder joint to the center of mass of the upper arm.

---

### Forearm DH Model

The frame placement for the forearm segment is illustrated below:

<img width="316" height="736" alt="{1}" src="https://github.com/user-attachments/assets/a743d6fd-e94d-4037-8210-c0eb508b2300" />

The DH parameters for the forearm center-of-mass frame are defined as follows:

|   Frame | Rx (α) | Tx (a) | Rz (θ)   | Tz (d) |
| ------: | -----: | -----: | -------- | -----: |
|       1 |   −π/2 |      0 | θ₀ − π/2 |      0 |
|       2 |   −π/2 |      0 | θ₁       |      0 |
|       3 |      0 |    −L₁ | θ₂ − π/2 |      0 |
| Forearm |    π/2 |      0 | 0        |  −Lcm₂ |

Here, **Lcm₂** denotes the distance from the elbow joint to the center of mass of the forearm.

---

## Forward Kinematics Formulation

Using the DH parameters, the homogeneous transformation matrix from frame ({i-1}) to frame (i) is expressed as:

$$
T_{i-1}^{i} =
\begin{bmatrix}
\cos\theta & -\sin\theta & 0 & a \\
\sin\theta \cos\alpha & \cos\theta \cos\alpha & -\sin\alpha & -d \sin\alpha \\
\sin\theta \sin\alpha & \cos\theta \sin\alpha & \cos\alpha & d \cos\alpha \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

where:

* $(\theta)$ is the rotation about the z-axis
* (d) is the translation along the z-axis
* (a) is the translation along the x-axis
* $(\alpha)$ is the rotation about the x-axis

This formulation is used to compute the forward kinematics of each arm segment relative to the base frame.

---

## Transformation to Segment Center-of-Mass Frames

### Upper Arm Transformation

The transformation from the base frame to the **upper arm center-of-mass frame** is given by:

$T_{0}^{Upper Arm} = T_{0}^{1} · T_{1}^{2} · T_{2}^{Upper Arm}$

This transformation provides the position and orientation of the upper arm’s center of mass relative to the base frame and is used to compute the gravitational torque acting at the shoulder joint.

---

### Forearm Transformation

Similarly, the transformation from the base frame to the **forearm center-of-mass frame** is expressed as:

$T_{0}^{Forearm} = T_{0}^{1} · T_{1}^{2} · T_{2}^{3} · T_{3}^{Forearm}$

This transformation allows the forearm center of mass to be expressed in the base frame, enabling calculation of static gravitational loads at both the elbow and shoulder joints.

---

## Static Analysis Foundation

By computing the forward kinematics using the defined DH parameters, the **spatial positions of each arm segment’s center of mass** are obtained with respect to the base frame. These positions form the foundation for the **static force and joint torque analysis**, which is used to:

- Determine appropriate **passive spring stiffness values**
- Identify **worst-case joint loading conditions**
- Estimate **baseline joint torque requirements** prior to active assistance

This DH-based kinematic formulation provides a **systematic and physically consistent framework** for evaluating static joint torques in the hybrid upper-limb exoskeleton design.

---

## Joint Effort Calculation Using the Principle of Virtual Work

Once the transformation matrices are known, the **joint effort (torque) at each joint** can be derived using the **principle of virtual work**.

Under static equilibrium, the total virtual work is zero:

$$
\delta W = 0
$$

This implies that the virtual work expressed in **task space** is equal to that expressed in **joint (configuration) space**:

$$
\delta W_{\text{task}} = \delta W_{\text{joint}}
$$

---

### Relationship Between Task Space and Joint Space

The differential displacement of the end-effector in task space is related to joint displacements by the Jacobian:

$$
\delta x = J \\delta \theta
$$

The virtual work in task space is given by:

$$
\delta W_{\text{task}} = F^{T} \\delta x
$$

and the virtual work in joint space is:

$$
\delta W_{\text{joint}} = \tau^{T} \\delta \theta
$$

Substituting the Jacobian relationship into the task-space expression:

$$
F^{T} J \\delta \theta = \tau^{T} \\delta \theta
$$

Since this equality must hold for any arbitrary virtual joint displacement $\delta \theta$, the joint torque vector is obtained as:

$$
\tau = J^{T} F
$$

---

## Interpretation for Static Analysis

This formulation allows **external forces acting on the arm segments**, primarily gravitational forces applied at their centers of mass, to be mapped into **joint torques** through the transpose of the Jacobian.

Using this approach:

- Gravitational forces are computed from segment masses and center-of-mass locations
- These forces are expressed in task space
- Joint torques are obtained using $\tau = J^{T} F$

The resulting joint torque values define the **static joint effort** required at each joint. These values are used to determine the **passive spring support requirements** and to establish the **baseline torque demand** prior to introducing active motor assistance.

## Jacobian-Based Static Joint Torque Computation

To compute the static joint torques caused by gravitational loading, the **geometric Jacobian** is formulated for both the **upper arm** and **forearm**. The Jacobian maps joint velocities to end-effector linear and angular velocities in task space.

For a serial manipulator, the task-space velocity vector is defined as:

$$
\dot{x} =
\begin{bmatrix}
\dot{x} & \dot{y} & \dot{z} & \dot{\phi} & \dot{\theta} & \dot{\psi}
\end{bmatrix}^T
$$

where $(x, y, z)$ represent the Cartesian position and $(\phi, \theta, \psi)$ represent roll, pitch, and yaw, respectively.

The relationship between task-space velocity and joint velocity is given by:

$$
\dot{x} = J(q)\\dot{\theta}
$$

where $J(q)$ is the Jacobian matrix.

---

## Jacobian Structure (XYZ + RPY)

The Jacobian is expressed as:

$$
J =
\begin{bmatrix}
J_v \\
J_\omega
\end{bmatrix}
$$

where:

- $J_v$ maps joint velocities to **linear velocity**
- $J_\omega$ maps joint velocities to **angular velocity**

For a revolute joint $i$:

$$
J_{v_i} = z_{i-1} \times (p_{\text{cm}} - p_{i-1})
$$

$$
J_{\omega_i} = z_{i-1}
$$

where:
- $z_{i-1}$ is the joint axis expressed in the base frame
- $p_{\text{cm}}$ is the position of the segment’s center of mass
- $p_{i-1}$ is the position of joint $i$

---

## Jacobian for the Upper Arm Center of Mass

Let $J_{0}^{\text{upperarm}}$ denote the Jacobian mapping joint velocities to the **upper arm center-of-mass frame**:

$$
J_{0}^{\text{upperarm}} =
\begin{bmatrix}
J_{v}^{\text{upperarm}} \\
J_{\omega}^{\text{upperarm}}
\end{bmatrix}
\in \mathbb{R}^{6 \times n}
$$

---

## Jacobian for the Forearm Center of Mass

Similarly, let $J_{0}^{\text{forearm}}$ denote the Jacobian mapping joint velocities to the **forearm center-of-mass frame**:

$$
J_{0}^{\text{forearm}} =
\begin{bmatrix}
J_{v}^{\text{forearm}} \\
J_{\omega}^{\text{forearm}}
\end{bmatrix}
\in \mathbb{R}^{6 \times n}
$$

---

## External Force Vectors Due to Gravity

Under static conditions, only gravitational forces are considered. These forces act along the negative z-direction in the base frame.

### Forearm + Hand Load

The gravitational force acting at the **forearm center of mass** is defined as:

$$
F_{\text{tip}}^{\text{forearm}} =
\begin{bmatrix}
0 \\
0 \\
(m_{\text{forearm}} + m_{\text{hand}} + m_{\text{forearm structure}})g \\
0 \\
0 \\
0
\end{bmatrix}
$$

---

### Upper Arm Load

The gravitational force acting at the **upper arm center of mass** is defined as:

$$
F_{\text{tip}}^{\text{upperarm}} =
\begin{bmatrix}
0 \\
0 \\
(m_{\text{upperarm}} + m_{\text{upperarm structure}})g \\
0 \\
0 \\
0
\end{bmatrix}
$$

---

## Joint Torque Computation Using Jacobian Transpose

Using the principle of virtual work, the static joint torques are obtained via the Jacobian transpose:

### Forearm Contribution

$$
\tau_{\text{forearm}} =
\left(J_{0}^{\text{forearm}}\right)^T
F_{\text{tip}}^{\text{forearm}}
$$

---

### Upper Arm Contribution

$$
\tau_{\text{upperarm}} =
\left(J_{0}^{\text{upperarm}}\right)^T
F_{\text{tip}}^{\text{upperarm}}
$$

---
## Total Static Joint Torque

The total static torque acting at each joint is obtained by summing the individual torque contributions from the upper arm and forearm segments:

$$
\tau_{\text{total}} =
\tau_{\text{upperarm}} +
\tau_{\text{forearm}}
$$

This formulation accounts for all gravitational loads acting on the arm segments and the exoskeleton structure, mapped into joint space using the Jacobian transpose method derived from the principle of virtual work.

---

## Interpretation

The resulting torque vector $\tau_{\text{total}}$ represents the **worst-case static joint effort** required to maintain the arm in the analyzed posture under gravitational loading. These torque values serve as a critical design reference and are used to:

- Select appropriate **passive spring stiffness values** for gravity compensation  
- Estimate **minimum motor torque requirements** for the active assistance subsystem  
- Validate **joint safety margins** under static and quasi-static conditions  

This Jacobian-based formulation provides a **rigorous, systematic, and physically consistent framework** for static joint torque evaluation in the hybrid upper-limb exoskeleton design.

---

## Computed Static Joint Torque Results

By substituting the anthropometric parameters, segment masses, center-of-mass locations, and joint configuration into the derived static torque equations, the following **total static joint torques** were obtained:

$$
\begin{aligned}
\tau_1 &= 0 \text{Nm} \\
\tau_2 &= 19.75 \text{Nm} \\
\tau_3 &= 28.78 \text{Nm} \\
\tau_4 &= 5.97 \text{Nm}
\end{aligned}
$$

These values represent the **true static torque requirements** predicted by the analytical model. The zero torque at Joint 1 indicates that no gravitational moment is generated about this joint axis under the assumed configuration, while Joints 2 and 3 experience the highest torque demands due to their primary role in supporting the combined mass of the upper arm, forearm, hand, and exoskeleton structure.

The computed torque results form the basis for subsequent **passive support design**, **actuator sizing**, and **performance evaluation** of the hybrid upper-limb exoskeleton.

## Passive Gravity Compensation Using Spring Mechanism

After determining the static joint torques $\tau_1, \tau_2, \tau_3,$ and $\tau_4$, a **passive gravity compensation strategy** is implemented using mechanical springs. The objective of this subsystem is to partially or fully counteract gravitational joint torques through elastic elements, thereby reducing the continuous torque demand on the active actuators.

<img width="560" height="229" alt="image" src="https://github.com/user-attachments/assets/238ba98e-b58a-471a-a561-6fbffa4fb566" />

while extend elbow

<img width="460" height="226" alt="image" src="https://github.com/user-attachments/assets/ec25345c-0411-42d0-8b23-1a02af0fcb8e" />

while bend the elbow

<img width="366" height="300" alt="image" src="https://github.com/user-attachments/assets/2cf85b00-37d7-40ea-a1ee-50e69fd271cb" />

A **linkage-based spring mechanism** is designed, where the spring force generates a counteracting torque about the joint. The geometric relationship between the spring compression and joint rotation is derived using the free-body diagram of the linkage mechanism.

---

## Spring Compression Geometry

From the linkage geometry, the spring compression length $L_5$ is expressed as:

$$
L_5 =
\frac{L_3 \sin(\beta + \gamma + \theta_{\text{str}})}
{\sin(\theta_s + \gamma + \theta_{\text{str}})}
$$

where $\theta_{\text{str}}$ denotes the joint rotation angle of the arm structure.

The relationship between the spring angle $\theta_s$ and the arm joint angle is given by:

$$
\theta_s =
\tan^{-1}
\left(
\frac{
L_3 \cos(\alpha) - L_4 \sin(\theta_{\text{str}} + \gamma)
}{
L_4 \cos(\theta_{\text{str}} + \gamma) + L_3 \sin(\theta)
}
\right)
$$

These expressions define how the **spring compression varies as a function of joint rotation**, allowing the elastic torque contribution to be computed accurately.

---

## Spring Torque Balance Condition

To achieve static gravity compensation, the spring-generated torque is designed to balance the gravitational torque at each joint:

$$
\tau_{\text{spring}} = \tau_{\text{mass}}
$$

The spring stiffness coefficient $k$ is therefore computed from the equilibrium condition:

$$
k =
\frac{
m g \left( L_8 \cos(\theta_{\text{str}}) \right)
}{
L_4 \sin(\rho)\, L_5
}
$$

where:
- $m$ is the effective supported mass
- $g$ is the gravitational acceleration
- $L_4$, $L_5$, and $L_8$ are linkage dimensions
- $\rho$ is the spring attachment angle

---

## Computed Spring Stiffness Values

Using the derived torque values and the geometric parameters of the linkage mechanism, the required spring stiffness coefficients for each joint are obtained as:

$$
\begin{aligned}
K_1 &= 0 \\text{ N/m} \\
K_2 &= 7314 \\text{ N/m} \\
K_3 &= 0 \\text{ N/m} \\
K_4 &= 2211 \\text{ N/m}
\end{aligned}
$$

---

## Discussion

Joint 1 requires no passive compensation due to the absence of gravitational torque about its axis.  
Joint 3 is intentionally **not compensated using a spring**, as this joint is fully supported by an active motor to allow precise torque control and dynamic assistance.  
The highest spring stiffness is required at Joint 2, which bears the majority of the arm’s gravitational load, while Joint 4 requires moderate compensation due to its shorter moment arm.

This passive gravity-compensation mechanism significantly reduces the static torque demand on the actuators and improves the **energy efficiency, comfort, and safety** of the hybrid upper-limb exoskeleton during sustained or static postures.

