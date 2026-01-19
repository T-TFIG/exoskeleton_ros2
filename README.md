## Project Objective

The main goal of this project is to develop a **hybrid upper-limb exoskeleton** that assists human arm movement during prolonged or repetitive tasks. The project is organized into three main objectives:

1. **Design and Control Development**  
   Study, design, and implement the mechanical structure and control system of the hybrid upper-limb exoskeleton.

2. **Exoskeleton Development for Human Assistance**  
   Build a hybrid upper-limb exoskeleton to reduce human fatigue, lower the risk of work-related injuries, and enhance performance during tasks that require the arms to be lifted for extended periods.

3. **Testing and Performance Validation**  
   Evaluate the exoskeleton's performance by measuring its effectiveness in reducing physical workload and improving usability in real workplace scenarios.

---

## System Concept

The hybrid upper-limb exoskeleton comprises two primary components:

- **Active system**: Provides assistance using actuators (motors) to generate supportive torques.  
- **Passive system**: Provides assistance using mechanical elements, such as springs, to partially support the arm's weight.

For the passive component, this project analyzed the **static forces on the human arm** to determine appropriate spring coefficients for supporting the upper limb. The active system complements this by providing dynamic torque assistance during movement.

---

## Human Arm Modeling and Anthropometric Data

To inform the passive support design, anthropometric data were obtained from:

> **Plagenhoef, S.**  
> *Anatomical Data for Analyzing Human Motion*  
> University of Massachusetts Amherst

The following tables summarize the human arm's properties relevant to passive support design:

1. **Segment Weight Distribution**  
   Shows the **weight of each body segment as a percentage of total body weight**, which is essential for calculating the load on the exoskeleton's passive springs.

   <img width="424" height="348" alt="Segment weight distribution" src="https://github.com/user-attachments/assets/527bc07a-33a8-46ec-8c6a-001096a6a219" />

2. **Center of Gravity Locations**  
   Provides the **center of mass for each segment**, which is critical for computing gravitational moments and determining spring placement and stiffness.

   <img width="634" height="427" alt="Center of gravity of body segments" src="https://github.com/user-attachments/assets/9797b4d8-bc41-4d79-9ab9-80a7bd1895ca" />

3. **Individual Body Part Weights**  
   Shows the **weight of each segment in absolute terms**, giving direct reference for the passive load each spring must support.

   <img width="694" height="361" alt="Body segment weights" src="https://github.com/user-attachments/assets/4182c6f0-ce9c-4b6b-a7d6-0eea273e8404" />

The highlighted segments—**upper arm, forearm, and hand**—were the primary focus for passive support, as these correspond to the links supported by the exoskeleton's springs. This analysis allowed the selection of **appropriate spring coefficients** to reduce arm fatigue while complementing the active assistance system.

## Summary of Arm Segment Data for Passive Support

Based on the anthropometric data and the mechanical structure of the arm, the key parameters for designing the passive support system are summarized below:

| Segment      | Mass (kg) | Center of Gravity (% of segment length from pivot) |
|-------------|-----------|--------------------------------------------------|
| Upper Arm   | 3.25      | 43.6%                                            |
| Forearm     | 1.87      | 43%                                              |
| Hand        | 0.65      | 46.8%                                            |

These values provide the **mass distribution and center of gravity locations** of the human arm segments, which are essential for calculating the gravitational torque on each joint. This information is used to **select the appropriate spring coefficients** for the passive support system, ensuring effective assistance while reducing fatigue.

## DH Parameter Frame Placement and Forward Kinematics

To perform the static analysis of the human arm for the exoskeleton design, the **forward kinematics** of the arm must be determined. This requires defining **Denavit-Hartenberg (DH) frames** for each joint.

The figure below shows the **DH frame placement** for the exoskeleton's upper-limb mechanism:

<img width="316" height="736" alt="DH frame placement" src="https://github.com/user-attachments/assets/78f87220-7732-4f26-a8a1-7e3e36f00ae1" />

**Purpose of DH Frame Placement:**

- Establish a consistent reference for each joint and link of the exoskeleton.
- Facilitate the calculation of the **forward kinematics**, i.e., the position and orientation of each arm segment.
- Provide the basis for computing **joint torques and gravitational loads** during static arm positions.

By defining the DH parameters and calculating forward kinematics, the **position of the center of gravity of each arm segment** relative to the joints can be determined. This information is critical for the **static force analysis** used to select spring coefficients for passive support and to plan torque requirements for active assistance.

## DH Parameters for Hand Modeling and Static Joint Effort Analysis

To evaluate the **maximum joint effort under static conditions**, the forward kinematics of the arm–hand system were derived using **Denavit–Hartenberg (DH) parameters**. This kinematic model allows the position of the hand and the centers of gravity of each segment to be expressed relative to the joint frames.

The following table summarizes the **DH parameters for the forearm model**, based on the frame placement shown in the previous section:

| Frame | Rx (α) | Tx (a) | Rz (θ)              | Tz (d) |
|------:|-------:|-------:|---------------------|-------:|
| 1     | −π/2   | 0      | θ₀ − π/2            | 0      |
| 2     | −π/2   | 0      | θ₁                  | 0      |
| 3     | 0      | −L₁    | θ₂ − π/2            | 0      |
| forearm   | π/2    | 0      | 0                   | −L₂    |



This DH-based kinematic formulation provides the foundation for the **static force and torque analysis**, which is later used to determine the required **passive spring support** and to estimate joint loading under worst-case arm postures.



