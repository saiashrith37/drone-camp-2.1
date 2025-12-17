import pybullet as p
import pybullet_data
import time
import os

# Save the URDF content to a temporary file
urdf_content = '''<?xml version="1.0"?>
<robot name="square_box">

  <!-- Base link -->
  <link name="box_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.5 0.5 0.025"/>
      </geometry>
      <material name="beige">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.5 0.5 0.5"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.083" ixy="0" ixz="0" iyy="0.083" iyz="0" izz="0.083"/>
    </inertial>
  </link>

  <!-- Corner cuboids (fixed braces) -->
  <joint name="cuboid1_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid1_link"/>
    <origin xyz="-0.225 -0.225 0.0125" rpy="0 -1.578 0"/>
  </joint>
  <link name="cuboid1_link">
    <visual>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid1_2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid1_2_link"/>
    <origin xyz="-0.5 -0.5 0.0125" rpy="0.78 0 -2.363"/>
  </joint>
  <link name="cuboid1_2_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid2_link"/>
    <origin xyz="-0.225 0.225 0.0125" rpy="0 -1.578 0"/>
  </joint>
  <link name="cuboid2_link">
    <visual>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid2_2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid2_2_link"/>
    <origin xyz="0.5 0.5 0.0125" rpy="0.78 0 0.78"/>
  </joint>
  <link name="cuboid2_2_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid3_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid3_link"/>
    <origin xyz="0.225 0.225 0.0125" rpy="0 -1.578 0"/>
  </joint>
  <link name="cuboid3_link">
    <visual>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.121"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid3_2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid3_2_link"/>
    <origin xyz="0.5 -0.5 0.0125" rpy="0.78 0 -0.78"/>
  </joint>
  <link name="cuboid3_2_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid4_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid4_link"/>
    <origin xyz="0.225 -0.225 0.0125" rpy="0 -1.578 0"/>
  </joint>
  <link name="cuboid4_link">
    <visual>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0.15 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.3 0.025 0.025"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="cuboid4_2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cuboid4_2_link"/>
    <origin xyz="-0.5 0.5 0.0125" rpy="0.78 0 2.363"/>
  </joint>
  <link name="cuboid4_2_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.414 0.05 0.05"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <!-- Top box -->
  <joint name="top_box_joint" type="fixed">
    <parent link="box_link"/>
    <child link="top_box_link"/>
    <origin xyz="0 0 0.025" rpy="0 0 0"/>
  </joint>
  <link name="top_box_link">
    <visual>
      <origin xyz="0 0 0.3" rpy="0 0 0"/>
      <geometry>
        <box size="0.5 0.5 0.025"/>
      </geometry>
      <material name="beige">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.5 0.5 0.5"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.083" ixy="0" ixz="0" iyy="0.083" iyz="0" izz="0.083"/>
    </inertial>
  </link>

  <!-- Cylinders (fixed, decorative or motors) -->
  <joint name="cylinder1_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cylinder_link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="cylinder_link1">
    <visual>
      <origin xyz="1 1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 1 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="1 1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.0627" ixy="0" ixz="0" iyy="0.0627" iyz="0" izz="0.125"/>
    </inertial>
  </link>

  <joint name="cylinder2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cylinder_link2"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="cylinder_link2">
    <visual>
      <origin xyz="1 -1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 1 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="1 -1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.0627" ixy="0" ixz="0" iyy="0.0627" iyz="0" izz="0.125"/>
    </inertial>
  </link>

  <joint name="cylinder3_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cylinder_link3"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="cylinder_link3">
    <visual>
      <origin xyz="-1 -1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 1 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="-1 -1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.0627" ixy="0" ixz="0" iyy="0.0627" iyz="0" izz="0.125"/>
    </inertial>
  </link>

  <joint name="cylinder4_joint" type="fixed">
    <parent link="box_link"/>
    <child link="cylinder_link4"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="cylinder_link4">
    <visual>
      <origin xyz="-1 1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 1 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="-1 1 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.1"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.0627" ixy="0" ixz="0" iyy="0.0627" iyz="0" izz="0.125"/>
    </inertial>
  </link>

  <!-- Holders -->
  <joint name="holder1_joint" type="fixed">
    <parent link="box_link"/>
    <child link="holder1"/>
    <origin xyz="0.15 0 -0.25" rpy="0 0 0"/>
  </joint>
  <link name="holder1">
    <visual>
      <origin xyz="0 0 0" rpy="0 1.27 0"/>
      <geometry>
        <box size="0.5 0.05 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 1.27 0"/>
      <geometry>
        <box size="0.5 0.05 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="holder2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="holder2"/>
    <origin xyz="-0.15 0 -0.25" rpy="0 0 0"/>
  </joint>
  <link name="holder2">
    <visual>
      <origin xyz="0 0 0" rpy="0 1.87 0"/>
      <geometry>
        <box size="0.5 0.05 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 1.87 0"/>
      <geometry>
        <box size="0.5 0.05 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <!-- Bases (feet) -->
  <joint name="base1_joint" type="fixed">
    <parent link="box_link"/>
    <child link="base1"/>
    <origin xyz="-0.228 0 -0.488" rpy="0 0 1.57"/>
  </joint>
  <link name="base1">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.8 0.05 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.8 0.05 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="base2_joint" type="fixed">
    <parent link="box_link"/>
    <child link="base2"/>
    <origin xyz="0.228 0 -0.488" rpy="0 0 1.57"/>
  </joint>
  <link name="base2">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.8 0.05 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0.85 0.65 0.12 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.8 0.05 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <!-- Blades with continuous joints -->
  <joint name="blade1_joint" type="continuous">
    <parent link="box_link"/>
    <child link="blade1"/>
    <origin xyz="1 1 0.04" rpy="0 0 1.57"/>
    <axis xyz="0 0 1"/>
  </joint>
  <link name="blade1">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0 0 0 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="blade2_joint" type="continuous">
    <parent link="box_link"/>
    <child link="blade2"/>
    <origin xyz="-1 1 0.04" rpy="0 0 1.57"/>
    <axis xyz="0 0 1"/>
  </joint>
  <link name="blade2">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0 0 0 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="blade3_joint" type="continuous">
    <parent link="box_link"/>
    <child link="blade3"/>
    <origin xyz="1 -1 0.04" rpy="0 0 1.57"/>
    <axis xyz="0 0 1"/>
  </joint>
  <link name="blade3">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0 0 0 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="blade4_joint" type="continuous">
    <parent link="box_link"/>
    <child link="blade4"/>
    <origin xyz="-1 -1 0.04" rpy="0 0 1.57"/>
    <axis xyz="0 0 1"/>
  </joint>
  <link name="blade4">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
      <material name="gray">
        <color rgba="0 0 0 1"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="1.69 0.1 0.01"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
  </link>
</robot>

'''

# Write URDF to temporary file
with open("square_box.urdf", "w") as f:
    f.write(urdf_content)

def main():
    # Connect to PyBullet with GUI
    physics_client = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    
    # Reset simulation
    p.resetSimulation()
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(1./240.)
    
    # Load ground plane
    plane_id = p.loadURDF("plane.urdf")
    
    # Load the square_box URDF above the plane
    start_pos = [0, 0, 1.0]  # Position above ground
    start_orn = p.getQuaternionFromEuler([0, 0, 0])
    robot_id = p.loadURDF("square_box.urdf", start_pos, start_orn)
    
    # Get all joint indices and identify the 4 blade joints
    num_joints = p.getNumJoints(robot_id)
    blade_joints = []
    
    print("Joint info:")
    for i in range(num_joints):
        joint_info = p.getJointInfo(robot_id, i)
        joint_name = joint_info[1].decode('utf-8')
        joint_type = joint_info[2]
        if joint_name.startswith('blade') and joint_type == p.JOINT_REVOLUTE:
            blade_joints.append(i)
            print(f"Blade joint found: {joint_name} (index: {i})")
    
    print(f"Found {len(blade_joints)} blade joints: {blade_joints}")
    
    # Blade rotation speed (rad/s) - adjust as needed
    BLADE_SPEED = 69.0
    
    # Main simulation loop
    while True:
        # Apply constant velocity to all blade joints
        for joint_idx in blade_joints:
            p.setJointMotorControl2(
                robot_id, 
                joint_idx, 
                controlMode=p.VELOCITY_CONTROL,
                targetVelocity=BLADE_SPEED,
                force=100.0  # Sufficient torque for continuous rotation
            )
        
        # Step simulation
        p.stepSimulation()
        time.sleep(1./240.)

if __name__ == "__main__":
    main()
