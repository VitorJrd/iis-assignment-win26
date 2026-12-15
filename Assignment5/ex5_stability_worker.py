#Exercise 1 conversion and loading the urdf into the SDT

from pathlib import Path
import subprocess
from semantic_digital_twin.adapters.urdf import URDFParser

#Generate the URDF
subprocess.run(
    ["xacro", "robot.xacro", "-o", "new_root.urdf"],
    check=True
)

print("URDF regenerated successfully")

urdf_xml = Path("new_root.urdf").read_text()
world = URDFParser(urdf_xml).create_world()

base_body = world.get_body_by_name("base_link")

print("\nWorld root:", world.root.name)
print("Robot base:", base_body.name)
print("Are they the same node?", world.root.index == base_body.index)

print("\nConnections leading to the robot base:")
print(list(world.kinematic_structure.in_edges(base_body.index)))


#We'll begin by fixing our robot from assignment 2
from semantic_digital_twin.world_description.connections import Connection6DoF

#Find the robot base and its fixed connection
base_body = world.get_body_by_name("base_link")
root_conn = world.get_connection(world.root, base_body)

print("Original connection:", type(root_conn).__name__)

#Replace the fixed joint with a 6 DoF connection
with world.modify_world():
    world.remove_connection(root_conn)

    c_robot = Connection6DoF.create_with_dofs(
        parent=world.root,
        child=base_body,
        world=world,
    )
    world.add_connection(c_robot)

print("New connection:",
      type(world.get_connection(world.root, base_body)).__name__)

print("Robot base now has 6 degrees of freedom.")



#Set the robot's initial position in the world (meters)
world.state[c_robot.x.id].position = 0.0
world.state[c_robot.y.id].position = 0.0
world.state[c_robot.z.id].position = 0.0

print("Robot initial position configured:")
print("X:", world.state[c_robot.x.id].position)
print("Y:", world.state[c_robot.y.id].position)
print("Z:", world.state[c_robot.z.id].position)


from semantic_digital_twin.world_description.geometry import Box, Scale, Color
from semantic_digital_twin.world_description.world_entity import Body
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.adapters.multi_sim import HomogeneousTransformationMatrix

try:
    from semantic_digital_twin.world_description.shape_collection import ShapeCollection
except ImportError:
    from semantic_digital_twin.world_description.world_entity import ShapeCollection

#Table dimensions in meters
table_length = 1.0
table_width = 0.7
table_thickness = 0.08
table_top_height = 0.75

#The shape is centered at its own position
table_center_z = table_top_height - table_thickness / 2

table_shape = Box(scale=Scale(table_length, table_width, table_thickness), color=Color.from_rgba(0.55, 0.35, 0.20, 1.0),)

with world.modify_world():
    table_body = Body(
        name=PrefixedName(name="tabletop", prefix="env"),
        visual=ShapeCollection([table_shape]),
        collision=ShapeCollection([table_shape]),
    )

    world.add_connection(
        FixedConnection(
            parent=world.root,
            child=table_body,
            parent_T_connection_expression=(
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=0.85,
                    y=0.0,
                    z=table_center_z,
                )
            ),
        )
    )

print("Tabletop added successfully")
print("Table surface height:", table_top_height, "m")
print("Table center:", (0.85, 0.0, table_center_z))


#Add a floor to the simulation
floor_shape = Box(
    scale=Scale(6.5, 6.5, 0.01),
    color=Color.from_rgba(0.7, 0.7, 0.7, 1.0),
)

with world.modify_world():
    floor_body = Body(
        name=PrefixedName(
            name="floor",
            prefix="env"
        ),
        visual=ShapeCollection([floor_shape]),
        collision=ShapeCollection([floor_shape]),
    )

    world.add_connection(
        FixedConnection(
            parent=world.root,
            child=floor_body,
            parent_T_connection_expression=(
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    z=-0.005
                )
            ),
        )
    )

print("Floor added successfully!")
print("Floor surface height: 0.0 m")


from semantic_digital_twin.world_description.geometry import Box, Cylinder, Scale, Color
from semantic_digital_twin.world_description.world_entity import Body
from semantic_digital_twin.world_description.connections import Connection6DoF
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName

milk_height = 0.195
cup_height = 0.10

#Position object centers so their bottoms touch the table
milk_pos = (0.55, -0.15, table_top_height + milk_height / 2)
cup_pos = (0.55, 0.15, table_top_height + cup_height / 2)

#Create the object shapes
milk_shape = Box(
    scale=Scale(0.07, 0.07, milk_height),
    color=Color.from_rgba(1.0, 0.0, 0.0, 1.0),
)

cup_shape = Cylinder(
    width=0.08,
    height=cup_height,
    color=Color.from_rgba(0.0, 0.3, 1.0, 1.0),
)

#Add both objects to the existing world
with world.modify_world():

    milk_body = Body(
        name=PrefixedName(name="milk_box", prefix="env"),
        visual=ShapeCollection([milk_shape]),
        collision=ShapeCollection([milk_shape]),
    )

    c_milk = Connection6DoF.create_with_dofs(
        parent=world.root,
        child=milk_body,
        world=world,
    )
    world.add_connection(c_milk)

    cup_body = Body(
        name=PrefixedName(name="blue_cup", prefix="env"),
        visual=ShapeCollection([cup_shape]),
        collision=ShapeCollection([cup_shape]),
    )

    c_cup = Connection6DoF.create_with_dofs(
        parent=world.root,
        child=cup_body,
        world=world,
    )
    world.add_connection(c_cup)

# Set the objects initial positions
for connection, position in [
    (c_milk, milk_pos),
    (c_cup, cup_pos),
]:
    for dof, value in zip(
        (connection.x, connection.y, connection.z),
        position,
    ):
        world.state[dof.id].position = value

print("Milk carton and cup added successfully!")
print("Milk position:", milk_pos)
print("Cup position:", cup_pos)
print("Table surface height:", table_top_height)


#Configure the robot's actuators
from semantic_digital_twin.adapters.multi_sim import MujocoActuator
from semantic_digital_twin.world_description.world_entity import (PositionServo, VelocityServo,)
from semantic_digital_twin.world_description.connection_properties import (ServoGains, VelocityServoGains,)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName

#Actuator parameters adapted to our robot's actual joint names
ACTUATOR_PARAMS = {
    "shoulder_joint": {
        "kind": "position",
        "stiffness": 120.0,
        "damping": 15.0,
        "torque_limit": 50.0,
    },
    "elbow_joint": {
        "kind": "position",
        "stiffness": 80.0,
        "damping": 10.0,
        "torque_limit": 30.0,
    },
    "left_finger_joint": {
        "kind": "position",
        "stiffness": 40.0,
        "damping": 5.0,
        "torque_limit": 20.0,
    },
    "right_finger_joint": {
        "kind": "position",
        "stiffness": 40.0,
        "damping": 5.0,
        "torque_limit": 20.0,
    },
}


def add_parametrized_actuators(world, params):
    """Create actuators for the specified robot joints."""

    dof_by_name = {
        dof.name.name: dof
        for dof in world.degrees_of_freedom
    }

    prefix = world.name or "eva_robot"

    #Check that all requested joints exist
    missing = set(params) - set(dof_by_name)
    if missing:
        raise ValueError(f"Unknown joints: {sorted(missing)}")

    with world.modify_world():
        for joint_name, cfg in params.items():
            dof = dof_by_name[joint_name]

            if cfg["kind"] == "position":
                gains = ServoGains(
                    stiffness=cfg["stiffness"],
                    damping=cfg["damping"],
                    torque_limit=cfg["torque_limit"],
                )

                servo = PositionServo(
                    name=PrefixedName(
                        name=f"{joint_name}_pos_servo",
                        prefix=prefix,
                    ),
                    gains=gains,
                )

                servo.add_dof(dof)
                mj_act = MujocoActuator.create_servo(servo)

            elif cfg["kind"] == "velocity":
                gains = VelocityServoGains(
                    damping=cfg["damping"],
                    torque_limit=cfg["torque_limit"],
                )

                servo = VelocityServo(
                    name=PrefixedName(
                        name=f"{joint_name}_vel_servo",
                        prefix=prefix,
                    ),
                    gains=gains,
                )

                servo.add_dof(dof)
                mj_act = MujocoActuator.create_velocity_servo(servo)

            else:
                raise ValueError(
                    f"Unsupported actuator kind: {cfg['kind']}"
                )

            servo.simulator_additional_properties.append(mj_act)
            world.add_actuator(servo)

            print(f"Actuator added: {joint_name} ({cfg['kind']})")


#Register the actuators
add_parametrized_actuators(world, ACTUATOR_PARAMS)

print("\nActuator configuration completed")
print("Total configured actuators:", len(ACTUATOR_PARAMS))



import time
import numpy as np
from semantic_digital_twin.adapters.multi_sim import MujocoSim

sim = MujocoSim(world=world, headless=True)

try:
    sim.start_simulation()

    time.sleep(0.2)

    model = sim.simulator._mj_model
    data = sim.simulator._mj_data

    print("\n=== PHYSICS STABILITY CHECK ===", flush=True)
    print("Bodies:", model.nbody, flush=True)
    print("Geometries:", model.ngeom, flush=True)

    body_names = {
        model.body(i).name: i
        for i in range(model.nbody)
    }

    def get_position(name):
        matches = [
            i for body_name, i in body_names.items()
            if body_name == name or body_name.endswith("/" + name)
        ]
        if len(matches) != 1:
            raise ValueError(
                f"Expected one body named {name}, found {len(matches)}"
            )
        return data.xpos[matches[0]].copy()

    names = ["base_link", "milk_box", "blue_cup"]

    print("\nInitial positions:")
    initial = {}
    for name in names:
        initial[name] = get_position(name)
        print(name, np.round(initial[name], 4), flush=True)

    initial_time = float(data.time)

    # Allow the physics simulation to advance
    time.sleep(0.5)

    print("\nPositions after simulation:")
    for name in names:
        current = get_position(name)
        displacement = np.linalg.norm(current - initial[name])

        print(name, np.round(current, 4), flush=True)
        print("Displacement:",
              round(float(displacement), 4), "m", flush=True)

    print("\nSimulation time advanced:",
          round(float(data.time) - initial_time, 4),
          "seconds", flush=True)

finally:
    sim.stop_simulation()
