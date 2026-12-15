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


#Attach RGB-D camera to camera_link

import math

from semantic_digital_twin.adapters.multi_sim import MujocoCamera
from semantic_digital_twin.datastructures.camera_model import (FieldOfViewCameraModel, CameraResolution, CameraRange, CameraModality, FieldOfView,)
from semantic_digital_twin.robots.robot_parts import Camera
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName

camera_width = 640
camera_height = 480
camera_fovy = 58.0
camera_body = world.get_body_by_name("camera_link")

if camera_body is None:
    raise ValueError("camera_link was not found!")

#Configure the mujoco camera
mj_camera = MujocoCamera(
    name="camera_link_rgbd",
    body=camera_body,
    fovy=camera_fovy,
    resolution=[float(camera_width), float(camera_height)],
)

#Camera's field of view
fov_rad = math.radians(camera_fovy)

camera_model = FieldOfViewCameraModel(
    angular_extent=FieldOfView(
        vertical_angle=fov_rad,
        horizontal_angle=fov_rad,
    ),
    image_resolution=CameraResolution(
        width=camera_width,
        height=camera_height,
    ),
)

#Create the RGBD sensor
camera_sensor = Camera(
    name=PrefixedName(
        name="camera_link_rgbd_camera",
        prefix=world.name or "eva_robot",
    ),
    root=camera_body,
    camera_model=camera_model,
    camera_range=CameraRange(
        minimum_distance=0.1,
        maximum_distance=5.0,
    ),
    modalities=(
        CameraModality.COLOR,
        CameraModality.DEPTH,
    ),
    simulator_additional_properties=[mj_camera],
)


# Attach the MuJoCo camera to camera_link, avoid duplicates if the cell is executed again

if not any(
    isinstance(prop, MujocoCamera) and prop.name == mj_camera.name
    for prop in camera_body.simulator_additional_properties
):
    camera_body.simulator_additional_properties.append(mj_camera)

#Register the SDT sensor only if supported
if hasattr(world, "add_sensor"):
    world.add_sensor(camera_sensor)
else:
    print("Sensor registration not available in this SDT version")
    print("MuJoCo camera attached through camera_link")

print("\nRGB-D camera configuration completed")
print("Camera link:", camera_body.name)
print("Resolution:", camera_width, "x", camera_height)
print("Vertical FOV:", camera_fovy, "degrees")
print("Modalities: RGB and Depth")




import mujoco
import numpy as np
from PIL import Image
from semantic_digital_twin.adapters.multi_sim import MujocoSim

sim = MujocoSim(world=world, headless=True)

try:
    sim.start_simulation()

    model = sim.simulator._mj_model
    data = sim.simulator._mj_data

    names = [model.camera(i).name for i in range(model.ncam)]
    print("Available cameras:", names, flush=True)

    camera_name = next(
        (name for name in names if "camera_link_rgbd" in name),
        None
    )

    if camera_name is None:
        raise RuntimeError("RGB-D camera not found in MuJoCo")

    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = [0.6, 0.6, 0.6]
    model.vis.headlight.diffuse[:] = [0.85, 0.85, 0.85]

    mujoco.mj_forward(model, data)

    #Check the camera's actual orientation in MuJoCo
    cam_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name
    )

    cam_pos = data.cam_xpos[cam_id]
    cam_rot = data.cam_xmat[cam_id].reshape(3, 3)
    forward = -cam_rot[:, 2]

    print("Camera world position:",
          np.round(cam_pos, 3), flush=True)
    print("Camera forward direction:",
          np.round(forward, 3), flush=True)

    for target_name in ("milk_box", "blue_cup"):
        ids = [
            i for i in range(model.nbody)
            if (model.body(i).name or "").split("/")[-1]
            == target_name
        ]

        if ids:
            target_pos = data.xpos[ids[0]]
            direction = target_pos - cam_pos
            direction /= np.linalg.norm(direction)

            print(
                target_name,
                "forward alignment:",
                round(float(np.dot(forward, direction)), 3),
                flush=True
            )


    renderer = mujoco.Renderer(model, height=480, width=640)
    try:
        renderer.update_scene(data, camera=camera_name)
        rgb = renderer.render().copy()

        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera=camera_name)
        depth = renderer.render().copy()
        renderer.disable_depth_rendering()
    finally:
        renderer.close()

    Image.fromarray(rgb).save("ex3_camera_rgb.png")

    depth_image = np.nan_to_num(
        depth, nan=5.0, posinf=5.0, neginf=0.0
    )
    depth_image = np.uint8(
        255 * np.clip(depth_image / 5.0, 0, 1)
    )
    Image.fromarray(depth_image).save("ex3_camera_depth.png")

    print("RGB-D rendering successful!", flush=True)
finally:
    sim.stop_simulation()
