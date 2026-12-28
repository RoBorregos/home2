"""Scenario -> Gazebo world: map walls, venue furniture, objects and an overview camera."""

from frida_gz_sim.world import build_world

from frida_task_sim import catalog, people, venue as venues

WORLD_NAME = "task_sim"
WALLS_FILE = "walls.obj"
# Grasps need the short step; HRIC only drives and looks around (s)
PHYSICS_STEP = {"ppc": 0.001, "hric": 0.002}

OVERVIEW_POSITION = (0.3, -13.4, 7.0)
OVERVIEW_CAMERA = """    <model name="overview_camera">
      <static>true</static>
      <pose>{x} {y} {z} 0 1.5708 1.5708</pose>
      <link name="link">
        <sensor name="overview" type="camera">
          <always_on>true</always_on>
          <update_rate>4</update_rate>
          <topic>overview_camera/image</topic>
          <camera>
            <horizontal_fov>1.25</horizontal_fov>
            <image><width>960</width><height>720</height></image>
            <clip><near>0.05</near><far>30</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
"""


def build(scenario: dict, max_rtf: float = 0.0) -> tuple[str, str]:
    """(world SDF, walls OBJ) of a scenario, in map coordinates; max_rtf 0 is uncapped."""
    venue = venues.load(scenario["venue"])
    task = scenario["task"]
    x, y, z = venue[task].get("overview", OVERVIEW_POSITION)
    models = OVERVIEW_CAMERA.format(x=x, y=y, z=z)
    models += venues.door_sdf(venues.setup(venue, task)["door"])
    for person in scenario.get("people", []):
        models += people.person_sdf(person)
    # Only PPC needs furniture to pick from; the others keep the one mapped as walls
    ppc = task == "ppc"
    for name, f in venue["furniture"].items() if ppc else ():
        models += venues.furniture_sdf(name, f)
    for obj in scenario["objects"]:
        models += catalog.model_sdf(obj["id"], obj["name"], obj["pose"])
    return build_world(
        venues.map_yaml(venue),
        WORLD_NAME,
        wall_height=1.2,
        collisions=False,
        walls_file=WALLS_FILE,
        extra_models=models,
        **({"keep_box": venues.keep_wall(venue)} if ppc else {}),
        real_time_factor=max_rtf,
        physics_step=PHYSICS_STEP[task],
    )
