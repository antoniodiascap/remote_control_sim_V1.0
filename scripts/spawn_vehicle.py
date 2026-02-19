import os

CARLA_HOST = os.getenv('CARLA_HOST', '127.0.0.1')
CARLA_PORT = int(os.getenv('CARLA_PORT', '2000'))
ROLE_NAME = os.getenv('CARLA_ROLE_NAME', 'remote_ego')

try:
    import carla
except Exception as e:
    raise SystemExit("You need the CARLA Python API wheel matching your simulator build.") from e

client = carla.Client(CARLA_HOST, CARLA_PORT)
client.set_timeout(5.0)
world = client.get_world()
blueprints = world.get_blueprint_library()

vehicle_bp = blueprints.filter('vehicle.tesla.model3')[0]
vehicle_bp.set_attribute('role_name', ROLE_NAME)

spawn_points = world.get_map().get_spawn_points()
transform = spawn_points[0]

vehicle = world.try_spawn_actor(vehicle_bp, transform)
if not vehicle:
    raise SystemExit('Failed to spawn vehicle (spawn point occupied?)')

print('Spawned vehicle:', vehicle.id, 'role_name=', ROLE_NAME)
vehicle.set_autopilot(False)
