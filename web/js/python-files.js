// Every file under src/ that Python needs. tests/test_site.py checks this list against the folder.
export const PYTHON_FILES = [
  'car_models/ackermann.py',
  'car_models/bicycle.py',
  'car_models/custom.py',
  'car_models/drift.py',
  'car_models/kinematic.py',
  'core/__init__.py',
  'core/car.py',
  'core/collision.py',
  'core/config.py',
  'core/draw_lines.py',
  'core/geometry.py',
  'core/movers.py',
  'core/reader_code.py',
  'core/scenery.py',
  'core/sensors.py',
  'core/simulation.py',
  'core/suspension.py',
  'core/terrain.py',
  'core/world_model.py',
  'modules/controller/controller.py',
  'modules/planner/planner.py',
  'runtime/bridge.py',
  'runtime/world_file.py',
  'sample_config/car_config.py',
  'sample_config/world_config.py',
  'simulation_apis/random_world_generator.py',
  'simulation_apis/simulate_one_step.py',
];

/** Fetch them all: {"core/car.py": "source", ...} */
export async function loadPythonFiles() {
  const entries = await Promise.all(PYTHON_FILES.map(async path => {
    const response = await fetch(`src/${path}`, { cache: 'no-cache' });
    if (!response.ok) throw new Error(`Failed to load src/${path}: ${response.status}`);
    return [path, await response.text()];
  }));
  return Object.fromEntries(entries);
}
