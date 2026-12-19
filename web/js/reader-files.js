// The six files a reader can edit. The ones with a `note` are in the More menu, the others are tabs.
// `source` is SteerPy's own version under src/. car_models.py has one per car model instead.
export const READER_FILES = [
  { name: 'controller.py', source: 'modules/controller/controller.py' },
  { name: 'planner.py', source: 'modules/planner/planner.py' },
  { name: 'world_config.py', source: 'sample_config/world_config.py' },
  { name: 'simulate_one_step.py', source: 'simulation_apis/simulate_one_step.py', note: 'Runs the planner and the controller, each at its own rate' },
  { name: 'car_models.py', note: 'How the car moves' },
  { name: 'car_config.py', source: 'sample_config/car_config.py', note: 'Size, speed and steering limits' },
];

export const MODEL_FILE = 'car_models.py';
export const CAR_MODELS = ['kinematic', 'bicycle', 'ackermann', 'drift', 'custom'];
