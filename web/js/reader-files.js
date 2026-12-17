// The six files a reader can edit, and the page elements that belong to each.
// `kind` says what applying the file does: see Player.apply().
// `source` is SteerPy's own version under src/. car_models.py has one per car model instead.
export const READER_FILES = [
  {
    name: 'simulate_one_step.py', kind: 'code', source: 'simulation_apis/simulate_one_step.py',
    pane: 'paneUpdate', editor: 'editor', lines: 'lnUpdate', error: 'errBar',
    buttons: { run: 'btnRun', reset: 'btnReset', import: 'btnImportUpdate', export: 'btnExportUpdate' },
  },
  {
    name: 'planner.py', kind: 'code', source: 'modules/planner/planner.py',
    pane: 'panePlanner', editor: 'plannerEditor', lines: 'lnPlanner', error: 'plannerErrBar',
    buttons: { run: 'btnRunPlanner', reset: 'btnResetPlanner', import: 'btnImportPlanner', export: 'btnExportPlanner' },
  },
  {
    name: 'controller.py', kind: 'code', source: 'modules/controller/controller.py',
    pane: 'paneController', editor: 'controllerEditor', lines: 'lnController', error: 'controllerErrBar',
    buttons: { run: 'btnRunController', reset: 'btnResetController', import: 'btnImportController', export: 'btnExportController' },
  },
  {
    name: 'car_models.py', kind: 'model',
    pane: 'paneModel', editor: 'modelEditor', lines: 'lnModel', error: 'modelErrBar',
    buttons: { run: 'btnRunModel', reset: 'btnResetModel', import: 'btnImportModel' },
  },
  {
    name: 'car_config.py', kind: 'car_config', source: 'sample_config/car_config.py',
    pane: 'paneCfg', editor: 'cfgEditor', lines: 'lnCfg', error: 'cfgErrBar',
    buttons: { run: 'btnApplyCfg', reset: 'btnResetCfg', import: 'btnImportCfg', export: 'btnExportCfg' },
  },
  {
    name: 'world_config.py', kind: 'world', source: 'sample_config/world_config.py',
    pane: 'paneWorld', editor: 'worldEditor', lines: 'lnWorld', error: 'worldErrorBar',
    buttons: { run: 'btnApplyWorld', reset: 'btnResetWorld', import: 'btnImportWorld', export: 'btnExportWorld' },
  },
];

export const readerFile = name => READER_FILES.find(file => file.name === name);
export const CAR_MODELS = ['kinematic', 'bicycle', 'ackermann', 'drift', 'custom'];
