function [states, t] = run_maneuver(name, model)
if nargin < 1, name = 'all'; end
if nargin < 2, model = 'quadcopter_corrected'; end
addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'simulink'));
commands = {'alt_cmd', 'roll_cmd', 'pitch_cmd', 'yaw_cmd'};
switch name
    case 'all',   goal = [1 0.1 0.1 0.2];
    case 'climb', goal = [1 0 0 0];
    case 'roll',  goal = [1 0.15 0 0];
    case 'pitch', goal = [1 0 0.15 0];
    case 'yaw',   goal = [1 0 0 0.3];
    otherwise, error('Choose all, climb, roll, pitch or yaw.');
end
load_system(model);
for k = 1:4
    set_param([model '/' commands{k}], 'After', num2str(goal(k)));
end
out = sim(model, 'StopTime', '10', 'ReturnWorkspaceOutputs', 'on');
close_system(model, 0);
states = out.QUAD_STATES;
t = (0:size(states, 1) - 1)' * 0.01;
assignin('base', 'QUAD_STATES', states);
end
