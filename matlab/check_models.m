function check_models
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'));
mass = 0.468; arm = 0.225; kt = 2.98e-6; kq = 1.14e-7; g = 9.81;
for name = {'drone_hover_1dof', 'roll_drone2dof'}
    load_system(name{1});
    sim(name{1});
    close_system(name{1}, 0);
    fprintf('%-24s runs\n', name{1});
end
quad = {'F_FRONT', 'F_RIGHT ', 'F_BACK ', 'F_LEFT 1'};
hexa = {'F_FRONT', 'F_RIGHT ', 'F_5', 'F_BACK ', 'F_LEFT 1', 'F6 1'};
cases = {'drone_roll_hover_pitch', quad, false; 'hexa_copter_dof6', hexa, false; ...
         'quadcopter_corrected', quad, true; 'hexacopter_corrected', hexa, true};
for k = 1:size(cases, 1)
    [model, motors, corrected] = cases{k, :};
    n = numel(motors);
    load_system(model);
    loops = {'PID Controller', 'PID Controller1', 'PID Controller2', 'PID Controller3'};
    for i = 1:4, record(source_of([model '/' loops{i}], 'Outport'), sprintf('u%d', i)); end
    for i = 1:n, record(source_of([model '/' motors{i}], 'Inport'), sprintf('f%d', i)); end
    out = sim(model, 'StopTime', '10', 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'MaxStep', '0.01');
    close_system(model, 0);
    s = out.QUAD_STATES;
    every_step = out.FLIGHTSTATE.signals.values;
    peak = 100 * (max(every_step(:, 3:6)) ./ [1 0.1 0.1 0.2] - 1);
    u = values(out, 'u', 4);
    f = values(out, 'f', n);
    a = 2 * pi * (0:n - 1) / n;
    spin = -(-1) .^ (0:n - 1);
    allocation = [ones(1, n); -arm * sin(a); arm * cos(a); spin * kq / kt];
    wanted = [u(:, 1) + mass * g, u(:, 2:4)];
    mixer_error = max(abs(f * allocation' - wanted));
    fprintf('\n%s\n', model);
    fprintf('  overshoot  height %.1f %%  roll %.1f %%  pitch %.1f %%  yaw %.1f %%\n', peak);
    fprintf('  after 10 s  x %.3f m  y %.3f m  height %.3f m\n', s(end, 1:3));
    fprintf('  motor speed at the end %s rad/s\n', sprintf('%.1f ', sqrt(max(f(end, :), 0) / kt)));
    fprintf('  mixer error  thrust %.4f N  roll %.4f Nm  pitch %.4f Nm  yaw %.4f Nm\n', mixer_error);
    assert(abs(s(end, 3) - 1) < 0.002, 'height');
    if k == 1
        stored = readmatrix(fullfile(root, 'data', 'quadcopter_flight.csv'));
        assert(max(abs(stored(:, 2:7) - s), [], 'all') < 1e-4, 'the flight saved on 5 September 2026');
    end
    if corrected
        names = {'t_s', 'x_m', 'y_m', 'height_m', 'roll_rad', 'pitch_rad', 'yaw_rad'};
        writetable(array2table(round([(0:size(s, 1) - 1)' * 0.01, s], 6, 'significant'), 'VariableNames', names), fullfile(root, 'data', [model '.csv']));
        assert(all(mixer_error < [0.05 0.01 0.01 0.01]), 'mixer');
        assert(abs(s(end, 1) + 39.73) < 0.2 && abs(s(end, 2) - 39.73) < 0.2, 'drift');
    end
end
end

function port = source_of(block, kind)
if strcmp(kind, 'Outport')
    h = get_param(block, 'PortHandles');
    port = h.Outport(1);
else
    h = get_param(block, 'LineHandles');
    port = get_param(h.Inport(1), 'SrcPortHandle');
end
end

function record(port, name)
set_param(port, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', name);
end

function v = values(out, letter, n)
v = [];
for i = 1:n
    v(:, i) = squeeze(out.logsout.getElement(sprintf('%s%d', letter, i)).Values.Data);
end
end
