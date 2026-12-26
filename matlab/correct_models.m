function correct_models
folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'simulink');
addpath(folder);
make('drone_roll_hover_pitch', 'quadcopter_corrected', @quadcopter);
make('hexa_copter_dof6', 'hexacopter_corrected', @hexacopter);

    function make(source, target, change)
        load_system(source);
        save_system(source, fullfile(folder, [target '.slx']));
        sideways_motion(target);
        change(target);
        save_system(target);
        close_system(target);
    end
end

function sideways_motion(model)
set_param([model '/Gain4'], 'Gain', '-9.81');
set_param([model '/Gain5'], 'Gain', '9.81');
end

function quadcopter(model)
for block = ["Gain8" "Gain11" "Gain14" "Gain17"]
    set_param(model + "/" + block, 'Gain', '-6.5351');
end
for block = ["Gain9" "Gain15"]
    set_param(model + "/" + block, 'Gain', '-2.222');
    reconnect(model, block, "PID Controller2", "PID Controller1");
end
end

function hexacopter(model)
for block = ["Mx" "Mx1" "Gain15"]
    reconnect(model, block, "PID Controller2", "PID Controller1");
end
reconnect(model, "Mx2", "PID Controller3", "PID Controller1");
reconnect(model, "Gain24", "PID Controller3", "PID Controller2");
for block = ["Mz" "Mz1" "Mz2"]
    reconnect(model, block, "PID Controller2", "PID Controller3");
end
end

function reconnect(model, block, old, new)
delete_line(model, old + "/1", block + "/1");
add_line(model, new + "/1", block + "/1", 'autorouting', 'smart');
end
