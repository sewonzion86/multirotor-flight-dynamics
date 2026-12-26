clear states dt N t
if ~exist('QUAD_STATES','var')
    error('QUAD_STATES not found. Run the Simulink model first.');
end

states = QUAD_STATES;
N  = size(states,1);
dt = 0.01;                  
t  = (0:N-1)*dt;

armLen = 0.3;
arms_body = [ armLen  0     0;
             -armLen  0     0;
              0       armLen 0;
              0      -armLen 0]';

figure('Color','w');
ax = axes; hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m) [NED: negative = up]');
view(3);

pad = 1.0;
xlim([min(states(:,1))-pad, max(states(:,1))+pad]);
ylim([min(states(:,2))-pad, max(states(:,2))+pad]);
zlim([min(-states(:,3))-pad, max(-states(:,3))+pad]);

trailX = []; trailY = []; trailZ = [];
trailPlot = plot3(ax, nan, nan, nan, 'b-', 'LineWidth', 1);

armPlot = gobjects(4,1);
for k = 1:4
    armPlot(k) = plot3(ax, [0 0], [0 0], [0 0], '-o', ...
        'LineWidth', 2, 'MarkerSize', 6, 'MarkerFaceColor', 'r');
end
bodyDot = plot3(ax, 0,0,0, 'ks', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
titleH = title(ax, '');

for i = 1:2:N
    x = states(i,1); y = states(i,2); z = states(i,3);
    phi = states(i,4); theta = states(i,5); psi = states(i,6);

    Rz = [cos(psi) -sin(psi) 0; sin(psi) cos(psi) 0; 0 0 1];
    Ry = [cos(theta) 0 sin(theta); 0 1 0; -sin(theta) 0 cos(theta)];
    Rx = [1 0 0; 0 cos(phi) -sin(phi); 0 sin(phi) cos(phi)];
    R = Rz*Ry*Rx;

    arms_earth = R*arms_body;

    centerE = [x; y; -z];

    for k = 1:4
        tip = centerE + [arms_earth(1,k); arms_earth(2,k); -arms_earth(3,k)];
        set(armPlot(k), 'XData', [centerE(1) tip(1)], ...
                         'YData', [centerE(2) tip(2)], ...
                         'ZData', [centerE(3) tip(3)]);
    end
    set(bodyDot, 'XData', centerE(1), 'YData', centerE(2), 'ZData', centerE(3));

    trailX(end+1) = centerE(1);
    trailY(end+1) = centerE(2);
    trailZ(end+1) = centerE(3);
    set(trailPlot, 'XData', trailX, 'YData', trailY, 'ZData', trailZ);

    set(titleH, 'String', sprintf('t = %.2f s   |   \\phi=%.2f  \\theta=%.2f  \\psi=%.2f rad', ...
        t(i), phi, theta, psi));

    drawnow;
end
