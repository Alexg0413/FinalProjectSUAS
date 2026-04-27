clear; clc; close all;
addpath('/Users/alexgomez/Documents/MATLAB/MASTERS/2nd_semester/SUAS/FInalProject/Simulation')


Ts = 0.1;
Tfinal = 200;
N = Tfinal / Ts;

% UAV initial
pn = 0;
pe = 0;
chi = 0;
V = 18;

pn_hist = zeros(1,N);
pe_hist = zeros(1,N);

target_array = zeros(2,N);
time_array = zeros(1,N);

target_type = 3;   % 1=stationary, 2=moving, 3=circular

for i = 1:N
    t = (i-1)*Ts;

    % target
    if target_type == 1
        target = StationaryTarget(t);
    elseif target_type == 2
        target = MovingTarget(t);
    else
        target = CircularTarget(t);
    end

    target_array(:,i) = target(1:2);
    time_array(i) = t;
    pn_t = target(1);
       pe_t = target(2);

    % guidance field
    state = [pn; pe; 0; chi; 0; V];

    if target_type == 1
        ctrl = VectorFieldPointGuidance(t, state, target);
    elseif target_type == 2
        ctrl = VectorFieldMovingTarget(t, state, target);
    else
        ctrl = VectorFieldMovingOrbitGuidance(t, state, target);
    end

    chi = ctrl(3);

    % kinematics
    pn = pn + Ts * V * cos(chi);
    pe = pe + Ts * V * sin(chi);

    pn_hist(i) = pn;
    pe_hist(i) = pe;

    threshold = 10;

dist = sqrt((pn - pn_t)^2 + (pe - pe_t)^2);

if dist < threshold
    fprintf('Intercept at time = %.2f sec\n', t);
    break;
end
end


N = i-1;
time_to_target = t;

pn_hist = pn_hist(1:N);
pe_hist = pe_hist(1:N);
target_array = target_array(:,1:N);
time_array = time_array(1:N);


figure; hold on;

step = 30;
scale = 15;

% Uav arrows
h_uav = [];
for k = 1:step:N-1
    dx = pn_hist(k+1) - pn_hist(k);
    dy = pe_hist(k+1) - pe_hist(k);

    h = quiver(pn_hist(k), pe_hist(k), ...
        scale*dx, scale*dy, ...
        0, 'k', 'LineWidth', 1.5, 'MaxHeadSize', 3);

    if isempty(h_uav)
        h_uav = h;
    end
end

% target
h_target = [];
for k = 1:step:N-1
    dx_t = target_array(1,k+1) - target_array(1,k);
    dy_t = target_array(2,k+1) - target_array(2,k);

    h = quiver(target_array(1,k), target_array(2,k), ...
        scale*3*dx_t, scale*3*dy_t, ...
        0, 'r', 'LineWidth', 1.5, 'MaxHeadSize', 3);

    if isempty(h_target)
        h_target = h;
    end
end

% start and end
h_uav_start = plot(pn_hist(1), pe_hist(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor','g');
h_uav_end   = plot(pn_hist(end), pe_hist(end), 'bo', 'MarkerSize', 10, 'MarkerFaceColor','b');

h_tgt_start = plot(target_array(1,1), target_array(2,1), 'rs', 'MarkerSize', 10, 'MarkerFaceColor','r');
h_tgt_end   = plot(target_array(1,end), target_array(2,end), 'rd', 'MarkerSize', 10, 'MarkerFaceColor','r');


legend([h_uav, h_target, h_uav_start, h_uav_end, h_tgt_start, h_tgt_end], ...
       {'UAV Direction','Target Direction','UAV Start','UAV End','Target Start','Target End'});

xlabel('North (m)');
ylabel('East (m)');
title('Vector Field Direction (Kinematic)');
grid on;
axis equal;



error = sqrt((pn_hist - target_array(1,:)).^2 + ...
             (pe_hist - target_array(2,:)).^2);

figure;
plot(time_array, error, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Tracking Error (m)');
title('Tracking Error (Vector Field)');
grid on;

%  metrics 
path_length = sum(sqrt(diff(pn_hist).^2 + diff(pe_hist).^2));

straight_dist = sqrt((pn_hist(1) - pn_hist(end))^2 + ...
                     (pe_hist(1) - pe_hist(end))^2);

efficiency = straight_dist / path_length;

fprintf('\nVECTOR FIELD METRICS\n');
fprintf('Final Error: %.2f m\n', error(end));
fprintf('Path Length: %.2f m\n', path_length);
fprintf('Efficiency: %.3f\n', efficiency);

fprintf('Time to Target: %.2f s\n', time_to_target);