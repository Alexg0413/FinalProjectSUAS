clear; clc; close all;

Ts = 0.1;
Tfinal = 10000;
N = Tfinal / Ts;
target_array = zeros(2,N);   
time_array = zeros(1,N);  
% UAV initial
pn = 0;
pe = 0;
chi = 0;
V = 18;

pn_hist = zeros(1,N);
pe_hist = zeros(1,N);

target_type = 3;      % 1=stationary, 2=moving, 3=circular
guidance_type = 3;   % 1=PP, 2=Lead, 3=PN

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

    %distance check
    pn_t = target(1);
    pe_t = target(2);

    dist = sqrt((pn - pn_t)^2 + (pe - pe_t)^2);

    threshold = 10;

    if dist < threshold
        fprintf('Intercept at time = %.2f sec\n', t);
        break;
    end

%guidance law
    state = [pn; pe; 0; chi; 0; V];

    switch guidance_type
        case 1
            ctrl = PurePursuitGuidance(t, state, target);
        case 2
            ctrl = LeadPursuitGuidance(t, state, target);
        case 3
            ctrl = PNGuidance(t, state, target);
    end

    chi = ctrl(3);

    pn = pn + Ts * V * cos(chi);
    pe = pe + Ts * V * sin(chi);

    pn_hist(i) = pn;
    pe_hist(i) = pe;
end


N = i-1;

pn_hist = pn_hist(1:N);
pe_hist = pe_hist(1:N);
target_array = target_array(:,1:N);
time_array = time_array(1:N);

figure; hold on;

step = 30;
scale = 10;

% Uav arrows
h_uav = [];
for k = 1:step:N-1
    dx = pn_hist(k+1) - pn_hist(k);
    dy = pe_hist(k+1) - pe_hist(k);

    h = quiver(pn_hist(k), pe_hist(k), ...
        scale*dx, scale*dy, ...
        0, 'k', 'LineWidth', 1, 'MaxHeadSize', 3);

    if isempty(h_uav)
        h_uav = h; % store first one only
    end
end

% Target
h_target = [];
for k = 1:step:N-1
    dx_t = target_array(1,k+1) - target_array(1,k);
    dy_t = target_array(2,k+1) - target_array(2,k);

    h = quiver(target_array(1,k), target_array(2,k), ...
        scale*dx_t, scale*dy_t, ...
        0, 'r', 'LineWidth', 1.5, 'MaxHeadSize', 3);

    if isempty(h_target)
        h_target = h;
    end
end

% Start and end 
h_uav_start = plot(pn_hist(1), pe_hist(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor','g');
h_uav_end   = plot(pn_hist(N), pe_hist(N), 'bo', 'MarkerSize', 10, 'MarkerFaceColor','b');

h_tgt_start = plot(target_array(1,1), target_array(2,1), 'rs', 'MarkerSize', 10, 'MarkerFaceColor','r');
h_tgt_end   = plot(target_array(1,N), target_array(2,N), 'rd', 'MarkerSize', 10, 'MarkerFaceColor','r');


legend([h_uav, h_target, h_uav_start, h_uav_end, h_tgt_start, h_tgt_end], ...
       {'UAV Direction','Target Direction','UAV Start','UAV End','Target Start','Target End'});

error = zeros(1,N);

for k = 1:N
    dx = pn_hist(k) - target_array(1,k);
    dy = pe_hist(k) - target_array(2,k);
    error(k) = sqrt(dx^2 + dy^2);
end

time_to_target = time_array(N);

%path
path_length = 0;
for k = 1:N-1
    dx = pn_hist(k+1) - pn_hist(k);
    dy = pe_hist(k+1) - pe_hist(k);
    path_length = path_length + sqrt(dx^2 + dy^2);
end

xlabel('North (m)');
ylabel('East (m)');
title('Kinematic Direction Field');
grid on;
axis equal;


error = zeros(1,N);

for k = 1:N
    dx = pn_hist(k) - target_array(1,k);
    dy = pe_hist(k) - target_array(2,k);
    error(k) = sqrt(dx^2 + dy^2);
end

time_to_target = time_array(N);

%path
path_length = 0;
for k = 1:N-1
    dx = pn_hist(k+1) - pn_hist(k);
    dy = pe_hist(k+1) - pe_hist(k);
    path_length = path_length + sqrt(dx^2 + dy^2);
end

%distance
pn_0 = pn_hist(1);
pe_0 = pe_hist(1);

pn_final = pn_hist(N);
pe_final = pe_hist(N);

straight_dist = sqrt((pn_0 - pn_final)^2 + (pe_0 - pe_final)^2);

efficiency = straight_dist / path_length;
final_error = error(N);

fprintf('\nPERFORMANCE METRICS (Kinematic)\n');
fprintf('Time to Target: %.2f s\n', time_to_target);
fprintf('Final Error: %.2f m\n', final_error);
fprintf('Path Length: %.2f m\n', path_length);
fprintf('Efficiency: %.3f\n', efficiency);

figure;
plot(time_array, error, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Tracking Error (m)');
title('Tracking Error vs Time (Kinematic)');
grid on;

