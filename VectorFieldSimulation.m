% Eric W. Frew
% ASEN 5128
% RunHW7.m
% Created: 3/2/23
%  
% Modified By Alessandro Gomez for final project use 
%
%

close all;% <========= Comment out this line and you can run this file multiple times and plot results together
clear all; 

addpath('/Users/alexgomez/Documents/MATLAB/MASTERS/2nd_semester/SUAS/HW2')
addpath(genpath('../HW2'))
addpath(genpath('../HW1'))
addpath(genpath('../HW3'))
addpath(genpath('../HW4'))
clear PNGuidance
addpath( '/Users/alexgomez/Documents/MATLAB/MASTERS/2nd_semester/SUAS/HW6/ToShareHW6')


%%% Define parameters for specifying control law
SLC = 2;
FEED = 1;


%%% Set flags
ANIMATE_FLAG = 0; % <========= Set to 1 to show animation after simulation
CONTROL_FLAG = FEED; % <========= Set to control law to use (SLC or FEED)


%%% Aircraft parameter file
ttwistor


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Determine trim state and control inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

V_trim = 18;
h_trim = 1805;
gamma_trim = 0;
trim_definition = [V_trim; gamma_trim; h_trim];


[aircraft_state_trim, control_input_trim, fval,trim_variables] = CalculateTrimSLUF(trim_definition, aircraft_parameters);


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Determine control gains to use
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


if (CONTROL_FLAG==FEED)
    gains_file = 'ttwistor_gains_feed';
    fprintf(1, '\n==================================== \nAUTOPILOT: SLC with Feedforward\n \n')
else
    gains_file = 'ttwistor_gains_slc';
    fprintf(1, '\n ==================================== \nAUTOPILOT: Simple SLC\n \n')
end

load(gains_file)
control_gain_struct.Kp_course_rate = 0.5;
control_gain_struct.Kff_course_rate = 1;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Set input commands for autopilot.
%%%
%%% Note, STUDENTS may need to change these while tuning the autopilot.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

orbit_speed = 18;
orbit_radius = 200;
orbit_center = [1000;1000;-1805];
orbit_flag=1;
orbit_gains.kr = 0.5; 
orbit_gains.kz = .001; 


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Set aircraft and simulation initial conditions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
aircraft_state0 = aircraft_state_trim;

aircraft_state0(3,1) = -h_trim; 
aircraft_state0(4,1) = 0*pi/180;

control_input0 = control_input_trim;

wind_inertial = [0;0;0];



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Set simulation and control parameters
%%%
%%% Note, the simulation runs on two separate times scales. The variable Ts
%%% specifies the "sample time" of the control system. The control law
%%% calculates a new control input every Ts seconds, and then holds that
%%% control input constant for a short simulation of duration Ts. Then, a
%%% new control input is calculated and a new simulation is run using the
%%% output of the previous iteration as initial condition of the next
%%% iteration. The end result of each short simulation is stored as the
%%% state and control output. Hence, the final result is a simulation with
%%% state and control input at every Ts seconds.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

Ts = .1;
Tfinal = 300;
control_gain_struct.Ts=Ts;

%%% iterate at control sample time
n_ind = Tfinal/Ts;

aircraft_array(:,1) = aircraft_state0;
control_array(:,1) = control_input0;
time_iter(1) = 0;



target_type = 3;   % 1 = stationary, 2 = linear, 3 = circular


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Simulate full system
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
target_array = zeros(5, n_ind);


for i=1:n_ind

    TSPAN = Ts*[i-1 i];

    wind_array(:,i) = wind_inertial;

    wind_body = TransformFromInertialToBody(wind_inertial, aircraft_array(4:6,i));
    air_rel_vel_body = aircraft_array(7:9,i) - wind_body;
    wind_angles(:,i) = AirRelativeVelocityVectorToWindAngles(air_rel_vel_body);



t = Ts*(i-1);



if target_type == 1
    target_state = StationaryTarget(t);
elseif target_type == 2
    target_state = MovingTarget(t);
else
    target_state = CircularTarget(t);
end

target_array(:,i) = target_state; % store for plotting
pn = aircraft_array(1,i);
pe = aircraft_array(2,i);

pn_t = target_state(1);
pe_t = target_state(2);

dist = sqrt((pn - pn_t)^2 + (pe - pe_t)^2);

threshold = 20;
if target_type == 1
    if dist < threshold
        fprintf('Target reached at time = %.2f sec\n', t);
        break;
    end
end

% Optional intercept check for moving
if target_type ~= 1
    if dist < 20
        fprintf('Close intercept at time = %.2f sec\n', t);
        break;
    end
end

if target_type == 1
    % stationary target
    control_objectives = VectorFieldOrbitGuidance( ...
        t, aircraft_array(:,i), target_state);

elseif target_type == 2
    % linear moving target 
    control_objectives = VectorFieldMovingTarget( ...
        t, aircraft_array(:,i), target_state);

else
    % circular moving target 
    control_objectives = VectorFieldMovingOrbitGuidance( ...
        t, aircraft_array(:,i), target_state);
end
 
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Autopilot
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

    if (CONTROL_FLAG==FEED)
        [control_out, x_c_out] = SLCWithFeedForwardAutopilot(Ts*(i-1), aircraft_array(:,i), wind_angles(:,i), control_objectives, control_gain_struct);
    else
        [control_out, x_c_out] = SimpleSLCAutopilot(Ts*(i-1), aircraft_array(:,i), wind_angles(:,i), control_objectives, control_gain_struct);
    end
    
    control_array(:,i) = control_out;
    x_command(:,i) = x_c_out;
    x_command(5,i) = trim_variables(1);


    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %%% Aircraft dynamics
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    [TOUT2,YOUT2] = ode45(@(t,y) AircraftEOM(t,y,control_array(:,i),wind_inertial,aircraft_parameters),TSPAN,aircraft_array(:,i),[]);


    aircraft_array(:,i+1) = YOUT2(end,:)';
    time_iter(i+1) = TOUT2(end);
    wind_array(:,i+1) = wind_inertial;
    control_array(:,i+1) = control_array(:,i);
    x_command(:,i+1) = x_command(:,i);
end


% Use only valid data
N = i;

figure; hold on;

step = 30;
scale = 10;

% UAV arrows 
h_uav = quiver(0,0,0,0,'k','LineWidth',1,'MaxHeadSize',3); % dummy

for k = 1:step:N-1
    dx = aircraft_array(1,k+1) - aircraft_array(1,k);
    dy = aircraft_array(2,k+1) - aircraft_array(2,k);

    q = quiver(aircraft_array(1,k), aircraft_array(2,k), ...
               scale*dx, scale*dy, ...
               0, 'k', 'LineWidth', 1, 'MaxHeadSize', 3);

    if k == 1
        h_uav = q; % save first real arrow
    end
end

% Target arrows 
h_target = quiver(0,0,0,0,'r','LineWidth',1.5,'MaxHeadSize',3); % dummy

for k = 1:step:N-1
    dx_t = target_array(1,k+1) - target_array(1,k);
    dy_t = target_array(2,k+1) - target_array(2,k);

    q = quiver(target_array(1,k), target_array(2,k), ...
               scale*dx_t, scale*dy_t, ...
               0, 'r', 'LineWidth', 1.5, 'MaxHeadSize', 3);

    if k == 1
        h_target = q;
    end
end

% Points
h_uav_start = plot(aircraft_array(1,1), aircraft_array(2,1), 'go', ...
    'MarkerSize', 10, 'MarkerFaceColor','g');

h_uav_end = plot(aircraft_array(1,N), aircraft_array(2,N), 'bo', ...
    'MarkerSize', 10, 'MarkerFaceColor','b');

h_target_start = plot(target_array(1,1), target_array(2,1), 'rs', ...
    'MarkerSize', 10, 'MarkerFaceColor','r');

h_target_end = plot(target_array(1,N), target_array(2,N), 'rd', ...
    'MarkerSize', 10, 'MarkerFaceColor','r');


legend([h_uav, h_target, h_uav_start, h_uav_end, h_target_start, h_target_end], ...
       {'UAV Direction','Target Direction','UAV Start','UAV End','Target Start','Target End'});

xlabel('North (m)');
ylabel('East (m)');
title('Lead Pursuit Direction Field');
grid on;
axis equal;

error = zeros(1,N);

for k = 1:N
    pn = aircraft_array(1,k);
    pe = aircraft_array(2,k);

    pn_t = target_array(1,k);
    pe_t = target_array(2,k);

    error(k) = sqrt((pn - pn_t)^2 + (pe - pe_t)^2);
end

time_to_target = time_iter(N);

% Path length
path_length = 0;
for k = 1:N-1
    dx = aircraft_array(1,k+1) - aircraft_array(1,k);
    dy = aircraft_array(2,k+1) - aircraft_array(2,k);
    path_length = path_length + sqrt(dx^2 + dy^2);
end

%Start
pn_0 = aircraft_array(1,1);
pe_0 = aircraft_array(2,1);

% Final
pn_final = aircraft_array(1,N);
pe_final = aircraft_array(2,N);


straight_dist = sqrt((pn_0 - pn_final)^2 + (pe_0 - pe_final)^2);


efficiency = straight_dist / path_length;


final_error = error(N);

fprintf('\nPERFORMANCE METRICS Lead Pursuit \n');
fprintf('Time to Target: %.2f s\n', time_to_target);
fprintf('Final Error: %.2f m\n', final_error);
fprintf('Path Length: %.2f m\n', path_length);
fprintf('Efficiency: %.3f\n', efficiency);


figure;
plot(time_iter(1:N), error, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Tracking Error (m)');
title('Tracking Error vs Time');
grid on;


fprintf('Final Distance to Target: %.2f m\n', error(N));