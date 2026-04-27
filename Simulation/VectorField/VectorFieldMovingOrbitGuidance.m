function control_objectives = VectorFieldMovingOrbitGuidance(t, aircraft_state, target_state)

% UAV position
pn = aircraft_state(1);
pe = aircraft_state(2);

% Target position 
pn_t = target_state(1);
pe_t = target_state(2);

center = [pn_t; pe_t];

% Orbit parameters
R = 200;        % desired orbit radius
k = 2;          % convergence gain
dir = 1;        % +1 CCW, -1 CW

% Relative position to moving center
dx = pn - center(1);
dy = pe - center(2);

d = sqrt(dx^2 + dy^2);

% Angle from center
theta = atan2(dy, dx);

% Vector field heading
chi_c = theta + dir*pi/2 + atan(k * (d - R) / R);

chi_c = wrapToPi(chi_c);

% Commands
h_c       = 1805;
h_dot_c   = 0;
chi_dot_ff = 0;
Va_c      = 18;

control_objectives = [h_c; h_dot_c; chi_c; chi_dot_ff; Va_c];

end