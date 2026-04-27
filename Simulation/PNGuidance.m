function control_objectives = PNGuidance(t, aircraft_state, target_state)

Ts = 0.1;   % must match main loop

% UAV state 
pn  = aircraft_state(1);
pe  = aircraft_state(2);
chi = aircraft_state(4);
Va  = aircraft_state(6);

vn = Va * cos(chi);
ve = Va * sin(chi);

% Target state
pn_t = target_state(1);
pe_t = target_state(2);
vn_t = target_state(4);
ve_t = target_state(5);

% Relative position/velocity
dx  = pn_t - pn;
dy  = pe_t - pe;
R2  = dx^2 + dy^2 + 1e-6;

dvx = vn_t - vn;
dvy = ve_t - ve;

% LOS rate
lambda_dot = (dx*dvy - dy*dvx) / R2;


N = 4;


chi_c = wrapToPi(chi + N * lambda_dot * Ts);

control_objectives = [0; 0; chi_c; 0; Va];
end