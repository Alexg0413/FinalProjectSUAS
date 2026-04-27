function control_objectives = VectorFieldPointGuidance(t, aircraft_state, target_state)

% UAV position
pn = aircraft_state(1);
pe = aircraft_state(2);

% Target position
pn_t = target_state(1);
pe_t = target_state(2);

% Relative position
dx = pn_t - pn;
dy = pe_t - pe;

R = sqrt(dx^2 + dy^2);

% VECTOR FIELD TO POINT 
k = 0.02;   %need to tune slowly 


chi_LOS = atan2(dy, dx);

% Smooth convergence
chi_c = chi_LOS;

chi_c = wrapToPi(chi_c);

% Commands
h_c       = 1805;
h_dot_c   = 0;
chi_dot_ff = 0;
Va_c      = 18;

control_objectives = [h_c; h_dot_c; chi_c; chi_dot_ff; Va_c];

end