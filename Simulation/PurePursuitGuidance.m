function control_objectives = PurePursuitGuidance(t, aircraft_state, target_state)

% UAV position
pn = aircraft_state(1);
pe = aircraft_state(2);

% Target position
pn_t = target_state(1);
pe_t = target_state(2);

% Relative position
dx = pn_t - pn;
dy = pe_t - pe;


chi_c = atan2(dy, dx);

% Commands 
h_c       = 0;
h_dot_c   = 0;
chi_dot_ff = 0;
Va_c      = aircraft_state(6);

control_objectives = [h_c; h_dot_c; chi_c; chi_dot_ff; Va_c];

end